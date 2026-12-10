"""Runs the reasoner and carries out its decision with Nav2, the keepout filter and a speed cap."""
import json
import os

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import SetBool
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Float32, String

from startover_empty.load_ontology import load_ewhr_world
from startover_empty.reasoner import ZONE_NORM, Reasoner

KEEPOUT_SERVICE = '/global_costmap/restricted_keepout/toggle_filter'
REPLAN_SETTLE_S = 1.5   # let the costmap update after the keepout is switched


class OntologyNode(Node):
    def __init__(self):
        super().__init__('ontology_node')
        share = get_package_share_directory('startover_empty')
        with open(os.path.join(share, 'config', 'layout.yaml')) as f:
            self.goal = yaml.safe_load(f)['delivery_point']
        world = load_ewhr_world()
        self.reasoner = Reasoner(world, world.get_ontology('file://ewhr#'),
                                 world.get_ontology('file://nep#'))
        self.active = None
        self.situation_time = 0.0
        self.goal_handle = None
        self.goal_pending = False
        self.not_before = 0.0
        self.keepout_applied = True     # the filter starts enabled
        self.keepout_busy = False
        self.map_ready = False
        self._last_reports = set()

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.keepout = self.create_client(SetBool, KEEPOUT_SERVICE)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, 1)
        self.create_subscription(String, '/active_situation', self.on_situation, 10)
        self.create_subscription(String, '/delivery_command', self.on_command, 10)
        self.brake_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.speed_pub = self.create_publisher(Float32, '/speed_limit', 10)
        self.state_pub = self.create_publisher(String, '/ontology_state', 10)
        self.explanation_pub = self.create_publisher(String, '/robot_explanation', 10)
        self.create_timer(0.2, self.tick)
        self.get_logger().info('Ready. The robot stays still until `make deliver`.')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_costmap(self, msg):
        # 5.0 x 3.2 m lane map loaded (before that Nav2 shows a blank default costmap)
        if not self.map_ready and msg.info.width == 100 and msg.info.height == 64:
            self.map_ready = True
            self.get_logger().info('Lane map loaded. Ready for `make deliver`.')

    def on_situation(self, msg):
        self.active = [s for s in msg.data.split(',') if s]
        self.situation_time = self.now()

    def on_command(self, msg):
        if msg.data.strip().lower() != 'deliver':
            return
        if (self.active is None or not self.map_ready or not self.nav.server_is_ready()
                or not self.keepout.service_is_ready()):
            self.get_logger().warn('Not ready yet (sensors, maps or Nav2 still starting). Try again.')
            return
        if 'Task_Assigned_Fact' not in self.reasoner.facts:
            self.reasoner.facts.add('Task_Assigned_Fact')
            self.active = None      # wait for situations that include the new fact
            self.get_logger().info('[TASK] Deliver the box to the delivery point.')

    def tick(self):
        self.state_pub.publish(String(data=json.dumps({
            'facts': sorted(self.reasoner.facts),
            'situations': self.active or [],
            'norms': self.reasoner.norm_states(),
            'derogations': sorted(self.reasoner.suspended_by),
            'decision': self.reasoner.choice,
        })))
        if self.active is None or self.now() - self.situation_time > 1.0:
            self.stop()             # no fresh sensor picture: do not drive
            return

        out = self.reasoner.tick(self.active, self.now())
        for line in out['events']:
            self.get_logger().info(line)
        reports = set(out.get('reports', []))
        for report in sorted(reports - self._last_reports):
            self.explanation_pub.publish(String(data=report))
            self.get_logger().info(f'[EXPLAIN] {report}')
        self._last_reports = reports
        if 'Box_Delivered_Fact' in out['new_facts']:
            self.get_logger().info('[TASK] ***** BOX DELIVERED *****')
        if out['speed'] is not None:
            self.speed_pub.publish(Float32(data=float(out['speed'])))

        self.apply_keepout()
        if out['motion'] == 'navigate':
            self.drive()
        else:
            self.stop()
            if 'Task_Assigned_Fact' in self.reasoner.facts:
                # the wheels keep the last command after a cancel, so command zero
                self.brake_pub.publish(Twist())

    def apply_keepout(self):
        norm = self.reasoner.ind(ZONE_NORM)
        wanted = norm.state[0].name != 'suspended'
        if wanted == self.keepout_applied or self.keepout_busy:
            return
        if not self.keepout.service_is_ready():
            self.get_logger().warn('Keepout service not ready', throttle_duration_sec=5.0)
            return
        self.keepout_busy = True
        future = self.keepout.call_async(SetBool.Request(data=wanted))
        future.add_done_callback(lambda f, w=wanted: self.on_keepout(f, w))
        self.stop()     # drop the old path; a new goal is planned on the new costmap

    def on_keepout(self, future, wanted):
        self.keepout_busy = False
        if future.result().success:
            self.keepout_applied = wanted
            self.not_before = self.now() + REPLAN_SETTLE_S
            self.get_logger().info(
                f'[NAV] Restricted zone keepout {"ON" if wanted else "OFF"}')

    def drive(self):
        norm_open = self.reasoner.ind(ZONE_NORM).state[0].name == 'suspended'
        if (self.goal_handle or self.goal_pending or self.keepout_busy
                or self.keepout_applied == norm_open or self.now() < self.not_before):
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(self.goal['x'])
        goal.pose.pose.position.y = float(self.goal['y'])
        goal.pose.pose.orientation.w = 1.0
        self.goal_pending = True
        self.get_logger().info('[NAV] Planning to the delivery point')
        self.nav.send_goal_async(goal).add_done_callback(self.on_accepted)

    def stop(self):
        if self.goal_handle:
            self.get_logger().info('[NAV] Stopping')
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
            self.not_before = max(self.not_before, self.now() + 0.5)

    def on_accepted(self, future):
        self.goal_pending = False
        handle = future.result()
        if not handle.accepted:
            self.not_before = self.now() + 2.0
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, h=handle: self.on_result(f, h))

    def on_result(self, future, handle):
        if handle is not self.goal_handle:
            return      # a goal we cancelled ourselves
        self.goal_handle = None
        if future.result().status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn('[NAV] Nav2 gave up, retrying in 2 s')
        self.not_before = self.now() + 2.0


def main():
    rclpy.init()
    try:
        rclpy.spin(OntologyNode())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
