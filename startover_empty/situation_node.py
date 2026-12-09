"""Turns /odom, /scan and facts into the active ontology Situations (/active_situation)."""
import json
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from startover_empty.load_ontology import load_ewhr_world

LASER_X = -0.032   # LiDAR offset on the Burger


class SituationNode(Node):
    def __init__(self):
        super().__init__('situation_node')
        share = get_package_share_directory('startover_empty')
        with open(os.path.join(share, 'config', 'layout.yaml')) as f:
            self.layout = yaml.safe_load(f)
        ewhr = load_ewhr_world().get_ontology('file://ewhr#')
        self.rules = {s.name: json.loads(s.detection_condition[0])
                      for s in ewhr.Situation.instances() if s.detection_condition}
        self.pose = None           # x, y, yaw
        self.turn_rate = 0.0
        self.scan = None
        self.facts = set()
        self.hits = {}             # situation -> consecutive scans seen
        self.last = None

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/ontology_state', self.on_state, 10)
        self.pub = self.create_publisher(String, '/active_situation', 10)
        self.create_timer(0.2, self.publish)
        self.get_logger().info(f'Checking for situations: {sorted(self.rules)}')

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.turn_rate = abs(msg.twist.twist.angular.z)

    def on_state(self, msg):
        self.facts = set(json.loads(msg.data)['facts'])

    def on_scan(self, msg):
        if self.pose is None:
            return
        if self.turn_rate > 0.25 and self.scan is not None:
            return      # while turning, scan and pose do not line up: keep the last verdict
        x, y, yaw = self.pose
        lx, ly = x + LASER_X * math.cos(yaw), y + LASER_X * math.sin(yaw)
        points = []
        for i, r in enumerate(msg.ranges):
            if msg.range_min < r < msg.range_max:
                a = yaw + msg.angle_min + i * msg.angle_increment
                points.append((lx + r * math.cos(a), ly + r * math.sin(a)))
        self.scan = points
        # Debounce: count consecutive scans in which each lane looks blocked
        for name, rule in self.rules.items():
            if rule['type'] == 'lane_blocked':
                seen = self.hits.get(name, 0)
                blocked = self.lane_blocked(rule, already=seen >= 2)
                self.hits[name] = seen + 1 if blocked else 0

    def lane_blocked(self, rule, already):
        x0, y0, x1, y1 = self.layout[rule['watch']]
        # Normal lane: only what is still ahead of the robot, towards the delivery point.
        # Restricted lane: anything anywhere in it, or the robot loses sight when level with it.
        if rule['needs_gap_check']:
            x0 = max(x0, self.pose[0] + 0.1)
        inside = [(px, py) for px, py in self.scan if x0 <= px <= x1 and y0 <= py <= y1]
        if already:
            return len(inside) >= 3     # stays blocked while the object is still there
        if len(inside) < rule['min_points']:
            return False
        if not rule['needs_gap_check']:
            return True
        ys = [y0] + sorted(py for _, py in inside) + [y1]
        return max(b - a for a, b in zip(ys, ys[1:])) < self.layout['passable_gap']

    def holds(self, name, rule):
        if any(f not in self.facts for f in rule.get('present', [])):
            return False
        if any(f in self.facts for f in rule.get('absent', [])):
            return False
        kind = rule['type']
        if kind == 'facts':
            return True
        if kind == 'lane_blocked':
            return self.hits.get(name, 0) >= 2
        if kind == 'in_region':
            x0, y0, x1, y1 = self.layout[rule['region']]
            m = rule['margin']
            return x0 - m <= self.pose[0] <= x1 + m and y0 - m <= self.pose[1] <= y1 + m
        if kind == 'at_point':
            p = self.layout[rule['point']]
            return math.hypot(self.pose[0] - p['x'], self.pose[1] - p['y']) < rule['radius']
        raise ValueError(f'Unknown rule type {kind}')

    def publish(self):
        if self.pose is None or self.scan is None:
            return      # say nothing until both sensors are alive
        active = sorted(n for n, r in self.rules.items() if self.holds(n, r))
        if active != self.last:
            self.get_logger().info(f'[SITUATIONS] {", ".join(active) or "(none)"}')
            self.last = active
        self.pub.publish(String(data=','.join(active)))


def main():
    rclpy.init()
    try:
        rclpy.spin(SituationNode())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
