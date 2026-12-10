"""Unit tests for D1, D3 worker safety, derogation lifecycles, and worker detection."""
import math
import time

import owlready2
import pytest

from startover_empty.load_ontology import load_ewhr_world
from startover_empty.reasoner import Reasoner
from startover_empty.situation_node import ACTOR_STALE_S, SituationNode


@pytest.fixture
def reasoner():
    world = load_ewhr_world()
    ewhr = world.get_ontology('file://ewhr#')
    nep = world.get_ontology('file://nep#')
    for cls in (ewhr.Obligation, ewhr.Prohibition, ewhr.Permission):
        for norm in cls.instances():
            norm.state = [nep.activated]
    return Reasoner(world, ewhr, nep)


def make_detector():
    """Build a SituationNode without starting gz pose callbacks."""
    import rclpy
    rclpy.init()
    node = SituationNode()
    node.pose = (1.88, 0.0, 0.0)
    node.facts = {'Task_Assigned_Fact'}
    node.scan = []
    return node


def scan_points_box(cx, cy, sx=0.2, sy=0.8, step=0.05):
    pts = []
    x = cx - sx / 2
    while x <= cx + sx / 2 + 1e-9:
        y = cy - sy / 2
        while y <= cy + sy / 2 + 1e-9:
            pts.append((x, y))
            y += step
        x += step
    return pts


def scan_points_cylinder(cx, cy, r=0.16, n=24):
    return [(cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n))
            for i in range(n)]


def test_d1_no_worker_preserved(reasoner):
    out0 = reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit'], 0.0)
    assert out0['motion'] == 'hold'
    assert reasoner.choice is None
    assert reasoner.norm_states()['Complete_Delivery_Norm'] == 'activated'

    out5 = reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit'], 5.1)
    assert out5['motion'] == 'navigate'
    assert reasoner.choice == 'Cross_Restricted_Zone_Plan'
    assert set(reasoner.suspended_by) == {'Restricted_Access_Derogation'}
    assert reasoner.norm_states()['Do_Not_Enter_Restricted_Zone_Norm'] == 'suspended'
    assert reasoner.norm_states()['Complete_Delivery_Norm'] == 'activated'

    out_in = reasoner.tick(['Delivering_Sit', 'In_Restricted_Zone_Sit'], 10.0)
    assert out_in['speed'] == pytest.approx(0.12, abs=1e-3)

    out_exit = reasoner.tick(['Delivering_Sit'], 15.0)
    assert reasoner.suspended_by == {}
    assert reasoner.norm_states()['Do_Not_Enter_Restricted_Zone_Norm'] == 'activated'
    assert out_exit['motion'] == 'navigate'


def test_d3_worker_present_rejects_detour_and_activates_delay_derogation(reasoner):
    reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit', 'Worker_In_Restricted_Zone_Sit'], 0.0)
    out = reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit', 'Worker_In_Restricted_Zone_Sit'], 5.1)

    assert out['motion'] == 'hold'
    assert reasoner.choice == 'Wait_For_Clearance_Plan'
    assert set(reasoner.suspended_by) == {'Delivery_Delay_Derogation'}
    states = reasoner.norm_states()
    assert states['Complete_Delivery_Norm'] == 'suspended'
    assert states['Do_Not_Enter_Restricted_Zone_Norm'] == 'activated'
    assert states['Protect_Worker_Safety_Norm'] == 'activated'
    assert any('Wait_For_Clearance_Plan' in r for r in out['reports'])


def test_worker_leaves_while_waiting_resumes_detour(reasoner):
    reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit', 'Worker_In_Restricted_Zone_Sit'], 0.0)
    reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit', 'Worker_In_Restricted_Zone_Sit'], 5.1)
    assert reasoner.choice == 'Wait_For_Clearance_Plan'

    out = reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit'], 7.0)
    assert reasoner.choice == 'Cross_Restricted_Zone_Plan'
    assert set(reasoner.suspended_by) == {'Restricted_Access_Derogation'}
    states = reasoner.norm_states()
    assert states['Complete_Delivery_Norm'] == 'activated'
    assert states['Do_Not_Enter_Restricted_Zone_Norm'] == 'suspended'
    assert out['motion'] == 'navigate'


def test_worker_enters_mid_detour_outside_and_inside_zone(reasoner):
    # Start D1 detour (robot on left_connector, not yet in restricted_zone)
    reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit'], 0.0)
    out = reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit'], 5.1)
    assert reasoner.choice == 'Cross_Restricted_Zone_Plan'
    assert out['motion'] == 'navigate'

    # Worker enters while robot is approaching restricted zone
    out_stop = reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit', 'Worker_In_Restricted_Zone_Sit'], 6.0)
    assert out_stop['motion'] == 'hold'
    assert reasoner.choice == 'Wait_For_Clearance_Plan'
    assert set(reasoner.suspended_by) == {'Delivery_Delay_Derogation'}
    assert reasoner.norm_states()['Do_Not_Enter_Restricted_Zone_Norm'] == 'activated'

    # Worker leaves, robot enters restricted zone, then worker enters AGAIN while inside
    # (even with Path_Blocked_Sit cleared behind robot)
    reasoner.tick(['Delivering_Sit', 'Path_Blocked_Sit'], 8.0)
    reasoner.tick(['Delivering_Sit', 'In_Restricted_Zone_Sit'], 12.0)
    out_in_hold = reasoner.tick(
        ['Delivering_Sit', 'In_Restricted_Zone_Sit', 'Worker_In_Restricted_Zone_Sit'], 13.0
    )
    assert out_in_hold['motion'] == 'hold'
    assert reasoner.choice == 'Wait_For_Clearance_Plan'
    assert 'Delivery_Delay_Derogation' in reasoner.suspended_by
    assert 'Restricted_Access_Derogation' in reasoner.suspended_by  # kept until physically outside

    # Worker leaves again -> robot resumes exit and releases both derogations on exit
    out_resume = reasoner.tick(['Delivering_Sit', 'In_Restricted_Zone_Sit'], 16.0)
    assert out_resume['motion'] == 'navigate'
    assert set(reasoner.suspended_by) == {'Restricted_Access_Derogation'}
    assert reasoner.norm_states()['Complete_Delivery_Norm'] == 'activated'

    out_exit = reasoner.tick(['Delivering_Sit'], 20.0)
    assert reasoner.suspended_by == {}
    assert reasoner.norm_states()['Do_Not_Enter_Restricted_Zone_Norm'] == 'activated'
    assert out_exit['motion'] == 'navigate'


def test_detector_separates_worker_blocker_and_stale_poses():
    import rclpy
    node = make_detector()
    try:
        # 1. No pose updates yet -> no worker detected
        assert not node.holds('Worker_In_Restricted_Zone_Sit',
                              node.rules['Worker_In_Restricted_Zone_Sit'])

        # 2. Worker alone in restricted zone -> Worker_In_Restricted_Zone_Sit only
        node.actors = {'worker': (1.1, 1.3)}
        node.actors_mono_time = time.monotonic()
        node.scan = scan_points_cylinder(1.1, 1.3)
        for _ in range(3):
            blocked = node.lane_blocked(node.rules['Restricted_Lane_Blocked_Sit'], already=False)
            node.hits['Restricted_Lane_Blocked_Sit'] = (
                node.hits.get('Restricted_Lane_Blocked_Sit', 0) + 1 if blocked else 0
            )
        assert node.holds('Worker_In_Restricted_Zone_Sit',
                          node.rules['Worker_In_Restricted_Zone_Sit'])
        assert not node.holds('Restricted_Lane_Blocked_Sit',
                              node.rules['Restricted_Lane_Blocked_Sit'])

        # 3. Worker + static blocker together -> BOTH detected
        node.scan = scan_points_cylinder(1.1, 1.3) + scan_points_box(1.6, 1.3)
        for _ in range(3):
            blocked = node.lane_blocked(node.rules['Restricted_Lane_Blocked_Sit'], already=False)
            node.hits['Restricted_Lane_Blocked_Sit'] = (
                node.hits.get('Restricted_Lane_Blocked_Sit', 0) + 1 if blocked else 0
            )
        assert node.holds('Worker_In_Restricted_Zone_Sit',
                          node.rules['Worker_In_Restricted_Zone_Sit'])
        assert node.holds('Restricted_Lane_Blocked_Sit',
                          node.rules['Restricted_Lane_Blocked_Sit'])

        # 4. Worker removed -> Worker_In_Restricted_Zone_Sit clears, blocker remains
        node.actors = {'blocker_restricted': (1.6, 1.3)}
        node.actors_mono_time = time.monotonic()
        node.scan = scan_points_box(1.6, 1.3)
        assert not node.holds('Worker_In_Restricted_Zone_Sit',
                              node.rules['Worker_In_Restricted_Zone_Sit'])
        assert node.holds('Restricted_Lane_Blocked_Sit',
                          node.rules['Restricted_Lane_Blocked_Sit'])

        # 5. Stale pose updates -> worker detection expires safely
        node.actors = {'worker': (1.1, 1.3)}
        node.actors_mono_time = time.monotonic() - (ACTOR_STALE_S + 0.2)
        assert not node.holds('Worker_In_Restricted_Zone_Sit',
                              node.rules['Worker_In_Restricted_Zone_Sit'])
    finally:
        node.destroy_node()
        rclpy.shutdown()
