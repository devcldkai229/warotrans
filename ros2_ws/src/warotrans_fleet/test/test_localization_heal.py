"""Self-heal of a stationary robot's AMCL pose: when it may run, and which matches it takes."""

import math

from test_scan_match_localizer import ASYMMETRIC, SYMMETRIC, _scan
from warotrans_fleet.localization_heal import HealGate, healed_pose, untrusted_reason
from warotrans_fleet.scan_match_localizer import LikelihoodField


def _still_gate(**kw):
    g = HealGate(still_sec=3.0, cooldown_sec=15.0, **kw)
    g.observe_motion(0.0, 0.0, 0.0)
    return g


def test_only_a_high_covariance_or_a_lost_scan_fit_is_worth_a_heal():
    assert untrusted_reason("AMCL_COVARIANCE_HIGH xy_std=0.1 yaw_std=0.64", False).startswith("AMCL_COVARIANCE_HIGH")
    assert untrusted_reason(None, True) == "SCAN_FIT_LOST"
    assert untrusted_reason("NO_OPERATOR_INITIAL_POSE", True) == "SCAN_FIT_LOST"
    assert untrusted_reason("NO_AMCL_POSE", False) is None
    assert untrusted_reason(None, False) is None


def test_waits_until_the_robot_has_stood_still_long_enough():
    g = _still_gate()
    assert not g.due(2.0, untrusted=True, operator_pose=True)
    assert g.due(3.5, untrusted=True, operator_pose=True)
    g.observe_motion(4.0, 0.05, 0.0)  # it moves: the clock starts again
    assert not g.due(5.0, untrusted=True, operator_pose=True)
    g.observe_motion(5.0, 0.0, 0.005)
    assert g.due(8.1, untrusted=True, operator_pose=True)


def test_never_before_an_operator_pose_nor_on_a_trusted_pose_nor_while_busy():
    g = _still_gate()
    assert not g.due(10.0, untrusted=True, operator_pose=False)
    assert not g.due(10.0, untrusted=False, operator_pose=True)
    assert not g.due(10.0, untrusted=True, operator_pose=True, busy=True)


def test_cooldown_and_a_cap_on_attempts():
    g = _still_gate(max_attempts=2, window_sec=100.0)
    assert g.due(5.0, untrusted=True, operator_pose=True)
    g.attempted(5.0)
    assert not g.due(10.0, untrusted=True, operator_pose=True)
    assert g.due(21.0, untrusted=True, operator_pose=True)
    g.attempted(21.0)
    assert not g.due(60.0, untrusted=True, operator_pose=True)  # 2 in 100 s: a human is needed
    assert g.due(106.0, untrusted=True, operator_pose=True)  # the first one left the window


def test_heals_a_drifted_pose_to_the_true_one():
    field = LikelihoodField(ASYMMETRIC)
    true_x, true_y, true_yaw = 2.6, 0.6, math.radians(70)
    points = _scan(ASYMMETRIC, true_x, true_y, true_yaw)
    got = healed_pose(field, points, true_x + 0.06, true_y - 0.04, true_yaw + math.radians(5))
    assert got is not None
    x, y, yaw, fit = got
    assert math.hypot(x - true_x, y - true_y) < 0.06
    assert abs(yaw - true_yaw) < math.radians(4)
    assert fit >= 0.85


def test_refuses_a_pose_far_from_where_amcl_thinks():
    field = LikelihoodField(ASYMMETRIC)
    points = _scan(ASYMMETRIC, 2.6, 0.6, math.radians(70))
    assert healed_pose(field, points, 3.3, 1.4, math.radians(70)) is None


def test_refuses_to_turn_the_robot_round():
    field = LikelihoodField(ASYMMETRIC)
    points = _scan(ASYMMETRIC, 2.6, 0.6, math.radians(70))
    assert healed_pose(field, points, 2.6, 0.6, math.radians(70) + math.pi) is None


def test_refuses_a_pose_that_fits_badly():
    # Nothing near the AMCL pose fits the scan well (the robot is elsewhere): no heal.
    field = LikelihoodField(ASYMMETRIC)
    points = _scan(ASYMMETRIC, 2.6, 0.6, math.radians(70))
    assert healed_pose(field, points, 1.5, 2.4, math.radians(70)) is None


def test_a_symmetric_room_still_heals_a_small_drift():
    # Lab V032 2026-12-02 H12: in a room that looks the same turned round, the matcher calls the true pose AMBIGUOUS
    # (its rival is the half turn). A heal never turns the robot round, so the rival does not count.
    field = LikelihoodField(SYMMETRIC)
    points = _scan(SYMMETRIC, 1.2, 1.0, 0.0)
    got = healed_pose(field, points, 1.2 + 0.08, 1.0 - 0.05, 0.06)
    assert got is not None
    x, y, yaw, fit = got
    assert math.hypot(x - 1.2, y - 1.0) < 0.06 and abs(yaw) < math.radians(4) and fit >= 0.9
