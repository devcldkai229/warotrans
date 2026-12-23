"""Cruise speed from the backend's robot settings (NAVIGATE payload.maxSpeedMps), up to the 0.40 m/s ceiling."""

import pytest
from fleet_fakes import Harness, navigate

from warotrans_fleet.command_contract import CommandRejected, parse_navigate_target
from warotrans_fleet.cruise_speed import CruiseSpeed, capped_speeds


def _speed(ok: bool = True):
    applied: list[float] = []

    def apply(v: float) -> bool:
        if ok:
            applied.append(v)
        return ok

    return CruiseSpeed(apply), applied


def test_the_payload_carries_an_optional_positive_speed():
    base = {"frameId": "map", "x": 1.0, "y": 2.0, "yaw": 0.0}
    assert parse_navigate_target({**base, "maxSpeedMps": 0.2}, map_frame="map").max_speed == 0.2
    assert parse_navigate_target(base, map_frame="map").max_speed is None
    for bad in (0, -0.1, "fast"):
        with pytest.raises(CommandRejected):
            parse_navigate_target({**base, "maxSpeedMps": bad}, map_frame="map")


def test_any_speed_up_to_the_ceiling_is_applied_and_none_restores_the_tuned_speed():
    cs, applied = _speed()
    cs.set_tuned(0.28)
    assert cs.on_navigate(0.20) == 0.20
    assert cs.on_navigate(0.20) is None            # unchanged: no parameter call
    assert cs.on_navigate(0.38) == 0.38            # faster than tuned is allowed up to the ceiling
    assert cs.on_navigate(0.90) == 0.40            # never above 0.40 m/s, whatever arrives
    assert cs.on_navigate(None) == 0.28            # nothing set in the backend: the tuned speed, as before
    assert applied == [0.20, 0.38, 0.40, 0.28]


def test_a_request_before_the_tuned_speed_is_known_is_applied_once_it_is():
    cs, applied = _speed()
    assert cs.on_navigate(0.2) is None
    cs.set_tuned(0.35)
    assert applied == [0.2] and cs.current == 0.2


def test_an_unreachable_controller_is_retried_on_the_next_goal():
    cs, applied = _speed(ok=False)
    cs.set_tuned(0.3)
    assert cs.on_navigate(0.2) is None and cs.current == 0.3


def test_the_move_handler_tells_the_speed_before_each_goal():
    h = Harness()
    seen: list = []
    h.move.cruise_speed = seen.append
    h.send(navigate(maxSpeedMps=0.22))
    assert seen == [0.22] and len(h.nav.goals) == 1


def test_a_lower_robot_ceiling_also_cuts_the_tuned_speed():
    """RBT-002 (8 V motors on a 12 V pack, at most 70 %): ceiling 0.30 caps both a request and Nav2's tuned speed."""
    applied: list[float] = []
    s = CruiseSpeed(lambda v: applied.append(v) or True, ceiling=0.30)
    s.set_tuned(0.35)
    assert s.on_navigate(None) == 0.30
    assert s.on_navigate(0.40) is None and s.current == 0.30   # already at the ceiling: nothing to change
    assert s.on_navigate(0.20) == 0.20
    assert applied == [0.30, 0.20]


def test_docking_controllers_never_drive_faster_than_the_robot_speed_setting():
    # 2026-12-16: robot set to 0.10 m/s on the web, FollowPathReverse still backed out at its own 0.20 m/s.
    tuned = {"FollowPathReverse.desired_linear_vel": 0.20, "FollowPathDock.desired_linear_vel": 0.15,
             "FollowPathAlign.desired_linear_vel": 0.05}
    assert capped_speeds(tuned, 0.10) == {"FollowPathReverse.desired_linear_vel": 0.10,
                                          "FollowPathDock.desired_linear_vel": 0.10,
                                          "FollowPathAlign.desired_linear_vel": 0.05}
    # A faster setting never speeds the docking stages up: they keep their own tuned speed.
    assert capped_speeds(tuned, 0.35) == tuned
    assert capped_speeds({"X.desired_linear_vel": 0.0}, 0.2) == {}
