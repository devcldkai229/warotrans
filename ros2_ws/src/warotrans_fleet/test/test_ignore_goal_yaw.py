"""Endpoints have no heading (operator 2026-11-29): the robot only has to reach the position."""

import math

import pytest
from fleet_fakes import Harness, navigate

from warotrans_fleet.navigator import STATUS_CANCELED, STATUS_SUCCEEDED

CMD = "11111111-1111-1111-1111-111111111111"
GOAL = (4.25, 2.10, 1.5708)


def _harness(pose: dict, ignore: bool = True):
    return Harness(
        arrival_pose=lambda: pose["p"],
        arrival_settle_sec=0.9,
        localization_refresh=lambda: None,
        arrival_max_refines=2,
        ignore_goal_yaw=ignore,
    )


def _settle(h: Harness) -> None:
    for _ in range(4):
        h.tick(0.3)


def test_the_goal_sent_to_nav2_faces_the_way_the_robot_drives():
    pose = {"p": (3.25, 2.10, -2.0)}  # 1 m west of the goal, facing elsewhere
    h = _harness(pose)
    h.send(navigate(CMD))
    goal = h.nav.goals[0][0]
    assert (goal.x, goal.y) == pytest.approx(GOAL[:2])
    assert goal.yaw == pytest.approx(0.0)  # heading west -> east, not the endpoint's 1.5708


def test_a_robot_already_on_the_goal_keeps_its_own_heading():
    pose = {"p": (GOAL[0] + 0.01, GOAL[1], 2.5)}
    h = _harness(pose)
    h.send(navigate(CMD))
    assert h.nav.goals[0][0].yaw == pytest.approx(2.5)


def test_arrival_on_the_position_with_any_heading_succeeds_without_a_redrive():
    pose = {"p": (3.25, 2.10, 0.0)}
    h = _harness(pose)
    h.send(navigate(CMD))
    h.nav.accept()
    pose["p"] = (GOAL[0] + 0.02, GOAL[1], math.pi)  # on the spot, facing the opposite way of anything
    h.nav.finish(STATUS_SUCCEEDED)
    _settle(h)
    result = h.recorder.results[0]
    assert result["outcome"] == "SUCCEEDED"
    assert result["result"]["refineCount"] == 0
    assert result["result"]["arrivalOutOfTolerance"] is False
    assert len(h.nav.goals) == 1


def test_a_position_miss_is_still_driven_again():
    pose = {"p": (3.25, 2.10, 0.0)}
    h = _harness(pose)
    h.send(navigate(CMD))
    h.nav.accept()
    pose["p"] = (GOAL[0] - 0.20, GOAL[1], 0.0)
    h.nav.finish(STATUS_SUCCEEDED)
    _settle(h)
    assert h.recorder.results == []
    assert len(h.nav.goals) == 2


def test_off_keeps_the_endpoint_heading():
    pose = {"p": (3.25, 2.10, 0.0)}
    h = _harness(pose, ignore=False)
    h.send(navigate(CMD))
    assert h.nav.goals[0][0].yaw == pytest.approx(GOAL[2])


def test_a_parking_goal_keeps_its_heading_when_the_backend_asks_for_it():
    pose = {"p": (3.25, 2.10, 0.0)}
    h = _harness(pose)  # ignore_goal_yaw on, but the backend says this endpoint has a heading
    h.send(navigate(CMD, headingRequired=True))
    goal = h.nav.goals[0][0]
    assert goal.yaw == pytest.approx(GOAL[2])
    assert goal.heading_required is True


def test_a_parking_goal_missed_by_its_heading_is_driven_again():
    pose = {"p": (3.25, 2.10, 0.0)}
    h = _harness(pose)
    h.send(navigate(CMD, headingRequired=True))
    h.nav.accept()
    pose["p"] = (GOAL[0], GOAL[1], GOAL[2] + 0.6)
    h.nav.finish(STATUS_SUCCEEDED)
    _settle(h)
    assert h.recorder.results == []
    assert len(h.nav.goals) == 2


def test_a_shelf_goal_ignores_its_heading_even_with_ignore_goal_yaw_off():
    pose = {"p": (3.25, 2.10, 0.0)}
    h = _harness(pose, ignore=False)
    h.send(navigate(CMD, headingRequired=False))
    goal = h.nav.goals[0][0]
    assert goal.yaw == pytest.approx(0.0)
    assert goal.heading_required is False


def _path_into_goal_from_north():
    """Nav2 path that goes round and comes into the goal (4.25, 2.10) from the north, heading south."""
    pts = [(3.25, 2.10), (3.25, 2.60), (3.80, 2.90), (4.25, 2.90), (4.25, 2.50), (4.25, 2.30), (4.25, 2.10)]
    return [(x, y, 0.0) for x, y in pts]


def test_the_goal_takes_the_heading_the_nav2_path_arrives_with():
    # Lab V032 2026-12-02 H2: the straight-line yaw pointed north, the path came in from the north: a half turn on the
    # goal slid the robot 9 cm off it.
    pose = {"p": (3.25, 2.10, 0.0)}
    h = _harness(pose)
    h.send(navigate(CMD))
    h.nav.accept()
    assert h.nav.goals[0][0].yaw == pytest.approx(0.0)
    h.move.on_nav2_plan(_path_into_goal_from_north())
    assert len(h.nav.cancel_requests) == 1
    h.nav.answer_cancel(True)
    h.nav.finish(STATUS_CANCELED)
    assert len(h.nav.goals) == 2
    assert h.nav.goals[1][0].yaw == pytest.approx(-math.pi / 2, abs=1e-6)
    # Only once per command: the next plans leave it alone.
    h.nav.accept()
    h.move.on_nav2_plan(_path_into_goal_from_north())
    assert len(h.nav.cancel_requests) == 1


def test_a_path_that_arrives_the_straight_way_changes_nothing():
    pose = {"p": (3.25, 2.10, 0.0)}
    h = _harness(pose)
    h.send(navigate(CMD))
    h.nav.accept()
    h.move.on_nav2_plan([(3.25 + 0.1 * k, 2.10, 0.0) for k in range(11)])
    assert h.nav.cancel_requests == []


def test_near_the_end_of_the_path_the_goal_is_not_sent_again():
    pose = {"p": (4.25, 2.40, -1.57)}
    h = _harness(pose)
    h.send(navigate(CMD))
    h.nav.accept()
    h.move.on_nav2_plan([(4.25, 2.40, 0.0), (4.25, 2.30, 0.0), (4.25, 2.20, 0.0), (4.25, 2.10, 0.0)])
    assert h.nav.cancel_requests == []


def test_a_goal_with_a_required_heading_is_never_re_aimed():
    pose = {"p": (3.25, 2.10, 0.0)}
    h = _harness(pose, ignore=False)
    h.send(navigate(CMD))
    h.nav.accept()
    h.move.on_nav2_plan(_path_into_goal_from_north())
    assert h.nav.cancel_requests == []
