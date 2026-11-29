"""Endpoints have no heading (operator 2026-11-29): the robot only has to reach the position."""

import math

import pytest
from fleet_fakes import Harness, navigate

from warotrans_fleet.navigator import STATUS_SUCCEEDED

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
