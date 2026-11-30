"""STOP / RESUME / LOCALIZE from the backend: the hold blocks MOVEs and is reported; LOCALIZE refuses a running MOVE."""

import logging

from fleet_fakes import ROBOT, Recorder

from warotrans_fleet.command_router import AckDecision, CommandRouter
from warotrans_fleet.control_command_handlers import (
    LocalizeCommandHandler,
    MotionHold,
    ResumeCommandHandler,
    StopCommandHandler,
)
from warotrans_fleet.payload_builder import build_telemetry


def _body(command_id: str, command_type: str, payload: dict | None = None) -> dict:
    return {
        "schemaVersion": 1,
        "messageId": "m",
        "commandId": command_id,
        "robotCode": ROBOT,
        "type": command_type,
        "payload": payload or {},
    }


class FakeMove:
    """Stands in for the MOVE handler: refuses while held, like MoveCommandHandler does."""

    command_type = "NAVIGATE_TO_POSE"

    def __init__(self, hold: MotionHold) -> None:
        self.hold = hold
        self.active: str | None = None
        self.halted: list[str | None] = []

    def handle(self, command, session):
        if self.hold.held:
            from warotrans_fleet.command_contract import CommandRejected

            raise CommandRejected("MOTION_HELD", "held")
        self.active = command.command_id
        return AckDecision.accept()

    def halt(self):
        self.halted.append(self.active)
        cancelled, self.active = self.active, None
        return cancelled


def _setup():
    rec = Recorder()
    router = CommandRouter(robot_code=ROBOT, publisher=rec, log=logging.getLogger("t"))
    hold = MotionHold()
    move = FakeMove(hold)
    gate: list[bool] = []
    poses: list[tuple[float, float, float]] = []
    router.register(move)
    router.register(StopCommandHandler(hold, move.halt, gate.append, logging.getLogger("t")))
    router.register(ResumeCommandHandler(hold, gate.append, logging.getLogger("t")))
    router.register(
        LocalizeCommandHandler(lambda x, y, yaw: poses.append((x, y, yaw)), busy=lambda: move.active is not None,
                               log=logging.getLogger("t"))
    )
    return rec, router, hold, move, gate, poses


def test_stop_holds_cancels_the_running_move_and_refuses_new_ones_until_resume():
    rec, router, hold, move, gate, _ = _setup()
    router.handle_message(_body("nav-1", "NAVIGATE_TO_POSE"))
    assert move.active == "nav-1"

    router.handle_message(_body("stop-1", "STOP", {"mode": "PAUSE", "reason": "operator"}))

    assert hold.held and hold.mode == "PAUSE"
    assert move.halted == ["nav-1"]
    assert gate == [True]
    stop_result = rec.results[-1]
    assert stop_result["commandId"] == "stop-1" and stop_result["outcome"] == "SUCCEEDED"

    router.handle_message(_body("nav-2", "NAVIGATE_TO_POSE"))
    refused = rec.acks[-1]
    assert refused["commandId"] == "nav-2" and refused["accepted"] is False and refused["reasonCode"] == "MOTION_HELD"

    router.handle_message(_body("resume-1", "RESUME"))
    assert not hold.held
    assert gate == [True, False]
    router.handle_message(_body("nav-3", "NAVIGATE_TO_POSE"))
    assert rec.acks[-1]["accepted"] is True


def test_an_unknown_stop_mode_is_treated_as_stop():
    rec, router, hold, *_ = _setup()
    router.handle_message(_body("stop-1", "STOP", {"mode": "WHATEVER"}))
    assert hold.mode == "STOP"


def test_localize_publishes_the_pose_and_is_refused_while_a_move_runs():
    rec, router, hold, move, _, poses = _setup()
    router.handle_message(_body("loc-1", "LOCALIZE", {"x": 0.495, "y": 3.722, "yaw": 3.14159, "frameId": "map"}))
    assert poses == [(0.495, 3.722, 3.14159)]
    assert rec.results[-1]["outcome"] == "SUCCEEDED"

    router.handle_message(_body("nav-1", "NAVIGATE_TO_POSE"))
    router.handle_message(_body("loc-2", "LOCALIZE", {"x": 1.0, "y": 1.0, "yaw": 0.0, "frameId": "map"}))
    assert rec.acks[-1]["accepted"] is False and rec.acks[-1]["reasonCode"] == "BUSY"
    assert len(poses) == 1


def test_localize_rejects_a_bad_payload():
    rec, router, _, _, _, poses = _setup()
    router.handle_message(_body("loc-1", "LOCALIZE", {"x": "a", "y": 1.0, "yaw": 0.0}))
    assert rec.acks[-1]["accepted"] is False and rec.acks[-1]["reasonCode"] == "INVALID_PAYLOAD"
    assert poses == []


def test_telemetry_reports_the_hold():
    common = dict(robot_code=ROBOT, boot_id="b", sequence=1, map_version_code="M", pose=None, battery_percent=None,
                  navigation_status="IDLE", localization_status="LOCALIZED", linear_velocity=0.0, angular_velocity=0.0)
    assert build_telemetry(**common, motion_hold=True)["motionHold"] is True
    assert build_telemetry(**common)["motionHold"] is None


def test_the_real_move_handler_refuses_while_held_and_halt_cancels_its_goal():
    from fleet_fakes import Harness, navigate
    from warotrans_fleet.navigator import STATUS_CANCELED

    held = {"value": False}
    h = Harness(motion_hold_active=lambda: held["value"])
    h.send(navigate("11111111-1111-1111-1111-111111111111"))
    h.nav.accept()
    assert h.move.active_command_id == "11111111-1111-1111-1111-111111111111"

    assert h.move.halt() == "11111111-1111-1111-1111-111111111111"
    assert "nav2_cancel" in h.recorder.kinds()
    h.nav.finish(STATUS_CANCELED)

    held["value"] = True
    h.send(navigate("33333333-3333-3333-3333-333333333333"))
    refused = h.recorder.acks[-1]
    assert refused["commandId"] == "33333333-3333-3333-3333-333333333333"
    assert refused["accepted"] is False and refused["reasonCode"] == "MOTION_HELD"


# ---- STEP_BACK (Zones traffic, lab 2026-11-28) ----

from warotrans_fleet.control_command_handlers import StepBackCommandHandler, step_back_poses  # noqa: E402


def _step_back_setup(*, granted=True, refuse_piece=None, held=False, refuse_spin=False, with_spin=True):
    rec = Recorder()
    router = CommandRouter(robot_code=ROBOT, publisher=rec, log=logging.getLogger("t"))
    calls = {"proposed": [], "pieces": [], "finished": [], "now": 0.0, "spins": []}

    def spin(angle):
        calls["spins"].append(angle)
        return "SPIN_NOT_CLEAR" if refuse_spin else None

    def backup(distance, speed):
        calls["pieces"].append(round(distance, 3))
        return "REAR_NOT_CLEAR" if refuse_piece is not None and len(calls["pieces"]) == refuse_piece else None

    def sleep(dt):
        calls["now"] += dt

    handler = StepBackCommandHandler(
        held=lambda: held,
        busy=lambda: False,
        pose=lambda: (1.0, 0.0, 0.0),
        propose=lambda poses, cid: calls["proposed"].append((poses, cid)),
        grant_ready=lambda cid: granted,
        backup=backup,
        finish=lambda cid: calls["finished"].append(cid),
        log=logging.getLogger("t"),
        grant_timeout_sec=2.0,
        sleep=sleep,
        monotonic=lambda: calls["now"],
        run_async=lambda fn: fn(),
        spin=spin if with_spin else None,
    )
    router.register(handler)
    return rec, router, calls, handler


def test_step_back_proposes_the_reverse_line_then_backs_off_in_guarded_pieces():
    rec, router, calls, handler = _step_back_setup()
    router.handle_message(_body("sb-1", "STEP_BACK", {"distanceM": 0.30, "speedMps": 0.08}))

    poses, cid = calls["proposed"][0]
    assert cid == "sb-1"
    assert poses[0] == (1.0, 0.0, 0.0) and abs(poses[-1][0] - 0.70) < 1e-9 and all(p[2] == 0.0 for p in poses)
    assert calls["pieces"] == [0.1, 0.1, 0.1]
    assert calls["finished"] == ["sb-1"] and handler.active is None
    result = rec.results[-1]
    assert result["outcome"] == "SUCCEEDED" and result["result"]["distanceM"] == 0.3


def test_step_back_without_a_grant_does_not_move_and_fails():
    rec, router, calls, _ = _step_back_setup(granted=False)
    router.handle_message(_body("sb-2", "STEP_BACK", {"distanceM": 0.30}))
    assert calls["pieces"] == []
    assert rec.results[-1]["outcome"] == "FAILED" and rec.results[-1]["errorCode"] == "TRAFFIC_NOT_GRANTED"
    assert calls["finished"] == ["sb-2"]


def test_step_back_stops_at_the_first_refused_piece_and_reports_how_far_it_got():
    rec, router, calls, _ = _step_back_setup(refuse_piece=2)
    router.handle_message(_body("sb-3", "STEP_BACK", {"distanceM": 0.30}))
    assert calls["pieces"] == [0.1, 0.1]
    result = rec.results[-1]
    assert result["outcome"] == "SUCCEEDED"
    assert result["result"]["distanceM"] == 0.1 and result["result"]["stoppedBy"] == "REAR_NOT_CLEAR"


def test_step_back_is_refused_while_motion_is_held_or_the_distance_is_out_of_range():
    rec, router, calls, _ = _step_back_setup(held=True)
    router.handle_message(_body("sb-4", "STEP_BACK", {"distanceM": 0.30}))
    assert rec.acks[-1]["accepted"] is False and rec.acks[-1]["reasonCode"] == "BUSY"
    rec, router, calls, _ = _step_back_setup()
    router.handle_message(_body("sb-5", "STEP_BACK", {"distanceM": 0.9}))
    assert rec.acks[-1]["accepted"] is False and rec.acks[-1]["reasonCode"] == "INVALID_PAYLOAD"
    assert calls["proposed"] == []


def test_step_back_poses_follow_the_heading_backwards():
    poses = step_back_poses((0.0, 0.0, 1.5707963267948966), 0.2)
    assert abs(poses[-1][0]) < 1e-9 and abs(poses[-1][1] + 0.2) < 1e-9


def test_step_back_then_turns_away_and_proposes_the_turned_heading():
    # Lab 2026-11-29: a straight reverse put the pair back on the same line; the host now asks for a turn away.
    rec, router, calls, _ = _step_back_setup()
    router.handle_message(_body("sb-6", "STEP_BACK", {"distanceM": 0.20, "turnRad": 0.6}))
    poses, _ = calls["proposed"][0]
    assert abs(poses[-1][2] - 0.6) < 1e-9 and abs(poses[-2][0] - poses[-1][0]) < 1e-9
    assert calls["pieces"] == [0.1, 0.1] and calls["spins"] == [0.6]
    result = rec.results[-1]
    assert result["outcome"] == "SUCCEEDED" and result["result"]["turnedRad"] == 0.6


def test_a_refused_turn_still_counts_as_a_step_back_and_no_spin_means_straight_only():
    rec, router, calls, _ = _step_back_setup(refuse_spin=True)
    router.handle_message(_body("sb-7", "STEP_BACK", {"distanceM": 0.10, "turnRad": -0.6}))
    result = rec.results[-1]
    assert result["outcome"] == "SUCCEEDED"
    assert result["result"]["turnedRad"] == 0.0 and result["result"]["turnStoppedBy"] == "SPIN_NOT_CLEAR"

    rec, router, calls, _ = _step_back_setup(with_spin=False)
    router.handle_message(_body("sb-8", "STEP_BACK", {"distanceM": 0.10, "turnRad": 0.6}))
    assert calls["spins"] == [] and "turnedRad" not in rec.results[-1]["result"]

    rec, router, calls, _ = _step_back_setup()
    router.handle_message(_body("sb-9", "STEP_BACK", {"distanceM": 0.10, "turnRad": 2.0}))
    assert rec.acks[-1]["accepted"] is False and rec.acks[-1]["reasonCode"] == "INVALID_PAYLOAD"

def test_step_back_then_backs_on_at_the_turned_heading_sideways_out_of_the_way():
    # Lab 2026-11-30: backing straight off and turning on the spot left the robot on the other robot's way; the host now
    # asks it to back on after the turn (thenBackM), which shifts it sideways.
    import math

    rec, router, calls, _ = _step_back_setup()
    router.handle_message(_body("sb-10", "STEP_BACK", {"distanceM": 0.20, "turnRad": 0.8, "thenBackM": 0.25}))
    poses, _ = calls["proposed"][0]
    ex, ey, eyaw = poses[-1]
    assert abs(eyaw - 0.8) < 1e-9
    assert abs(ex - (0.8 - 0.25 * math.cos(0.8))) < 1e-9 and abs(ey + 0.25 * math.sin(0.8)) < 1e-9
    assert calls["pieces"] == [0.1, 0.1, 0.1, 0.1, 0.05] and calls["spins"] == [0.8]
    assert rec.results[-1]["result"]["thenBackM"] == 0.25


def test_back_on_after_the_turn_needs_the_turn_and_a_short_distance():
    rec, router, calls, _ = _step_back_setup(refuse_spin=True)
    router.handle_message(_body("sb-11", "STEP_BACK", {"distanceM": 0.10, "turnRad": 0.8, "thenBackM": 0.3}))
    assert calls["pieces"] == [0.1] and rec.results[-1]["result"]["thenBackM"] == 0.0

    rec, router, calls, _ = _step_back_setup()
    router.handle_message(_body("sb-12", "STEP_BACK", {"distanceM": 0.10, "turnRad": 0.8, "thenBackM": 0.9}))
    assert rec.acks[-1]["accepted"] is False and rec.acks[-1]["reasonCode"] == "INVALID_PAYLOAD"
