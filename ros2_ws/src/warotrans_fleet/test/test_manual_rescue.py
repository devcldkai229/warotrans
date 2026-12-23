"""MANUAL_RESCUE: the robot cancels its MOVE, refuses NAVIGATE meanwhile, ends by itself after maxSeconds."""

import logging

from fleet_fakes import ROBOT, FakeClock, Harness, navigate

from warotrans_fleet.manual_rescue import (
    MAX_SECONDS,
    MIN_SECONDS,
    ManualRescue,
    ManualRescueCommandHandler,
)
from warotrans_fleet.navigator import STATUS_CANCELED

CMD = "11111111-1111-1111-1111-111111111111"
LOG = logging.getLogger("t")


def _rescue(command_id: str, active: bool, **payload):
    body = {"active": active, "reason": "deadlock RBT-002", "maxSeconds": 600}
    body.update(payload)
    return {
        "schemaVersion": 1,
        "messageId": "m-" + command_id,
        "commandId": command_id,
        "robotCode": ROBOT,
        "type": "MANUAL_RESCUE",
        "issuedAt": "2026-12-14T08:00:00.000Z",
        "payload": body,
    }


def _harness():
    clock = FakeClock()
    rescue = ManualRescue(clock=clock)
    h = Harness(manual_rescue_active=lambda: rescue.active)
    changes: list[bool] = []
    h.stack.router.register(ManualRescueCommandHandler(rescue, h.move.halt, changes.append, LOG))
    return h, rescue, clock, changes


def test_clamps_and_expires():
    clock = FakeClock()
    r = ManualRescue(clock=clock)
    assert not r.active and not r.expired
    r.start(1, "x")
    assert r.active
    clock.advance(MIN_SECONDS - 0.1)
    assert r.active
    clock.advance(0.2)
    assert not r.active and r.expired
    assert r.stop() is True and not r.expired
    r.start(10_000, None)
    clock.advance(MAX_SECONDS + 1)
    assert r.expired


def test_on_cancels_the_move_and_refuses_navigate_until_off():
    h, rescue, _, changes = _harness()
    h.send(navigate(CMD))
    h.nav.accept()
    assert h.move.active_command_id == CMD

    h.send(_rescue("33333333-3333-3333-3333-333333333333", True))
    ack = [a for a in h.recorder.acks if a["commandId"].startswith("3333")][0]
    assert ack["accepted"] is True
    assert rescue.active and changes == [True]
    # The goal was asked to stop.
    assert h.nav.cancel_requests
    h.nav.answer_cancel(True)
    h.nav.finish(STATUS_CANCELED)

    h.send(navigate("44444444-4444-4444-4444-444444444444"))
    refused = [a for a in h.recorder.acks if a["commandId"].startswith("4444")][0]
    assert refused["accepted"] is False and refused["reasonCode"] == "MANUAL_RESCUE_ACTIVE"

    h.send(_rescue("55555555-5555-5555-5555-555555555555", False))
    assert not rescue.active and changes == [True, False]
    h.tick(5.0)
    h.send(navigate("66666666-6666-6666-6666-666666666666"))
    ok = [a for a in h.recorder.acks if a["commandId"].startswith("6666")][0]
    assert ok["accepted"] is True


def test_on_while_idle_and_bad_max_seconds_uses_default():
    h, rescue, clock, _ = _harness()
    h.send(_rescue("77777777-7777-7777-7777-777777777777", True, maxSeconds="abc"))
    assert rescue.active
    clock.advance(899)
    assert rescue.active
    clock.advance(2)
    assert rescue.expired
    results = [r for r in h.recorder.results if r["commandId"].startswith("7777")]
    assert results and results[0]["outcome"] == "SUCCEEDED"
