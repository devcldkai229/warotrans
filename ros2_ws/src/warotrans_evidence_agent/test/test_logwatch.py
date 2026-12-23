import json
import os
import time

from warotrans_evidence_agent.logwatch import (
    BLACKBOX_COOLDOWN_S,
    ERROR,
    INFO,
    MAX_EVENTS_PER_MIN,
    WARN,
    DailyLog,
    LogLine,
    LogWatch,
)


def test_warnings_stream_and_repeats_fold_numbers_ignored():
    w = LogWatch()
    assert w.offer(LogLine(100.0, INFO, "controller_server", "Passing new path")) == []
    first = w.offer(LogLine(101.0, WARN, "controller_server", "Failed to make progress in 10.0 s"))
    assert [e["eventType"] for e in first] == ["robot.log"]
    assert first[0]["payload"]["logger"] == "controller_server"
    # The same line with other numbers within 30 s is one event.
    for k in range(5):
        assert w.offer(LogLine(102.0 + k, WARN, "controller_server", f"Failed to make progress in {k}.5 s")) == []
    later = w.offer(LogLine(140.0, WARN, "controller_server", "Failed to make progress in 1.0 s"))
    assert later[0]["payload"]["previousRepeats"] == 6


def test_stream_is_rate_limited_and_reports_what_it_dropped():
    w = LogWatch()
    sent = sum(len(w.offer(LogLine(100.0 + i * 0.1, WARN, f"node{i}", "distinct warning"))) for i in range(50))
    assert sent == MAX_EVENTS_PER_MIN
    nxt = w.offer(LogLine(170.0, WARN, "other", "after a minute"))
    assert nxt[0]["payload"]["suppressedBefore"] == 50 - MAX_EVENTS_PER_MIN


def test_an_error_snapshots_the_black_box_once_per_cooldown():
    w = LogWatch()
    for i in range(10):
        w.offer(LogLine(100.0 + i, INFO, "bt_navigator", f"step {i}"))
    out = w.offer(LogLine(111.0, ERROR, "planner_server", "No valid path"))
    kinds = [e["eventType"] for e in out]
    assert kinds == ["robot.log", "robot.blackbox"]
    box = out[1]
    assert len(box["payload"]["lines"]) == 11 and "No valid path" in box["payload"]["lines"][-1]
    assert "bt_navigator" in box["message"]
    assert w.offer(LogLine(112.0, ERROR, "planner_server", "Other error"))[-1]["eventType"] == "robot.log"
    assert w.blackbox("Nav2 goal ABORTED", 111.0 + BLACKBOX_COOLDOWN_S + 1) is not None


def test_own_warnings_never_loop_back():
    w = LogWatch()
    assert w.offer(LogLine(1.0, ERROR, "evidence_agent", "upload failed")) == []


def test_daily_files_are_kept_seven_days(tmp_path):
    log = DailyLog(str(tmp_path))
    log.write({"at": time.time(), "eventType": "robot.log"})
    old = tmp_path / "2026-01-01.jsonl"
    old.write_text(json.dumps({"x": 1}) + "\n", encoding="utf-8")
    eight_days = time.time() - 8 * 86400
    os.utime(old, (eight_days, eight_days))
    assert log.prune() == 1
    assert not old.exists() and len(list(tmp_path.iterdir())) == 1


def test_black_box_fits_the_recorder_payload_limit():
    w = LogWatch()
    for i in range(300):
        w.offer(LogLine(100.0 + i * 0.3, INFO, "controller_server", "x" * 400))
    box = w.blackbox("test", 190.0)
    assert len(json.dumps(box["payload"])) < 16_384
    assert box["payload"]["lines"][-1].endswith("x" * 10)


def test_the_reason_of_a_cancelled_goal_is_an_event_of_its_own():
    w = LogWatch()
    assert w.offer(LogLine(50.3, INFO, "robot_gateway",
                           "[HoldReplan] commandId=c1 held 6s; asking Nav2 for a new path (1/20)")) == []
    ev = w.offer(LogLine(50.301, INFO, "robot_gateway", "[Nav2CancelRequested] commandId=c1 reason=REPLAN"))
    assert [e["eventType"] for e in ev] == ["nav2.cancel.requested"] and ev[0]["at"] == 50.301
    assert ev[0]["payload"] == {"commandId": "c1", "reason": "REPLAN", "requestedBy": "robot_gateway",
                                "detail": "held 6s; asking Nav2 for a new path (1/20)"}
    # Another cancel does not borrow the old explanation.
    ev = w.offer(LogLine(60.0, INFO, "robot_gateway", "[Nav2CancelRequested] commandId=c1 reason=GRANT_LOSS"))
    assert "detail" not in ev[0]["payload"]
    assert w.offer(LogLine(61.0, INFO, "robot_gateway",
                           "[Nav2CancelRequested] commandId=c1 already canceling (reason=REPLAN)")) == []
