"""PROD cloud behaviour of the agent: orphan quarantine, spool identity, live camera relay (no ROS, no network)."""

from __future__ import annotations

import pytest

from warotrans_evidence_agent.live_relay import LiveRelay
from warotrans_evidence_agent.recorder_api import ApiError
from warotrans_evidence_agent.spool import Spool
from warotrans_evidence_agent.uploader import ORPHAN_AFTER_S, Uploader

NS = 1_000_000_000
START_NS = 1_763_348_400 * NS
PROFILE = {"cameraId": "front", "width": 640, "height": 480, "fps": 8}


class BindApi:
    def __init__(self, error: ApiError) -> None:
        self.error, self.starts = error, 0

    def start_recording(self, body):
        self.starts += 1
        raise self.error


@pytest.fixture
def spool(tmp_path):
    s = Spool(str(tmp_path / "spool" / "evidence.db"))
    yield s
    s.close()


def uploader(spool, api, now_ns):
    return Uploader(spool, api, put=lambda *a: 200, delete_uploaded=False, settle_s=0, wall_ns=lambda: now_ns)


def test_a_recording_never_bound_for_24_h_is_quarantined_kept_and_never_retried(tmp_path, spool):
    spool.add_recording("old", START_NS, "boot", None, str(tmp_path), PROFILE)
    spool.add_segment({"segment_id": "s1", "recording_key": "old", "sequence_number": 0})
    api = BindApi(ApiError(409, {"code": "no_run_yet"}, "start"))

    uploader(spool, api, START_NS + int(ORPHAN_AFTER_S * NS) - NS).pump()
    assert spool.quarantined() == []  # just under 24 h: still waiting for its run

    spool._q("UPDATE recordings SET next_attempt_at = 0")
    uploader(spool, api, START_NS + int(ORPHAN_AFTER_S * NS) + NS).pump()
    [(key, _, reason)] = spool.quarantined()
    assert key == "old" and reason.startswith("orphan: no_run_yet")
    assert spool.pending_upload_count() == 0  # owes nothing any more; the row and its files stay

    starts = api.starts
    spool._q("UPDATE recordings SET next_attempt_at = 0")
    uploader(spool, api, START_NS + int(ORPHAN_AFTER_S * NS) * 2).pump()
    assert api.starts == starts  # never asked again


def test_a_refused_credential_is_not_quarantined(tmp_path, spool):
    spool.add_recording("k", START_NS, "boot", None, str(tmp_path), PROFILE)
    api = BindApi(ApiError(401, {"code": "unauthorized"}, "start"))
    uploader(spool, api, START_NS + int(ORPHAN_AFTER_S * NS) * 3).pump()
    assert spool.quarantined() == []  # an operator must fix the credential; the footage is not given up


def test_a_spool_of_another_deployment_is_refused(tmp_path):
    s = Spool(str(tmp_path / "evidence.db"))
    s.ensure_identity("prod", "g1", "RBT-001")
    s.ensure_identity("prod", "g1", "RBT-001")  # same identity: fine on every start
    with pytest.raises(ValueError):
        s.ensure_identity("prod", "g2", "RBT-001")
    with pytest.raises(ValueError):
        s.ensure_identity("dev", "g1", "RBT-001")
    s.close()


class LiveApi:
    def __init__(self, wanted=True, viewer_frames=3) -> None:
        self.wanted, self.viewer_frames, self.sent = wanted, viewer_frames, []

    def live_demand(self):
        return {"wanted": self.wanted, "maxFps": 30, "maxFrameBytes": 100, "pollSeconds": 2}

    def live_frame(self, jpeg, captured):
        if len(self.sent) >= self.viewer_frames:
            raise ApiError(409, {"code": "no_viewer"}, "frame")
        self.sent.append(jpeg)


class FakeTime:
    def __init__(self) -> None:
        self.t = 0.0

    def mono(self):
        return self.t

    def sleep(self, s):
        self.t += max(s, 0.001)


def test_nothing_is_sent_while_nobody_watches():
    api, clock = LiveApi(wanted=False), FakeTime()
    relay = LiveRelay(api, lambda: b"\xff\xd8frame", sleep=clock.sleep, monotonic=clock.mono)
    assert relay.step() == 2.0
    assert api.sent == []


def test_frames_flow_while_watched_and_stop_when_the_viewer_leaves():
    api, clock = LiveApi(viewer_frames=3), FakeTime()
    frames = iter([b"\xff\xd8a", b"\xff\xd8a", b"\xff\xd8b", b"\xff\xd8" + b"x" * 200, b"\xff\xd8c", b"\xff\xd8d", b"\xff\xd8e"] * 10)
    relay = LiveRelay(api, lambda: next(frames), sleep=clock.sleep, monotonic=clock.mono)
    assert relay.step() == 0.0
    assert api.sent == [b"\xff\xd8a", b"\xff\xd8b", b"\xff\xd8c"]  # a repeated frame is not re-sent
    assert relay.frames_dropped == 1  # over maxFrameBytes: dropped, never sent


def test_the_robot_caps_the_rate_whatever_the_recorder_asks():
    api, clock = LiveApi(viewer_frames=1000), FakeTime()  # the Recorder asks for 30 fps
    n = iter(range(10_000))
    relay = LiveRelay(api, lambda: bytes([0xFF, 0xD8]) + str(next(n)).encode(), sleep=clock.sleep, monotonic=clock.mono)
    started = clock.t
    relay.step()
    elapsed = clock.t - started
    assert api.sent and len(api.sent) <= elapsed * 3 + 1  # MAX_FPS_CEILING (3 fps), not 30
