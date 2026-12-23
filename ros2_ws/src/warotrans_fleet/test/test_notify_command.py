"""NOTIFY: catalog purposes only, never while driving, one clip at a time, never replayed, always answered."""

import logging
import os
import threading

import pytest
from fleet_fakes import ROBOT, Recorder

from warotrans_fleet.command_router import CommandRouter
from warotrans_fleet.notify_command_handler import NotifyCommandHandler
from warotrans_fleet.voice_announcement import (
    CATALOG,
    ReceiptStore,
    VoicePlayer,
    load_manifest,
    parse_manifest,
)
from warotrans_fleet.voice_drivers import MockVoiceDriver, SerialVoiceDriver, WonderEchoI2cDriver

LOG = logging.getLogger("t")

# Test frames: NOT real module ids (those come from provisioning and are measured on the robot).
TEST_MANIFEST = {
    "catalogVersion": "1",
    "provider": "MOCK",
    "phrases": {
        "PICKUP": {"frame": [0xF0, 0x01], "durationMs": 3000},
        "DROPOFF": {"frame": [0xF0, 0x02], "durationMs": 3000},
        "QUALITY_INSPECTION": {"frame": None, "durationMs": None},
    },
}


def _body(command_id, purpose="PICKUP", *, version="1", timeout_ms=15000):
    return {
        "schemaVersion": 1,
        "messageId": "m-" + command_id,
        "commandId": command_id,
        "robotCode": ROBOT,
        "type": "NOTIFY",
        "jobStepId": "step-1",
        "payload": {"purpose": purpose, "catalogVersion": version, "timeoutMs": timeout_ms, "locale": "en-US",
                    "text": CATALOG.get(purpose, "")},
    }


class Sleeps:
    def __init__(self):
        self.calls = []
        self.now = 0.0

    def sleep(self, seconds):
        self.calls.append(seconds)
        self.now += seconds

    def monotonic(self):
        return self.now


def _setup(tmp_path, *, driver=None, manifest=TEST_MANIFEST, busy=False, threaded=False, receipts=None):
    rec = Recorder()
    router = CommandRouter(robot_code=ROBOT, publisher=rec, log=LOG)
    clock = Sleeps()
    driver = driver if driver is not None else MockVoiceDriver()
    store = receipts or ReceiptStore(str(tmp_path / "receipts.json"))
    player = VoicePlayer(
        driver,
        parse_manifest(manifest) if manifest is not None else None,
        store,
        io_timeout_sec=0.2,
        sleep=clock.sleep,
        monotonic=clock.monotonic,
        start_thread=None if threaded else (lambda fn: fn()),
    )
    state = {"busy": busy}
    router.register(NotifyCommandHandler(player, busy=lambda: state["busy"], log=LOG))
    return rec, router, driver, clock, state, store


def test_a_provisioned_purpose_is_played_once_and_reported_estimated(tmp_path):
    rec, router, driver, clock, _, _ = _setup(tmp_path)

    router.handle_message(_body("c1", "PICKUP"))

    assert rec.kinds() == ["ack", "result"]  # ACK always first
    assert rec.acks[0]["accepted"] is True
    assert driver.played == [(0xF0, 0x01)]
    assert clock.calls == [3.0]  # waited the measured clip length
    result = rec.results[0]
    assert result["outcome"] == "SUCCEEDED"
    assert result["jobStepId"] == "step-1"
    assert result["result"]["completionEvidence"] == "ESTIMATED_COMPLETED"
    assert result["result"]["provider"] == "MOCK"
    assert result["result"]["purpose"] == "PICKUP"


def test_a_purpose_left_null_in_the_manifest_is_unavailable_and_nothing_plays(tmp_path):
    rec, router, driver, _, _, _ = _setup(tmp_path)

    router.handle_message(_body("c1", "QUALITY_INSPECTION"))

    assert rec.acks[0]["accepted"] is True
    assert driver.played == []
    assert rec.results[0]["outcome"] == "FAILED"
    assert rec.results[0]["errorCode"] == "VOICE_UNAVAILABLE"
    assert rec.results[0]["result"]["completionEvidence"] == "NOT_TRIGGERED"


def test_no_voice_module_answers_unavailable_instead_of_unsupported(tmp_path):
    rec = Recorder()
    router = CommandRouter(robot_code=ROBOT, publisher=rec, log=LOG)
    player = VoicePlayer(None, None, ReceiptStore(None))
    router.register(NotifyCommandHandler(player, busy=lambda: False, log=LOG))

    router.handle_message(_body("c1", "JOB_COMPLETED"))

    assert rec.results[0]["errorCode"] == "VOICE_UNAVAILABLE"
    assert rec.results[0]["result"]["provider"] == "NONE"


def test_a_different_catalog_version_is_not_played(tmp_path):
    rec, router, driver, _, _, _ = _setup(tmp_path)

    router.handle_message(_body("c1", "PICKUP", version="2"))

    assert driver.played == []
    assert rec.results[0]["errorCode"] == "VOICE_CATALOG_MISMATCH"


@pytest.mark.parametrize("purpose", ["HELLO", "", None])
def test_an_unknown_purpose_is_rejected(tmp_path, purpose):
    rec, router, driver, _, _, _ = _setup(tmp_path)

    router.handle_message(_body("c1", purpose))

    assert rec.acks[0]["accepted"] is False
    assert rec.acks[0]["reasonCode"] == "INVALID_PAYLOAD"
    assert driver.played == []


def test_never_while_the_robot_is_driving(tmp_path):
    rec, router, driver, _, _, _ = _setup(tmp_path, busy=True)

    router.handle_message(_body("c1", "PICKUP"))

    assert rec.acks[0]["accepted"] is False
    assert rec.acks[0]["reasonCode"] == "BUSY"
    assert driver.played == []


def test_a_refused_write_reports_not_triggered(tmp_path):
    driver = MockVoiceDriver(fail_with=OSError(121, "Remote I/O error"))
    rec, router, _, _, _, store = _setup(tmp_path, driver=driver)

    router.handle_message(_body("c1", "PICKUP"))

    assert rec.results[0]["outcome"] == "FAILED"
    assert rec.results[0]["errorCode"] == "VOICE_WRITE_FAILED"
    assert rec.results[0]["result"]["completionEvidence"] == "NOT_TRIGGERED"
    assert store.get("c1")["state"] == "FAILED"


def test_a_write_that_never_returns_is_unknown_and_the_module_is_not_used_again(tmp_path):
    block = threading.Event()
    driver = MockVoiceDriver(block=block)
    rec, router, _, _, _, _ = _setup(tmp_path, driver=driver)
    try:
        router.handle_message(_body("c1", "PICKUP"))
        assert rec.results[0]["errorCode"] == "VOICE_IO_TIMEOUT"
        assert rec.results[0]["result"]["completionEvidence"] == "UNKNOWN"

        router.handle_message(_body("c2", "DROPOFF"))
        assert rec.results[1]["errorCode"] == "VOICE_UNAVAILABLE"
    finally:
        block.set()


def test_the_same_command_redelivered_after_a_restart_is_never_played_again(tmp_path):
    rec, router, driver, _, _, _ = _setup(tmp_path)
    router.handle_message(_body("c1", "PICKUP"))
    assert driver.played == [(0xF0, 0x01)]

    # New process: empty router ledger, receipts read back from disk.
    rec2, router2, driver2, _, _, _ = _setup(tmp_path, receipts=ReceiptStore(str(tmp_path / "receipts.json")))
    router2.handle_message(_body("c1", "PICKUP"))

    assert driver2.played == []
    assert rec2.results[0]["errorCode"] == "VOICE_ALREADY_TRIGGERED"
    assert rec2.results[0]["result"]["completionEvidence"] == "UNKNOWN"


def test_a_duplicate_in_the_same_process_replays_the_answer_not_the_clip(tmp_path):
    rec, router, driver, _, _, _ = _setup(tmp_path)
    router.handle_message(_body("c1", "PICKUP"))
    router.handle_message(_body("c1", "PICKUP"))

    assert driver.played == [(0xF0, 0x01)]


def test_a_second_announcement_while_one_plays_is_refused_busy(tmp_path):
    block = threading.Event()
    driver = MockVoiceDriver(block=block)
    rec, router, _, _, _, _ = _setup(tmp_path, driver=driver, threaded=True)
    try:
        router.handle_message(_body("c1", "PICKUP"))
        router.handle_message(_body("c2", "DROPOFF"))
        assert rec.acks[1]["accepted"] is False
        assert rec.acks[1]["reasonCode"] == "BUSY"
    finally:
        block.set()


def test_a_clip_longer_than_the_command_allows_is_reported_unknown(tmp_path):
    rec, router, _, clock, _, _ = _setup(tmp_path)

    router.handle_message(_body("c1", "PICKUP", timeout_ms=2000))

    assert clock.calls == [2.0]
    assert rec.results[0]["errorCode"] == "VOICE_PLAYBACK_TIMEOUT"
    assert rec.results[0]["result"]["completionEvidence"] == "UNKNOWN"


def test_manifest_refuses_invented_purposes_shared_frames_and_bad_lengths():
    with pytest.raises(ValueError):
        parse_manifest({"catalogVersion": "1", "phrases": {"HELLO": {"frame": [1], "durationMs": 1000}}})
    with pytest.raises(ValueError):
        parse_manifest({"catalogVersion": "1", "phrases": {
            "PICKUP": {"frame": [1, 2], "durationMs": 1000}, "DROPOFF": {"frame": [1, 2], "durationMs": 1000}}})
    with pytest.raises(ValueError):
        parse_manifest({"catalogVersion": "1", "phrases": {"PICKUP": {"frame": [1, 2], "durationMs": 5}}})


def test_the_shipped_rbt001_manifest_plays_the_four_flashed_clips():
    here = os.path.dirname(__file__)
    manifest = load_manifest(os.path.join(here, "..", "config", "voice_manifest_rbt001.yaml"))
    assert manifest.catalog_version == "1"
    assert manifest.provider == "VC02"
    assert manifest.serial_port == "/dev/ttyAMA0"  # UART1 of the module on Pi GPIO14/15 (was the kit's USB)
    assert manifest.serial_baud == 115200  # USER_UART_BAUD_RATE of the flashed VC-02 firmware
    assert manifest.provisioned == ["PICKUP", "DROPOFF", "QUALITY_INSPECTION", "JOB_COMPLETED"]
    # Same frames as the WonderEcho on RBT-002: A5 FA 00 82 <clip id> 00 <low byte of the sum> FB
    for purpose, clip in (("PICKUP", 2), ("DROPOFF", 3), ("QUALITY_INSPECTION", 4), ("JOB_COMPLETED", 5)):
        frame = manifest.phrase(purpose).frame
        assert frame[:5] == (0xA5, 0xFA, 0x00, 0x82, clip) and frame[5] == 0x00 and frame[7] == 0xFB
        assert frame[6] == sum(frame[:6]) & 0xFF


def test_the_catalog_matches_the_host_sentences_word_for_word():
    assert dict(CATALOG) == {
        "PICKUP": "I have arrived at the pickup point. Please load the containers onto the robot.",
        "DROPOFF": "I have arrived at the delivery point. Please unload the containers from the robot.",
        "QUALITY_INSPECTION": "I have arrived at the quality inspection point.",
        "JOB_COMPLETED": "I have completed the job.",
    }


def test_wonder_echo_writes_register_then_frame_to_its_address(monkeypatch):
    calls = []

    class FakeFcntl:
        @staticmethod
        def ioctl(fd, request, arg):
            calls.append(("ioctl", fd, request, arg))

    import sys

    monkeypatch.setitem(sys.modules, "fcntl", FakeFcntl)
    monkeypatch.setattr(os, "write", lambda fd, data: calls.append(("write", fd, bytes(data))) or len(data))
    monkeypatch.setattr(os, "close", lambda fd: calls.append(("close", fd)))
    driver = WonderEchoI2cDriver(bus=1, address=0x34, register=0x6E, opener=lambda path, flags: 7)

    driver.trigger([0xFF, 0x02])

    assert calls == [("ioctl", 7, 0x0703, 0x34), ("write", 7, bytes([0x6E, 0xFF, 0x02])), ("close", 7)]


class FakeSerial:
    instances = []

    def __init__(self, port=None, baudrate=0, timeout=None, write_timeout=None):
        self.port, self.baudrate, self.events = port, baudrate, []
        self.dtr = self.rts = True
        FakeSerial.instances.append(self)

    def open(self):
        self.events.append(("open", self.port, self.dtr, self.rts))

    def write(self, data):
        self.events.append(("write", bytes(data)))
        return len(data)

    def flush(self):
        self.events.append(("flush",))

    def close(self):
        self.events.append(("close",))


def test_serial_driver_writes_the_frame_without_toggling_reset_lines():
    FakeSerial.instances.clear()
    driver = SerialVoiceDriver(port="/dev/ttyUSB0", baud=115200, opener=FakeSerial)

    driver.trigger([0xAA, 0x55, 0x01, 0xFB])

    s = FakeSerial.instances[0]
    assert s.baudrate == 115200
    assert s.events == [("open", "/dev/ttyUSB0", False, False), ("write", bytes([0xAA, 0x55, 0x01, 0xFB])),
                        ("flush",), ("close",)]
    assert driver.provider == "WONDER_ECHO_SERIAL"


def test_serial_driver_through_the_player_reports_a_missing_port_as_not_triggered(tmp_path):
    def missing(**_kw):
        raise OSError(2, "No such file or directory: /dev/ttyUSB9")

    rec, router, _, _, _, _ = _setup(tmp_path, driver=SerialVoiceDriver(port="/dev/ttyUSB9", baud=115200, opener=missing))

    router.handle_message(_body("c1", "PICKUP"))

    assert rec.results[0]["errorCode"] == "VOICE_WRITE_FAILED"
    assert rec.results[0]["result"]["completionEvidence"] == "NOT_TRIGGERED"


def test_the_serial_driver_can_carry_the_vc02_provider_name():
    driver = SerialVoiceDriver(port="/dev/ttyUSB0", baud=115200, opener=FakeSerial, provider="VC02")
    assert driver.provider == "VC02"
