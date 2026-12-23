"""A judge cuts the network while a robot carries cargo, then it comes back (demo question 2026-12-04).

The robot keeps running on its own (ROS on the Pi); only its MQTT link drops, as with Wi-Fi off. Same mechanism as the
Fault Injection Lab IOT-01 (ReconnectingMqttPublisher.cut_until): the robot reconnects by itself when the cut ends.

L1  30 s cut while driving with cargo  -> it stops (gate LINK_DOWN), the Host marks it offline, the Job pauses; back
                                          online the trip goes on by itself and the request completes. No recovery case.
L2  150 s cut (> Recovery:OfflineGraceSeconds 120) -> what the system does is recorded (recovery case or not), and the
                                          cargo is never lost; the request still ends.

    WARO_E2E_FLOWS=v027 WARO_E2E_MAP=map_one_v032 WARO_E2E_MODEL=Zones WARO_E2E_HOST_DLL=<Host build> \
        python -m pytest tools/traffic_e2e/test_link_loss.py -s
"""

from __future__ import annotations

import json
import time

import pytest

import harness
from test_payload_recovery_v024 import (  # noqa: F401 - fixtures and helpers of the payload recovery cases
    EP, JOBS, TR, _moving, _onboard, _recovery, _sim, _wait, _back_in_service, api, base, flows, host, pair,
)


def _robot(api, robot_id: str) -> dict:
    return api.call("GET", f"/api/fleet/robots/{robot_id}")


def _carry_and_cut(api, pair, name: str, cut_s: float, lab: bool = False):
    """lab: through the Fault Injection Lab as a person does (cut for 900 s, Repair after cut_s)."""
    flows._free_both_or_explain(api, pair[1], pair[2], name)
    tr, jobs = base.request(api, pair[0], [(EP("EP-INBOUND"), EP("EP-SHELF-B"))])
    job_id = jobs[0]
    w = base.Watch(api, [pair[1], pair[2]], name).start()
    cut: dict[str, object] = {}

    def cut_when_carrying(states):
        job = states[job_id]
        if not cut and job["status"] == "RUNNING" and _onboard(job) and _moving(job):
            robot = _sim(pair, base.assignments(job_id)[-1][0])
            if lab:
                cut["injection"] = api.call("POST", "/api/lab/injections", {
                    "scenarioId": "IOT-01", "robotCode": robot.code, "ttlSeconds": 900}, ok=(200, 201))["id"]
            else:
                robot.mqtt.cut_until(time.monotonic() + cut_s)  # Wi-Fi off: the robot keeps running, its link is gone
            cut.update(robot=robot, at=time.time(), pose=(round(robot.x, 2), round(robot.y, 2)))

    w.run_until(lambda s: bool(cut), 400, jobs, on_tick=cut_when_carrying)
    robot = cut["robot"]
    seen: dict[str, object] = {}
    # While cut: it must stand still (the gate closes on LINK_DOWN), the Host must see it offline.
    _wait(lambda: not _robot(api, robot.robot_id)["isOnline"], 30, "the Host to see the robot offline")
    seen["offlineAfterS"] = round(time.time() - cut["at"], 1)
    x0, y0 = robot.x, robot.y
    time.sleep(min(10.0, cut_s / 3))
    seen["movedWhileCutM"] = round(((robot.x - x0) ** 2 + (robot.y - y0) ** 2) ** 0.5, 3)
    seen["jobWhileCut"] = api.call("GET", f"{JOBS}/{job_id}")["status"]
    if lab:
        time.sleep(max(0.0, cut["at"] + cut_s - time.time()))
        assert not _robot(api, robot.robot_id)["isOnline"], "it must stay offline until Repair"
        api.call("POST", f"/api/lab/injections/{cut['injection']}/stop", {})
    _wait(lambda: _robot(api, robot.robot_id)["isOnline"], cut_s + 60, "the robot back online")
    seen["onlineAgainAfterS"] = round(time.time() - cut["at"], 1)
    return tr, job_id, jobs, w, robot, seen


def test_L1_a_30_s_network_cut_while_carrying_resumes_by_itself(api, pair):
    tr, job_id, jobs, w, robot, seen = _carry_and_cut(api, pair, "L1", 30)
    states = w.run_until(base.terminal, 500, jobs)
    w.stop()
    w.assert_safe()
    request = api.call("GET", f"{TR}/{tr}")
    seen.update(job=states[job_id]["status"], request=request["status"], recoveryCase=_recovery(api, job_id) is not None)
    print("[L1] " + json.dumps(seen))
    assert seen["movedWhileCutM"] < 0.05, "the robot must stand still while its link is down"
    assert states[job_id]["status"] == "COMPLETED", states[job_id]["status"]
    assert request["status"] == "COMPLETED", request["status"]
    assert not seen["recoveryCase"], "a short cut must not open a payload recovery"


def test_L5_the_lab_cuts_the_network_and_repair_gives_it_back(api, pair):
    """IOT-01 from the Lab page while carrying; Repair reaches the robot although it is offline, and the trip goes on."""
    tr, job_id, jobs, w, robot, seen = _carry_and_cut(api, pair, "L5", 40, lab=True)
    states = w.run_until(base.terminal, 500, jobs)
    w.stop()
    w.assert_safe()
    request = api.call("GET", f"{TR}/{tr}")
    seen.update(job=states[job_id]["status"], request=request["status"], recoveryCase=_recovery(api, job_id) is not None)
    print("[L5] " + json.dumps(seen))
    assert seen["onlineAgainAfterS"] < 60, "Repair must reconnect it, not the 900 s limit"
    assert seen["movedWhileCutM"] < 0.05, "the robot must stand still while its link is down"
    assert states[job_id]["status"] == "COMPLETED" and request["status"] == "COMPLETED", seen
    assert not seen["recoveryCase"], "a short cut must not open a payload recovery"


def test_L2_a_150_s_network_cut_while_carrying_never_loses_the_cargo(api, pair):
    tr, job_id, jobs, w, robot, seen = _carry_and_cut(api, pair, "L2", 150)
    time.sleep(20)
    rec = _recovery(api, job_id)
    job = api.call("GET", f"{JOBS}/{job_id}")
    seen.update(jobAfterReconnect=job["status"], failureCode=job.get("failureCode"),
                recoveryCase=rec and {"status": rec["status"], "phase": rec["phase"]})
    if rec is None:
        states = w.run_until(base.terminal, 500, jobs)
        seen["job"] = states[job_id]["status"]
    w.stop()
    w.assert_safe()
    seen["request"] = api.call("GET", f"{TR}/{tr}")["status"]
    print("[L2] " + json.dumps(seen))
    assert seen["movedWhileCutM"] < 0.05, "the robot must stand still while its link is down"
    assert _onboard(job) or seen.get("job") == "COMPLETED", "the cargo is either still on the robot or delivered"


# ------------------------------------------------------------------ the Host's own link (2026-12-05)
# The Host loses the broker (its network, AWS IoT Core) while the robots keep theirs. Before the fix every robot was marked
# OFFLINE 5 s later, Jobs paused, and after 120 s each robot with cargo got a payload recovery and went to maintenance.
# Run with WARO_E2E_HOST_MQTT_PROXY=18830 (the Host goes through harness.MqttProxy, with a kept session as on IoT Core).

def _carry_and_cut_host(api, pair, host, name: str, cut_s: float, mode: str):
    proxy = getattr(host, "mqtt_proxy", None)
    if proxy is None:
        pytest.skip("needs WARO_E2E_HOST_MQTT_PROXY=<port>")
    flows._free_both_or_explain(api, pair[1], pair[2], name)
    log_before = len(host.log_text())
    tr, jobs = base.request(api, pair[0], [(EP("EP-INBOUND"), EP("EP-SHELF-B"))])
    job_id = jobs[0]
    w = base.Watch(api, [pair[1], pair[2]], name).start()
    cut: dict[str, object] = {}

    def cut_when_carrying(states):
        job = states[job_id]
        if not cut and job["status"] == "RUNNING" and _onboard(job) and _moving(job):
            proxy.cut(mode)
            cut.update(robot=_sim(pair, base.assignments(job_id)[-1][0]), at=time.time())

    w.run_until(lambda s: bool(cut), 400, jobs, on_tick=cut_when_carrying)
    robot = cut["robot"]
    seen: dict[str, object] = {"mode": mode, "cutS": cut_s, "offlineSeen": False, "jobStatuses": []}
    while time.time() - cut["at"] < cut_s:
        r = _robot(api, robot.robot_id)
        if not r["isOnline"]:
            seen["offlineSeen"] = True
        status = api.call("GET", f"{JOBS}/{job_id}")["status"]
        if status not in seen["jobStatuses"]:
            seen["jobStatuses"].append(status)
        time.sleep(1)
    proxy.restore()
    seen["restoredAt"] = round(time.time() - cut["at"], 1)
    states = w.run_until(base.terminal, 600, jobs)
    w.stop()
    w.assert_safe()
    log = host.log_text()[log_before:]
    seen.update(job=states[job_id]["status"], request=api.call("GET", f"{TR}/{tr}")["status"],
                recoveryCase=_recovery(api, job_id) is not None,
                linkLostLogged="Host MQTT link lost" in log,
                markedOffline=f"{robot.code} connectivity OFFLINE" in log,
                resultTimeout="RESULT timeout" in log, ackTimeout="ACK timeout" in log)
    print(f"[{name}] " + json.dumps(seen))
    return seen


def _assert_host_cut_harmless(seen: dict) -> None:
    assert seen["linkLostLogged"], "the Host must notice it lost the broker"
    assert not seen["offlineSeen"] and not seen["markedOffline"], "no robot may be marked offline for the Host's own outage"
    assert not seen["resultTimeout"] and not seen["ackTimeout"], "no command may time out for the Host's own outage"
    assert not seen["recoveryCase"], "the Host's own outage must not open a payload recovery"
    assert seen["job"] == "COMPLETED", seen["job"]
    assert seen["request"] == "COMPLETED", seen["request"]


def test_L3_the_host_loses_the_broker_silently_for_40_s_while_a_robot_carries(api, pair, host):
    _assert_host_cut_harmless(_carry_and_cut_host(api, pair, host, "L3", 40, "blackhole"))


def test_L4_the_broker_drops_the_host_for_150_s_while_a_robot_carries(api, pair, host):
    # Longer than Recovery:OfflineGraceSeconds (120): before the fix this opened a payload recovery for a healthy robot.
    _assert_host_cut_harmless(_carry_and_cut_host(api, pair, host, "L4", 150, "close"))
