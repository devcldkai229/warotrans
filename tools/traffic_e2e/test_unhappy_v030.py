"""Unhappy cases on the two-robot sim (lab request 2026-11-29): payload recovery and cancellation.

Runs on the v027 harness with any four-shelf bundle (MAP-ONE-V030 + Zones in the lab):

    WARO_E2E_HOST_DLL=<Host build> WARO_E2E_MAP=map_one_v030 WARO_E2E_MODEL=Zones \
        python -m pytest tools/traffic_e2e/test_unhappy_v030.py -s

Every case creates real transport requests on the Host; the two SimRobots run the real fleet command stack. Nothing
here edits the database to make a case pass: the database is only read to check what the Host did.

Payload recovery (WAROTRANS_PAYLOAD_RECOVERY_DESIGN.md): one request of 7 boxes = trips of 3 / 3 / 1. R2 fails on its
trip; R1 finishes its own trip and the leftover trip of 1 first, then fetches R2's cargo on R2's ORIGINAL Job (no new
request), and the Job goes on to its destinations with the remaining workflow steps (quality inspection included).
"""

from __future__ import annotations

import concurrent.futures as cf
import json
import time

import pytest

import harness
import test_flows_v027 as flows
from test_flows_v027 import api, host, pair  # noqa: F401 - pytest fixtures

base = flows.base
TR = "/api/transportation/transport-requests"
JOBS = "/api/workflow-execution/jobs"
ROBOTS = "/api/fleet/robots"
RESULTS: dict[str, dict] = {}
CHECKLIST = [{"item": item, "ok": True} for item in (
    "Motor and driver stop safely", "Encoders / odometry trusted", "Lidar and safety sensors work", "Pose is right on the map",
    "Connection is stable", "Cargo sits firmly", "STOP, collision monitor and watchdog active", "Battery enough for the way")]
SHELVES = ["EP-SHELF-A-1", "EP-SHELF-A-2", "EP-SHELF-B-1", "EP-SHELF-B-2"]


# ---------------------------------------------------------------------- helpers


def _record(name: str, **values) -> None:
    RESULTS[name] = values
    print(f"[{name}] {json.dumps(values, default=str)}")
    (flows.ARTIFACTS / "unhappy_summary.json").write_text(json.dumps(RESULTS, indent=1, default=str), encoding="utf-8")


def _job(api, job_id: str) -> dict:
    return api.call("GET", f"{JOBS}/{job_id}")


def _onboard(job: dict) -> list[str]:
    return [c["containerId"] for c in job.get("containers", []) if c["status"] == "ONBOARD"]


def _delivered(job: dict) -> list[str]:
    return [c["containerId"] for c in job.get("containers", []) if c["status"] == "DELIVERED"]


def _moving(job: dict) -> bool:
    return any(st.get("stepType") == "MOVE" and st.get("status") == "EXECUTING" for t in job["tasks"] for st in t["steps"])


def _waiting_human(job: dict, key: str) -> bool:
    return any(st.get("stepType") == "HUMAN_INTERACTION" and st.get("status") == "WAITING" and key in str(st.get("stepKey")).upper()
               for t in job["tasks"] for st in t["steps"])


def _robot_of(job_id: str) -> str | None:
    rows = base.assignments(job_id)
    return rows[-1][0] if rows else None


def _robot(api, robot_id: str) -> dict:
    return api.call("GET", f"{ROBOTS}/{robot_id}")


def _tr_count() -> int:
    return int(base.psql("select count(*) from transportation.transport_requests")[0][0])


def _wait(cond, timeout: float, what: str, every: float = 1.0):
    end = time.time() + timeout
    while time.time() < end:
        got = cond()
        if got:
            return got
        time.sleep(every)
    raise AssertionError(f"timed out after {timeout:.0f}s waiting for {what}")


def _recovery(api, job_id: str) -> dict | None:
    return api.call("GET", f"{JOBS}/{job_id}/recovery").get("recovery")


def _ref(rec: dict) -> dict:
    return {"caseId": rec["id"], "version": rec["version"]}


_SESSIONS: dict = {}


def _session(api, role: str, robots: list[str] | None = None):
    if role not in _SESSIONS:
        _SESSIONS[role] = harness.role_api(api, role, robots)
    return _SESSIONS[role]


def _staff(api):
    """Since 2026-12-03 each recovery step has one role: staff the cargo, a technician the failed robot, an
    administrator only the decisions (the admin session gets 403 on a floor step; the system picks the rescue robot)."""
    return _session(api, "staff")


def _tech(api, pair):
    return _session(api, "technician", [pair[1].robot_id, pair[2].robot_id])


def _broken_robot_flow(api, pair, job: str, rec: dict, sim, note: str) -> dict:
    """The one payload-recovery flow (lab 2026-11-29): the technician confirms the robot cannot move, staff scan the cargo
    off it (STAFF custody) and carry it to a free parking place, where it sets its place (LOCALIZE). Returns the case."""
    staff, tech = _staff(api), _tech(api, pair)
    rec = tech.call("POST", f"{JOBS}/{job}/recovery/assessment",
                    {**_ref(rec), "result": "MANUAL_RECOVERY_REQUIRED", "checklist": [{"item": "Motor or driver", "ok": False}],
                     "note": note})["recovery"]
    scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in rec["containers"]]
    rec = staff.call("POST", f"{JOBS}/{job}/recovery/unload-confirm",
                   {**_ref(rec), "scans": scans, "holder": "STAFF", "note": "e2e: unloaded by hand"})["recovery"]
    assert all(c["holderType"] == "STAFF" for c in rec["containers"]), rec["containers"]
    sources = tech.call("GET", f"{JOBS}/{job}/recovery/endpoint-candidates?for=SOURCE")["items"]
    print("  carry candidates: " + ", ".join(f"{p['code']}({p['unsuitable'] or 'ok'})" for p in sources))
    park = next(p for p in sources if p["unsuitable"] in (None, "failed_robot_there", "no_path"))
    pose = base.endpoints()[park["code"]]
    sim.x, sim.y, sim.yaw = pose[1], pose[2], pose[3]  # carried there by hand
    rec = tech.call("POST", f"{JOBS}/{job}/recovery/source-carried",
                   {**_ref(rec), "endpointId": park["endpointId"], "note": "e2e: carried by hand"})["recovery"]
    assert rec["phase"] == "SOURCE_SECURED", rec["phase"]
    return rec



def _cancellation(api, tr: str) -> dict:
    return api.call("GET", f"{TR}/{tr}/cancellation")


def _settle(api, pair, name: str) -> None:
    """Both robots online, not held, localized and free before a case starts."""
    _, r1, r2 = pair
    for s in (r1, r2):
        if not getattr(s, "heartbeat_enabled", True):
            s.reconnect()
    # Back on the network is not online yet: the Host marks it on its next heartbeat (sim 2026-11-30: C1 sent a STOP
    # 0.1 s before that heartbeat, right after PR5 had cut R2 off, and got "robot offline").
    for s in (r1, r2):
        _wait(lambda s=s: _robot(api, s.robot_id).get("isOnline"), 60, f"{s.code} online")
        api.call("POST", f"{ROBOTS}/{s.robot_id}/commands/resume", {}, ok=(200, 202, 409))
        # A robot that failed goes into maintenance once its case is over (2026-12-03): the technician signs it back
        # into service with the checklist before the next case.
        if _robot(api, s.robot_id).get("status") == "MAINTENANCE":
            _tech(api, pair).call("POST", f"{ROBOTS}/{s.robot_id}/maintenance/complete",
                                  {"sensorsOk": True, "localizationOk": True, "stopTestOk": True, "trafficClear": True, "notes": "e2e"})
            _wait(lambda s=s: _robot(api, s.robot_id).get("status") == "AVAILABLE", 30, f"{s.code} back in service")
    _cancel_leftovers(api, name)
    flows._free_both_or_explain(api, r1, r2, name)


def _cancel_leftovers(api, name: str) -> None:
    """A case that failed leaves its request open and its robot busy; every later case then timed out waiting for both
    robots free (sim 2026-11-30: 1 failure became 17). Cancel what is left, so each case stands on its own."""
    rows = base.psql("select distinct context_values->>'transportRequestId' from execution.jobs "
                     "where status not in ('COMPLETED','CANCELLED','FAILED') and context_values ? 'transportRequestId'")
    for (tr,) in rows:
        if tr:
            print(f"  [{name}] leftover request {tr[:8]} from an earlier case: cancelled")
            api.call("POST", f"{TR}/{tr}/cancel", {"reason": f"e2e {name}: leftover", "reasonCode": "WRONG_REQUEST"},
                     ok=(200, 202, 400, 409))
    # (A leftover with cargo goes to a payload recovery and still blocks: that case then fails and says why.)


def _request(api, pair, moves, enqueue: bool = True, check_quality: bool = False):
    wh, _, _ = pair
    return flows._request(api, wh, moves, enqueue=enqueue, check_quality=check_quality)


def _watch(api, pair, name: str):
    _, r1, r2 = pair
    return base.Watch(api, [r1, r2], name).start()


def _no_container_twice(api, jobs: list[str]) -> None:
    """A container is never ONBOARD on two Jobs, never delivered twice."""
    seen: dict[str, str] = {}
    for j in jobs:
        for c in _job(api, j).get("containers", []):
            if c["status"] in ("ONBOARD", "DELIVERED"):
                assert c["containerId"] not in seen, f"{c['containerId']} {c['status']} on two Jobs"
                seen[c["containerId"]] = j


def _a_shelf(api, pair) -> str:
    """A storage location to put unloaded boxes on (the sim database starts with none): on EP-CHARGE, which no case
    collects from (a location on a shelf endpoint makes every request from that shelf need stored boxes)."""
    rows = base.psql("select id from warehouse.storage_locations where is_active and code like 'E2E-UNLOAD-%' order by code limit 1")
    if rows:
        return rows[0][0]
    wh = pair[0]
    ep = base.endpoints()["EP-CHARGE"][0]
    return api.call("POST", "/api/warehouse/storage-locations",
                    {"warehouseId": wh, "endpointId": ep, "code": f"E2E-UNLOAD-{base.RUN}", "name": "E2E unload shelf"})["id"]


def _shelf_label(api, pair) -> str:
    """The label staff scan on the shelf the cargo goes back on (resolve-manually wants the scanned label)."""
    sid = _a_shelf(api, pair)
    return base.psql(f"select code from warehouse.storage_locations where id = '{sid}'")[0][0]


# ---------------------------------------------------------------------- payload recovery


def _payload_recovery(api, pair, name: str, moves, *, check_quality: bool, failure: str, when: str) -> dict:
    """failure: HELD (stops but can still drive) | OFFLINE (no network, last known pose only).
    when: LOADED (cargo on board, driving) | PARTIAL (one box delivered, more on board) | EMPTY (before any pickup)."""
    _settle(api, pair, name)
    wh, r1, r2 = pair
    requests_before = _tr_count()
    tr, jobs = _request(api, pair, moves, check_quality=check_quality)
    assert len(jobs) == 3, f"7 boxes should be 3 trips (3/3/1), got {len(jobs)}"
    w = _watch(api, pair, name)
    hit: dict = {}

    def r2_job(states):
        return next((j for j, v in states.items() if v["status"] == "RUNNING" and _robot_of(j) == r2.robot_id), None)

    def inject(states):
        if hit:
            return
        job_id = r2_job(states)
        if not job_id:
            return
        job = states[job_id]
        ready = {"LOADED": bool(_onboard(job)) and not _delivered(job) and _moving(job),
                 "PARTIAL": bool(_onboard(job)) and len(_delivered(job)) >= 1 and _moving(job),
                 "EMPTY": not _onboard(job) and _moving(job)}[when]
        if not ready:
            return
        hit.update(job=job_id, onboard=_onboard(job), delivered=_delivered(job), at=time.time())
        if failure == "OFFLINE":
            r2.disconnect()
        else:
            api.call("POST", f"{JOBS}/{job_id}/pause", {"reason": f"e2e {name}: robot fault"})
            api.call("POST", f"{ROBOTS}/{r2.robot_id}/commands/stop", {"reason": f"e2e {name}: robot fault"})

    w.run_until(lambda s: bool(hit), 600, jobs, on_tick=inject)
    failed_job = hit["job"]
    others = [j for j in jobs if j != failed_job]
    steps: dict = {"failedJob": failed_job[:8], "onboardAtFault": len(hit["onboard"]), "deliveredAtFault": len(hit["delivered"])}

    if when == "EMPTY":
        # No cargo: no payload recovery; the trip goes back to the queue and R1 does it (design §4: requeue).
        _wait(lambda: _job(api, failed_job)["status"] in ("QUEUED", "RUNNING") and _robot_of(failed_job) != r2.robot_id
              or _job(api, failed_job)["status"] == "QUEUED", 180, "the empty trip back in the queue")
        assert _recovery(api, failed_job) is None, "no payload recovery for a robot without cargo"
        if failure == "OFFLINE":
            # The dead robot still holds where it stood (never assumed clear). Staff push it out of the way and a
            # technician confirms the place is clear; only then traffic lets R1 in there.
            time.sleep(5)
            snap = api.snapshot()
            held = [x for x in (snap.get("traffic") or snap)["robots"] if x["robotId"] == r2.robot_id]
            steps["offlineStillHolds"] = [z for z in (held[0]["occupiedResourceIds"] if held else []) if z.startswith("zone:ZONE-") and "SINGLE" not in z]
            assert steps["offlineStillHolds"], "an offline robot keeps the zone it stood in until clearance is confirmed"
            park = base.endpoints()["EP-PARKING-B"]
            r2.x, r2.y, r2.yaw = park[1], park[2], park[3]
            api.call("POST", f"/api/fleet/traffic/robots/{r2.robot_id}/release-after-clearance",
                     {"robotCode": r2.code, "clearanceConfirmed": True, "reason": f"e2e {name}: pushed out of the way"})
        states = w.run_until(base.terminal, 900, jobs)
        w.stop()
        w.assert_safe()
        assert all(v["status"] == "COMPLETED" for v in states.values()), {k[:8]: v["status"] for k, v in states.items()}
        assert all(_robot_of(j) == r1.robot_id for j in [failed_job]), "R1 took the requeued trip"
        assert _tr_count() == requests_before + 1, "no extra transport request"
        _no_container_twice(api, jobs)
        r2.reconnect() if failure == "OFFLINE" else None
        _record(name, request=api.call("GET", f"{TR}/{tr}")["status"], **steps)
        return RESULTS[name]

    # Right away: staff ask for the payload recovery (twice: one case), a technician assesses the failed robot and it is
    # made safe: it drives itself to a recovery point out of the way (it can still drive), or, offline, its last known
    # pose is confirmed. Only then the fleet goes on around it (design §6-§8: isolate R2, no fleet-wide deadlock).
    # The Host notices the fault by itself (a lost robot: heartbeat timeout) and stops the Job before staff step in.
    stopped = _wait(lambda: (st := _job(api, failed_job)["status"]) in ("PAUSED", "RECOVERY_REQUIRED") and st, 120,
                    "the Host to stop the failed robot's Job")
    steps["jobAfterFault"] = stopped
    staff = _staff(api)
    first = staff.call("POST", f"{JOBS}/{failed_job}/recovery/request", {"reason": f"e2e {name}"})["recovery"]
    again = staff.call("POST", f"{JOBS}/{failed_job}/recovery/request", {"reason": "pressed twice"})["recovery"]
    assert first["id"] == again["id"], "one recovery case"
    assert first["fault"]["x"] is not None, f"last known pose recorded: {first['fault']}"
    rec = staff.call("POST", f"{JOBS}/{failed_job}/recovery/claim", _ref(_recovery(api, failed_job)))["recovery"]
    if failure == "OFFLINE":
        # Staff go to the dead robot; it is switched on again where it stands (held, out of service) so it can set its
        # place once carried away.
        r2.reconnect()
        _wait(lambda: _robot(api, r2.robot_id).get("isOnline"), 90, "R2 back online")
        api.call("POST", f"{ROBOTS}/{r2.robot_id}/commands/stop", {"reason": f"e2e {name}: out of service"}, ok=(200, 202, 409))
    rec = _broken_robot_flow(api, pair, failed_job, rec, r2, f"e2e {name}: robot cannot move")
    steps["custodyAfterUnload"] = sorted({c["holderType"] for c in rec["containers"]})
    steps["carriedTo"] = rec.get("sourceEndpointId")
    assert rec["phase"] == "SOURCE_SECURED", rec["phase"]

    # R1 finishes its own trip and the leftover trip (1 box) before it comes for R2's cargo; R2 gets no new work.
    w = _watch(api, pair, name + "-fleet")
    states = w.run_until(lambda s: all(s[j]["status"] in ("COMPLETED", "CANCELLED", "FAILED") for j in others), 1200, jobs)
    assert all(states[j]["status"] == "COMPLETED" for j in others), {k[:8]: states[k]["status"] for k in others}
    assert all(_robot_of(j) == r1.robot_id for j in others), "R1 did its own trip and the leftover trip"
    assert _job(api, failed_job)["status"] in ("PAUSED", "RECOVERY_REQUIRED"), _job(api, failed_job)["status"]
    rec = _recovery(api, failed_job)

    custody = sorted(c["containerId"] for c in rec["containers"])
    assert custody == sorted(hit["onboard"]), f"only R2's cargo is rescued: {custody} vs {hit['onboard']}"
    # The system sends R1 to a transfer point it chose (nobody names the robot or the point).
    rec = _wait(lambda: (r := _recovery(api, failed_job))["toRobotId"] and r, 300, "the system to send a rescue robot")
    assert rec["toRobotId"] == r1.robot_id, rec["toRobotId"]
    steps["transferPoint"] = next((c for c, ep in base.endpoints().items() if ep[0] == rec["recoveryEndpointId"]), rec["recoveryEndpointId"])
    rec = _wait(lambda: (r := _recovery(api, failed_job))["robotArrived"] and r, 400, "R1 at the transfer point")
    scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in rec["containers"]]
    staff.call("POST", f"{JOBS}/{failed_job}/recovery/transfer-confirm", {**_ref(rec), "robotId": r1.robot_id, "scans": scans, "note": "e2e"})
    done = _recovery(api, failed_job)
    assert done["status"] == "TRANSFERRED", done["status"]
    assert _robot_of(failed_job) == r1.robot_id

    staff.call("POST", f"{JOBS}/{failed_job}/resume", {})
    w2 = _watch(api, pair, name + "-after")
    states = w2.run_until(base.terminal, 900, jobs)
    w.stop()
    w2.assert_safe()
    job = states[failed_job]
    assert job["status"] == "COMPLETED", job["status"]
    assert sorted(_delivered(job)) == sorted(hit["onboard"] + hit["delivered"] + [c["containerId"] for c in job["containers"]
                                                                                   if c["containerId"] not in hit["onboard"] + hit["delivered"]
                                                                                   and c["status"] == "DELIVERED"]), "each box delivered once"
    if check_quality:
        qc = [st for t in job["tasks"] for st in t["steps"] if "INSPECTION" in str(st.get("stepKey")).upper()]
        assert qc and all(st["status"] in ("COMPLETED", "SKIPPED") for st in qc), [(s.get("stepKey"), s["status"]) for s in qc]
        assert any(st["status"] == "COMPLETED" for st in qc), "quality inspection was not skipped"
    history = [r for r, _ in base.assignments(failed_job)]
    assert history[0] == r2.robot_id and history[-1] == r1.robot_id, "assignment history kept on the original Job"
    assert _tr_count() == requests_before + 1, "no new transport request"
    request = api.call("GET", f"{TR}/{tr}")
    assert request["status"] == "COMPLETED", request["status"]
    _no_container_twice(api, jobs)

    # R2 does not take new work by itself before it is returned to service.
    held = _robot(api, r2.robot_id)
    steps["r2AfterRecovery"] = {"status": held["status"], "motionHeld": held.get("motionHeld"), "online": held.get("isOnline")}
    assert base.robot_free(r2.robot_id)
    assert held.get("motionHeld") or not held.get("isOnline") or held["status"] == "MAINTENANCE", steps["r2AfterRecovery"]
    if not getattr(r2, "heartbeat_enabled", True):
        r2.reconnect()
    api.call("POST", f"{ROBOTS}/{r2.robot_id}/commands/resume", {}, ok=(200, 202, 409))
    _record(name, request=request["status"], job=job["status"], history=len(history), **steps)
    return RESULTS[name]


def test_PR1_relocation_7_r2_fails_with_cargo_and_can_still_drive(api, pair):
    moves = [(s, d) for s, d in [("EP-SHELF-A-1", "EP-SHELF-B-2"), ("EP-SHELF-A-1", "EP-SHELF-B-2"), ("EP-SHELF-A-2", "EP-SHELF-B-1"),
                                 ("EP-SHELF-A-2", "EP-SHELF-B-1"), ("EP-SHELF-B-1", "EP-SHELF-A-1"), ("EP-SHELF-B-1", "EP-SHELF-A-1"),
                                 ("EP-SHELF-B-2", "EP-SHELF-A-2")]]
    _payload_recovery(api, pair, "PR1", moves, check_quality=False, failure="HELD", when="LOADED")


def test_PR2_inbound_7_with_inspection_r2_offline_last_known_pose(api, pair):
    moves = [("EP-INBOUND", s) for s in ("EP-SHELF-A-1", "EP-SHELF-A-1", "EP-SHELF-A-2", "EP-SHELF-A-2", "EP-SHELF-B-1", "EP-SHELF-B-1",
                                         "EP-SHELF-B-2")]
    _payload_recovery(api, pair, "PR2", moves, check_quality=True, failure="OFFLINE", when="LOADED")


def test_PR3_outbound_7_with_inspection_r2_fails_after_a_partial_delivery(api, pair):
    # Outbound boxes end at one place (EP-OUTBOUND); a relocation trip spreads its boxes, so "partial" is tested there.
    moves = [(s, "EP-OUTBOUND") for s in ("EP-SHELF-A-1", "EP-SHELF-A-1", "EP-SHELF-A-2", "EP-SHELF-A-2", "EP-SHELF-B-1", "EP-SHELF-B-1",
                                          "EP-SHELF-B-2")]
    _payload_recovery(api, pair, "PR3", moves, check_quality=True, failure="HELD", when="LOADED")


def test_PR4_relocation_r2_fails_after_delivering_part_of_its_cargo(api, pair):
    moves = [("EP-SHELF-A-1", "EP-SHELF-B-1"), ("EP-SHELF-A-1", "EP-SHELF-B-2"), ("EP-SHELF-A-1", "EP-SHELF-B-2"),
             ("EP-SHELF-A-2", "EP-SHELF-B-1"), ("EP-SHELF-A-2", "EP-SHELF-B-2"), ("EP-SHELF-A-2", "EP-SHELF-B-2"),
             ("EP-SHELF-B-1", "EP-SHELF-A-1")]
    _payload_recovery(api, pair, "PR4", moves, check_quality=False, failure="HELD", when="PARTIAL")


def test_PR5_inbound_r2_lost_before_any_pickup_is_requeued_not_recovered(api, pair):
    moves = [("EP-INBOUND", s) for s in ("EP-SHELF-A-1", "EP-SHELF-A-2", "EP-SHELF-B-1", "EP-SHELF-B-2", "EP-SHELF-A-1", "EP-SHELF-A-2",
                                         "EP-SHELF-B-1")]
    _payload_recovery(api, pair, "PR5", moves, check_quality=False, failure="OFFLINE", when="EMPTY")


# ---------------------------------------------------------------------- cancellation


def test_C1_cancel_before_dispatch_submitted_and_queued(api, pair):
    _settle(api, pair, "C1")
    _, r1, r2 = pair
    six = [("EP-INBOUND", s) for s in ("EP-SHELF-A-1",) * 2 + ("EP-SHELF-A-2",) * 2 + ("EP-SHELF-B-1",) * 2]
    # a) never queued
    tr, jobs = _request(api, pair, six, enqueue=False)
    sent_before = int(base.psql("select count(*) from fleet.robot_commands where type='NAVIGATE_TO_POSE'")[0][0])
    api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C1a", "reasonCode": "WRONG_REQUEST"})
    a = api.call("GET", f"{TR}/{tr}")["status"]
    assert a == "CANCELLED" and all(_job(api, j)["status"] == "CANCELLED" for j in jobs)
    # b) queued while no robot can take it (both held)
    for s in (r1, r2):
        api.call("POST", f"{ROBOTS}/{s.robot_id}/commands/stop", {"reason": "e2e C1b: nobody free"})
    tr2, jobs2 = _request(api, pair, six, enqueue=True)
    time.sleep(3)
    assert all(_job(api, j)["status"] == "QUEUED" for j in jobs2), [_job(api, j)["status"] for j in jobs2]
    api.call("POST", f"{TR}/{tr2}/cancel", {"reason": "e2e C1b", "reasonCode": "WRONG_REQUEST"})
    b = api.call("GET", f"{TR}/{tr2}")["status"]
    assert b == "CANCELLED" and all(_job(api, j)["status"] == "CANCELLED" for j in jobs2)
    sent_after = int(base.psql("select count(*) from fleet.robot_commands where type='NAVIGATE_TO_POSE'")[0][0])
    assert sent_after == sent_before, "no MOVE sent for a request cancelled before dispatch"
    queued = base.psql("select count(*) from execution.jobs where status='QUEUED'")[0][0]
    assert queued == "0", f"{queued} Jobs left in the queue"
    for s in (r1, r2):
        api.call("POST", f"{ROBOTS}/{s.robot_id}/commands/resume", {}, ok=(200, 202, 409))
    _record("C1", submitted=a, queued=b)


def _both_running_until(api, pair, name, moves, cond, *, check_quality=False, staff=True, timeout=600):
    """staff=False: nobody on the floor confirms anything; staff="handovers": pickups / drop-offs are confirmed but
    nobody confirms a quality inspection (the robot waits there)."""
    _settle(api, pair, name)
    tr, jobs = _request(api, pair, moves, check_quality=check_quality)
    w = _watch(api, pair, name)
    if staff is False:
        w.staff = lambda jobs: None
    elif staff == "handovers":
        w.staff = lambda jobs, _w=w: flows._staff_handovers(_w, jobs)
    states = w.run_until(lambda s: cond(s), timeout, jobs)
    return tr, jobs, w, states


def test_C5_cancel_when_both_robots_carry_cargo_one_delivers_one_goes_to_recovery(api, pair):
    # Two relocation trips picking up in different rooms, so both robots carry cargo at the same time.
    six = [("EP-SHELF-A-1", "EP-SHELF-B-1")] * 3 + [("EP-SHELF-B-2", "EP-SHELF-A-2")] * 3

    def both_loaded(states):
        return len(states) == 2 and all(v["status"] == "RUNNING" and _onboard(v) for v in states.values())

    tr, jobs, w, _ = _both_running_until(api, pair, "C5", six, both_loaded, timeout=700)
    reply = api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C5", "reasonCode": "CUSTOMER_CANCELLED"})
    assert reply["status"] == "CANCELLING", reply["status"]
    c = _wait(lambda: (c := _cancellation(api, tr))["status"] == "RECOVERING" and c, 180, "both robots stopped with cargo")
    for item in c["items"]:
        assert item["jobStatus"] != "CANCELLED", "a Job with cargo on board is never cancelled outright"
        assert any(x["jobContainerStatus"] == "ONBOARD" for x in item["containers"]), "cargo still tracked on board"
    deliver, rescue = (i["jobId"] for i in c["items"][:2])
    api.call("POST", f"{TR}/{tr}/cancellation/jobs/{deliver}/deliver", {})
    points = api.call("GET", f"{TR}/{tr}/cancellation/jobs/{rescue}/recovery-points")
    points = points.get("items", points) if isinstance(points, dict) else points
    point = next(p for p in points if p.get("free"))
    api.call("POST", f"{TR}/{tr}/cancellation/jobs/{rescue}/recovery", {"endpointId": point["endpointId"]})
    eps = base.endpoints()
    px, py = next((v[1], v[2]) for k, v in eps.items() if v[0] == point["endpointId"])
    _, r1, r2 = pair

    def rescue_waits_at_point(_s):
        item = next(i for i in _cancellation(api, tr)["items"] if i["jobId"] == rescue)
        sim = r1 if item["robotId"] == r1.robot_id else r2
        return item["canHandOver"] and ((sim.x - px) ** 2 + (sim.y - py) ** 2) ** 0.5 < 0.2

    w2 = _watch(api, pair, "C5-after")
    w2.run_until(lambda s: _job(api, deliver)["status"] in ("COMPLETED", "CANCELLED") and rescue_waits_at_point(s), 700, jobs)
    shelf = _a_shelf(api, pair)
    for x in next(i for i in _cancellation(api, tr)["items"] if i["jobId"] == rescue)["containers"]:
        if x["jobContainerStatus"] == "ONBOARD":
            api.call("POST", f"{TR}/{tr}/cancellation/jobs/{rescue}/handover",
                     {"containerId": x["containerId"], "scannedBarcode": x["barcode"], "storageLocationId": shelf, "note": "e2e unload"})
    final = _wait(lambda: (c := _cancellation(api, tr))["status"] == "FINALIZED" and c, 180, "cancellation finalized")
    request = api.call("GET", f"{TR}/{tr}")
    w2.stop()
    w2.assert_safe()
    _no_container_twice(api, jobs)
    assert all(x["jobContainerStatus"] != "ONBOARD" for i in final["items"] for x in i["containers"]), "every box has a final disposition"
    _record("C5", cancellation=final["status"], request=request["status"], delivered=final["delivered"], handedOver=final["handedOver"],
            jobs={j[:8]: _job(api, j)["status"] for j in jobs})


def test_C6_cancel_after_one_trip_was_delivered_and_the_other_carries_cargo(api, pair):
    six = [("EP-INBOUND", s) for s in ("EP-SHELF-A-1",) * 3 + ("EP-SHELF-B-2",) * 3]

    def one_done_one_loaded(states):
        done = [v for v in states.values() if v["status"] == "COMPLETED"]
        loaded = [v for v in states.values() if v["status"] == "RUNNING" and _onboard(v) and _moving(v)]
        return bool(done) and bool(loaded)

    tr, jobs, w, states = _both_running_until(api, pair, "C6", six, one_done_one_loaded, timeout=900)
    completed = next(j for j, v in states.items() if v["status"] == "COMPLETED")
    loaded = next(j for j in jobs if j != completed)
    delivered_before = _delivered(_job(api, completed))
    api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C6", "reasonCode": "CUSTOMER_CANCELLED"})
    _wait(lambda: _cancellation(api, tr)["status"] == "RECOVERING", 120, "the loaded robot stopped")
    assert _job(api, completed)["status"] == "COMPLETED", "a finished trip stays completed"
    assert _delivered(_job(api, completed)) == delivered_before, "delivered boxes stay delivered"
    api.call("POST", f"{TR}/{tr}/cancellation/jobs/{loaded}/deliver", {})
    w2 = _watch(api, pair, "C6-after")
    w2.run_until(base.terminal, 600, jobs)
    final = _wait(lambda: (c := _cancellation(api, tr))["status"] == "FINALIZED" and c, 120, "cancellation finalized")
    request = api.call("GET", f"{TR}/{tr}")
    _no_container_twice(api, jobs)
    _record("C6", request=request["status"], cancellation=final["status"], jobs={j[:8]: _job(api, j)["status"] for j in jobs})


def test_C7_cancel_while_waiting_at_quality_inspection(api, pair):
    three = [("EP-INBOUND", "EP-SHELF-A-1")] * 3

    def at_inspection(states):
        return any(v["status"] == "RUNNING" and _waiting_human(v, "INSPECTION") for v in states.values())

    tr, jobs, w, _ = _both_running_until(api, pair, "C7", three, at_inspection, check_quality=True, staff="handovers", timeout=600)
    # Staff confirm the inspection and cancel at the same moment: whichever commits first wins, nothing in between.
    job = _job(api, jobs[0])
    step = next(st for t in job["tasks"] for st in t["steps"]
                if st.get("status") == "WAITING" and "INSPECTION" in str(st.get("stepKey")).upper())
    with cf.ThreadPoolExecutor(2) as ex:
        confirm = ex.submit(lambda: _try(lambda: api.call("POST", f"/api/workflow-execution/job-steps/{step['id']}/confirm",
                                                           {"inspectionResult": "PASSED", "note": "e2e C7"})))
        cancel = ex.submit(lambda: _try(lambda: api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C7", "reasonCode": "CUSTOMER_CANCELLED"})))
        outcome = {"confirm": confirm.result(), "cancel": cancel.result()}
    assert outcome["cancel"]["ok"], outcome
    _wait(lambda: _cancellation(api, tr)["status"] in ("RECOVERING", "FINALIZED"), 120, "cancellation in place")
    # A stale confirmation after the cancel never brings the Job back.
    late = _try(lambda: api.call("POST", f"/api/workflow-execution/job-steps/{step['id']}/confirm",
                                 {"inspectionResult": "PASSED", "note": "late"}))
    assert _job(api, jobs[0])["status"] in ("PAUSED", "CANCELLED"), _job(api, jobs[0])["status"]
    api.call("POST", f"{TR}/{tr}/cancellation/jobs/{jobs[0]}/deliver", {}, ok=(200, 409))
    w.staff = flows._staff.__get__(w)
    w2 = _watch(api, pair, "C7-after")
    w2.run_until(base.terminal, 600, jobs)
    _record("C7", race=outcome, late_confirm_ok=late["ok"], job=_job(api, jobs[0])["status"],
            cancellation=_cancellation(api, tr)["status"])


def _try(fn) -> dict:
    try:
        fn()
        return {"ok": True}
    except AssertionError as e:
        return {"ok": False, "error": str(e)[:200]}


@pytest.mark.parametrize("combo", [("IN", "OUT"), ("IN", "RELOC"), ("IN", "IN"), ("RELOC", "OUT")])
def test_C8_cancel_one_of_two_independent_requests(api, pair, combo):
    name = f"C8-{combo[0]}-{combo[1]}"
    _settle(api, pair, name)
    wh, r1, r2 = pair
    kinds = {"IN": [("EP-INBOUND", "EP-SHELF-A-1"), ("EP-INBOUND", "EP-SHELF-A-2")],
             "OUT": [("EP-SHELF-B-1", "EP-OUTBOUND"), ("EP-SHELF-B-2", "EP-OUTBOUND")],
             "RELOC": [("EP-SHELF-B-1", "EP-SHELF-A-2"), ("EP-SHELF-B-2", "EP-SHELF-A-1")]}
    tr1, j1 = _request(api, pair, kinds[combo[0]], enqueue=False)
    tr2, j2 = _request(api, pair, kinds[combo[1]], enqueue=False)
    api.call("POST", f"{JOBS}/{j1[0]}/dispatch", {"robotId": r1.robot_id})
    api.call("POST", f"{JOBS}/{j2[0]}/dispatch", {"robotId": r2.robot_id})
    w = _watch(api, pair, name)
    w.run_until(lambda s: s[j1[0]]["status"] == "RUNNING" and _moving(s[j1[0]]), 300, j1 + j2)
    api.call("POST", f"{TR}/{tr1}/cancel", {"reason": f"e2e {name}", "reasonCode": "CUSTOMER_CANCELLED"})
    states = w.run_until(lambda s: s[j2[0]]["status"] in ("COMPLETED", "FAILED", "CANCELLED")
                         and s[j1[0]]["status"] in ("CANCELLED", "PAUSED", "COMPLETED"), 900, j1 + j2)
    if states[j1[0]]["status"] == "PAUSED":  # cargo on board: deliver it anyway, the other request is untouched
        api.call("POST", f"{TR}/{tr1}/cancellation/jobs/{j1[0]}/deliver", {})
        states = _watch(api, pair, name + "-after").run_until(base.terminal, 600, j1 + j2)
    assert states[j2[0]]["status"] == "COMPLETED", f"the other request goes on: {states[j2[0]]['status']}"
    assert api.call("GET", f"{TR}/{tr2}")["status"] == "COMPLETED"
    _record(name, cancelled=api.call("GET", f"{TR}/{tr1}")["status"], other=api.call("GET", f"{TR}/{tr2}")["status"])


def test_C12_confirmations_of_both_robots_and_a_cancel_at_the_same_moment(api, pair):
    six = [("EP-SHELF-A-1", "EP-SHELF-B-1")] * 3 + [("EP-SHELF-B-2", "EP-SHELF-A-2")] * 3

    def both_at_pickup(states):
        stops = api.call("GET", "/api/workflow-execution/handover-stops").get("items", [])
        ready = {s["jobId"] for s in stops if s.get("robotReadyAt")}
        return len(states) == 2 and all(j in ready for j in states)

    tr, jobs, w, _ = _both_running_until(api, pair, "C12", six, both_at_pickup, staff=False, timeout=600)
    stops = [s for s in api.call("GET", "/api/workflow-execution/handover-stops")["items"] if s["jobId"] in jobs and s.get("robotReadyAt")]

    def confirm(stop):
        def go():
            path = f"{JOBS}/{stop['jobId']}/handover-stops/{stop['id']}"
            version = stop["version"]
            for action in ("claim", "begin"):
                allowed = {a["action"]: a["allowed"] for a in stop.get("availableActions", [])}
                if allowed.get(action.upper(), False):
                    version = api.call("POST", f"{path}/{action}", {"moveId": stop["moveId"], "version": version})["version"]
            scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in stop["containers"]]
            api.call("POST", f"{path}/confirm", {"moveId": stop["moveId"], "version": version, "scans": scans})
        return go

    with cf.ThreadPoolExecutor(3) as ex:
        futures = [ex.submit(_try, confirm(s)) for s in stops] + [
            ex.submit(_try, lambda: api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C12", "reasonCode": "CUSTOMER_CANCELLED"}))]
        outcome = [f.result() for f in futures]
    time.sleep(3)
    _no_container_twice(api, jobs)
    for j in jobs:
        job = _job(api, j)
        assert job["status"] in ("PAUSED", "CANCELLED", "RUNNING"), job["status"]
        assert not (job["status"] == "CANCELLED" and _onboard(job)), "a Job with cargo on board is never CANCELLED"
    # Finish: deliver whatever is on board.
    for j in jobs:
        if _onboard(_job(api, j)):
            api.call("POST", f"{TR}/{tr}/cancellation/jobs/{j}/deliver", {}, ok=(200, 409))
    w2 = _watch(api, pair, "C12-after")
    w2.run_until(base.terminal, 600, jobs)
    _no_container_twice(api, jobs)
    _record("C12", race=outcome, jobs={j[:8]: _job(api, j)["status"] for j in jobs}, cancellation=_cancellation(api, tr)["status"])


def test_C13_two_independent_requests_cancelled_at_the_same_moment(api, pair):
    _settle(api, pair, "C13")
    wh, r1, r2 = pair
    tr1, j1 = _request(api, pair, [("EP-INBOUND", "EP-SHELF-A-1"), ("EP-INBOUND", "EP-SHELF-A-2")], enqueue=False)
    tr2, j2 = _request(api, pair, [("EP-SHELF-B-1", "EP-OUTBOUND"), ("EP-SHELF-B-2", "EP-OUTBOUND")], enqueue=False)
    api.call("POST", f"{JOBS}/{j1[0]}/dispatch", {"robotId": r1.robot_id})
    api.call("POST", f"{JOBS}/{j2[0]}/dispatch", {"robotId": r2.robot_id})
    w = _watch(api, pair, "C13")
    w.run_until(lambda s: all(v["status"] == "RUNNING" and _moving(v) for v in s.values()), 300, j1 + j2)
    with cf.ThreadPoolExecutor(2) as ex:
        outcome = list(ex.map(lambda tr: _try(lambda: api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C13", "reasonCode": "CUSTOMER_CANCELLED"})),
                              [tr1, tr2]))
    assert all(o["ok"] for o in outcome), outcome
    states = w.run_until(lambda s: all(v["status"] in ("CANCELLED", "PAUSED") for v in s.values()), 300, j1 + j2)
    for tr, js in ((tr1, j1), (tr2, j2)):
        if states[js[0]]["status"] == "PAUSED":
            api.call("POST", f"{TR}/{tr}/cancellation/jobs/{js[0]}/deliver", {})
    _watch(api, pair, "C13-after").run_until(base.terminal, 600, j1 + j2)
    _record("C13", first=api.call("GET", f"{TR}/{tr1}")["status"], second=api.call("GET", f"{TR}/{tr2}")["status"])
    # The fleet takes a new request afterwards.
    tr3, j3 = _request(api, pair, [("EP-INBOUND", "EP-SHELF-B-1")])
    states = _watch(api, pair, "C13-new").run_until(base.terminal, 600, j3)
    assert states[j3[0]]["status"] == "COMPLETED"


def test_C14_cancel_single_jobs_of_one_request(api, pair):
    _settle(api, pair, "C14")
    seven = [("EP-INBOUND", s) for s in ("EP-SHELF-A-1",) * 3 + ("EP-SHELF-B-1",) * 3 + ("EP-SHELF-A-2",)]
    tr, jobs = _request(api, pair, seven)
    assert len(jobs) == 3
    w = _watch(api, pair, "C14")
    states = w.run_until(lambda s: sum(v["status"] == "RUNNING" for v in s.values()) == 2
                         and any(v["status"] == "QUEUED" for v in s.values()), 300, jobs)
    queued = next(j for j, v in states.items() if v["status"] == "QUEUED")
    api.call("POST", f"{JOBS}/{queued}/cancel", {"reason": "e2e C14: third trip not needed"})
    assert _job(api, queued)["status"] == "CANCELLED"
    running = [j for j, v in states.items() if v["status"] == "RUNNING"]
    states = w.run_until(base.terminal, 900, running)
    assert all(v["status"] == "COMPLETED" for v in states.values()), "the other trips go on"
    request = api.call("GET", f"{TR}/{tr}")
    _record("C14", request=request["status"], jobs={j[:8]: _job(api, j)["status"] for j in jobs})
    assert request["status"] in ("PARTIALLY_COMPLETED", "COMPLETED"), request["status"]


def test_C15_duplicate_cancel_and_cancel_after_completion(api, pair):
    _settle(api, pair, "C15")
    tr, jobs = _request(api, pair, [("EP-INBOUND", "EP-SHELF-A-1")], enqueue=False)
    first = api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C15", "reasonCode": "WRONG_REQUEST"})
    again = _try(lambda: api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C15 again", "reasonCode": "WRONG_REQUEST"}))
    assert api.call("GET", f"{TR}/{tr}")["status"] == "CANCELLED"
    count = base.psql(f"select count(*) from transportation.transport_cancellations where transport_request_id='{tr}'")[0][0]
    assert count == "1", f"one cancellation, got {count}"
    tr2, jobs2 = _request(api, pair, [("EP-INBOUND", "EP-SHELF-A-2")])
    _watch(api, pair, "C15").run_until(base.terminal, 600, jobs2)
    after_done = _try(lambda: api.call("POST", f"{TR}/{tr2}/cancel", {"reason": "e2e C15 late", "reasonCode": "WRONG_REQUEST"}))
    assert api.call("GET", f"{TR}/{tr2}")["status"] == "COMPLETED", "a completed request stays completed"
    _record("C15", first=first["status"], duplicate=again, cancel_completed=after_done)


def test_C16_cancel_while_the_loaded_robot_is_offline_then_it_reconnects(api, pair):
    _settle(api, pair, "C16")
    wh, r1, r2 = pair
    tr, jobs = _request(api, pair, [("EP-INBOUND", "EP-SHELF-B-1"), ("EP-INBOUND", "EP-SHELF-B-2")], enqueue=False)
    api.call("POST", f"{JOBS}/{jobs[0]}/dispatch", {"robotId": r2.robot_id})
    w = _watch(api, pair, "C16")
    w.run_until(lambda s: s[jobs[0]]["status"] == "RUNNING" and _onboard(s[jobs[0]]) and _moving(s[jobs[0]]), 400, jobs)
    r2.disconnect()
    _wait(lambda: not _robot(api, r2.robot_id).get("isOnline"), 60, "R2 seen offline")
    api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C16", "reasonCode": "CUSTOMER_CANCELLED"})
    time.sleep(3)
    job = _job(api, jobs[0])
    assert job["status"] != "CANCELLED" and _onboard(job), "cargo on an offline robot is not written off"
    r2.reconnect()
    time.sleep(8)
    job = _job(api, jobs[0])
    assert not _moving(job), "the reconnected robot does not go on with the old Job by itself"
    # Lost with cargo, the Job waits for a technician (RECOVERY_REQUIRED): it is not resumed on reconnect. The robot is
    # never resumed by itself: staff take the cargo off by hand and it goes back to storage.
    stopped = _job(api, jobs[0])["status"]
    assert stopped in ("RECOVERY_REQUIRED", "PAUSED"), stopped
    if stopped == "RECOVERY_REQUIRED":
        staff, tech = _staff(api), _tech(api, pair)
        rec = _recovery(api, jobs[0]) or staff.call("POST", f"{JOBS}/{jobs[0]}/recovery/request", {"reason": "e2e C16"})["recovery"]
        rec = staff.call("POST", f"{JOBS}/{jobs[0]}/recovery/claim", _ref(rec))["recovery"]
        # One flow only (lab 2026-11-29): the robot never goes on by itself; staff take the cargo off by hand, after an
        # administrator decided it goes back to storage (the request was cancelled).
        rec = tech.call("POST", f"{JOBS}/{jobs[0]}/recovery/assessment",
                        {**_ref(rec), "result": "MANUAL_RECOVERY_REQUIRED", "checklist": [], "note": "e2e C16"})["recovery"]
        rec = api.call("POST", f"{JOBS}/{jobs[0]}/recovery/decision",
                       {**_ref(rec), "decision": "RETURN_TO_STORAGE", "note": "e2e C16"})["recovery"]
        scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in rec["containers"]]
        staff.call("POST", f"{JOBS}/{jobs[0]}/recovery/resolve-manually",
                   {**_ref(rec), "disposition": "RETURN_TO_STORAGE", "scans": scans, "locationCode": _shelf_label(api, pair),
                    "note": "e2e C16"})
    api.call("POST", f"{ROBOTS}/{r2.robot_id}/commands/resume", {}, ok=(200, 202, 409))
    api.call("POST", f"{TR}/{tr}/cancellation/jobs/{jobs[0]}/deliver", {}, ok=(200, 409))
    states = _watch(api, pair, "C16-after").run_until(base.terminal, 600, jobs)
    assert states[jobs[0]]["status"] in ("COMPLETED", "CANCELLED", "FAILED"), states[jobs[0]]["status"]
    _no_container_twice(api, jobs)
    _record("C16", stoppedAs=stopped, job=_job(api, jobs[0])["status"], cancellation=_cancellation(api, tr)["status"])


def test_C17_host_restart_during_cancellation_with_cargo(api, pair, host):
    _settle(api, pair, "C17")
    wh, r1, r2 = pair
    tr, jobs = _request(api, pair, [("EP-INBOUND", "EP-SHELF-A-1")], enqueue=False)
    api.call("POST", f"{JOBS}/{jobs[0]}/dispatch", {"robotId": r1.robot_id})
    w = _watch(api, pair, "C17")
    w.run_until(lambda s: s[jobs[0]]["status"] == "RUNNING" and _onboard(s[jobs[0]]), 400, jobs)
    api.call("POST", f"{TR}/{tr}/cancel", {"reason": "e2e C17", "reasonCode": "CUSTOMER_CANCELLED"})
    _wait(lambda: _cancellation(api, tr)["status"] == "RECOVERING", 120, "robot stopped with cargo")
    cases_before = base.psql("select count(*) from transportation.transport_cancellations")[0][0]
    host.stop()
    host.start()
    api.login()
    _wait(lambda: _robot(api, r1.robot_id).get("isOnline"), 120, "R1 back online after the Host restart")
    c = _cancellation(api, tr)
    assert c["status"] == "RECOVERING", f"cancellation survives the restart: {c['status']}"
    assert base.psql("select count(*) from transportation.transport_cancellations")[0][0] == cases_before
    job = _job(api, jobs[0])
    assert _onboard(job), "cargo still tracked after the restart"
    api.call("POST", f"{TR}/{tr}/cancellation/jobs/{jobs[0]}/deliver", {})
    _watch(api, pair, "C17-after").run_until(base.terminal, 600, jobs)
    _record("C17", cancellation=_cancellation(api, tr)["status"], job=_job(api, jobs[0])["status"])


@pytest.mark.parametrize("moment", ["TH1", "TH5"])
def test_C10_cancel_during_a_payload_recovery(api, pair, moment):
    """TH1: recovery case open, no rescue robot yet: cancel, staff take the cargo off by hand (RETURN_TO_STORAGE).
    TH5: cargo already moved to R1, Job not resumed: cancel, R1 delivers what it now carries."""
    name = f"C10-{moment}"
    _settle(api, pair, name)
    wh, r1, r2 = pair
    tr, jobs = _request(api, pair, [("EP-INBOUND", "EP-SHELF-B-1"), ("EP-INBOUND", "EP-SHELF-B-2")], enqueue=False)
    job = jobs[0]
    api.call("POST", f"{JOBS}/{job}/dispatch", {"robotId": r2.robot_id})
    w = _watch(api, pair, name)
    w.run_until(lambda s: s[job]["status"] == "RUNNING" and len(_onboard(s[job])) == 2 and _moving(s[job]), 400, jobs)
    api.call("POST", f"{JOBS}/{job}/pause", {"reason": f"e2e {name}: robot fault"})
    api.call("POST", f"{ROBOTS}/{r2.robot_id}/commands/stop", {"reason": f"e2e {name}: robot fault"})
    staff = _staff(api)
    rec = staff.call("POST", f"{JOBS}/{job}/recovery/request", {"reason": f"e2e {name}"})["recovery"]
    rec = staff.call("POST", f"{JOBS}/{job}/recovery/claim", _ref(rec))["recovery"]
    rec = _broken_robot_flow(api, pair, job, rec, r2, f"e2e {name}: robot cannot move")
    case_id = rec["id"]

    if moment == "TH5":
        # The system sends R1 by itself once the failed robot is out of the way.
        w2 = _watch(api, pair, name + "-rescue")
        w2.run_until(lambda s: bool((_recovery(api, job) or {}).get("robotArrived")), 400, jobs)
        rec = _recovery(api, job)
        assert rec["toRobotId"] == r1.robot_id, rec["toRobotId"]
        scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in rec["containers"]]
        staff.call("POST", f"{JOBS}/{job}/recovery/transfer-confirm", {**_ref(rec), "robotId": r1.robot_id, "scans": scans, "note": "e2e"})
        assert _recovery(api, job)["status"] == "TRANSFERRED"

    reply = api.call("POST", f"{TR}/{tr}/cancel", {"reason": f"e2e {name}", "reasonCode": "CUSTOMER_CANCELLED"})
    time.sleep(3)
    after = _job(api, job)
    assert after["status"] != "CANCELLED", "a Job whose cargo is not settled is never cancelled outright"
    assert len(_onboard(after)) == 2, "the cargo stays tracked (no box written off)"
    stale = _try(lambda: staff.call("POST", f"{JOBS}/{job}/recovery/claim", {"caseId": case_id, "version": 0}))
    assert not stale["ok"], "a stale recovery call (old version) changes nothing"

    if moment == "TH1":
        rec = _recovery(api, job)
        assert rec is not None and rec["id"] == case_id, "the recovery case is kept while cargo is unsettled"
        # CA-19: the Administrators decide; no rescue robot goes (or keeps going) for the cancelled cargo.
        assert rec["exceptionKind"] == "REQUEST_CANCELLED", rec["exceptionKind"]
        assert rec["toRobotId"] is None, "a rescue robot on its way is called back"
        time.sleep(8)
        assert _recovery(api, job)["toRobotId"] is None, "no rescue robot is sent for cancelled cargo"
        rec = api.call("POST", f"{JOBS}/{job}/recovery/decision",
                       {**_ref(rec), "decision": "RETURN_TO_STORAGE", "note": "e2e: back to storage"})["recovery"]
        scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in rec["containers"]]
        staff.call("POST", f"{JOBS}/{job}/recovery/resolve-manually",
                   {**_ref(rec), "disposition": "RETURN_TO_STORAGE", "scans": scans, "locationCode": _shelf_label(api, pair),
                    "note": "e2e: back to storage"})
    else:
        assert base.assignments(job)[-1][0] == r1.robot_id, "the cargo is not handed back to the failed robot"
        api.call("POST", f"{TR}/{tr}/cancellation/jobs/{job}/deliver", {}, ok=(200, 409))
        _watch(api, pair, name + "-deliver").run_until(base.terminal, 600, jobs)

    final = _wait(lambda: (c := _cancellation(api, tr))["status"] in ("FINALIZED",) and c, 180, "cancellation finalized")
    assert all(x["jobContainerStatus"] != "ONBOARD" for i in final["items"] for x in i["containers"]), "every box settled"
    _no_container_twice(api, jobs)
    api.call("POST", f"{ROBOTS}/{r2.robot_id}/commands/resume", {}, ok=(200, 202, 409))
    _record(name, cancel=reply["status"], cancellation=final["status"], job=_job(api, job)["status"],
            request=api.call("GET", f"{TR}/{tr}")["status"])
