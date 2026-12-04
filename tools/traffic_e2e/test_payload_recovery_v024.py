"""Payload recovery on MAP-ONE-V024 with the real Host and two SimRobots (WAROTRANS_PAYLOAD_RECOVERY_DESIGN.md).

PR-A  R1 carries a container and cannot go on (its Job is paused). Each role does its own steps (2026-12-03): staff ask for
      a payload recovery and claim it, the technician confirms R1 cannot move, staff scan the cargo off it, the technician
      carries R1 to a parking place; the SYSTEM then sends R2 to a transfer point it chooses (nobody picks it); staff scan
      the cargo onto R2 and resume: R2 delivers on the SAME Job and the request completes. No rescue robot is asked for
      before the failed robot is secured, and it never goes to the failed robot's place.

    WARO_E2E_HOST_DLL=<Host build> python -m pytest tools/traffic_e2e/test_payload_recovery_v024.py -s
"""

from __future__ import annotations

import json
import time

import os

import harness

# WARO_E2E_FLOWS=v027 runs the same cases on the v027 harness (any bundle via WARO_E2E_MAP, e.g. map_one_v030 + Zones).
if os.environ.get("WARO_E2E_FLOWS", "v024") == "v027":
    import test_flows_v027 as flows
    from test_flows_v027 import api, host, pair  # noqa: F401 - pytest fixtures
    # V024 shelf names -> the four-shelf maps (V027..V030).
    EP_ALIAS = {"EP-SHELF-B": "EP-SHELF-B-1", "EP-SHELF-C": "EP-SHELF-B-2", "EP-QUEUE": "EP-QUEUE-B"}
else:
    import test_flows_v024 as flows
    from test_flows_v024 import api, host, pair  # noqa: F401 - pytest fixtures
    EP_ALIAS = {}


def EP(code: str) -> str:
    return EP_ALIAS.get(code, code)

base = flows.base
JOBS = "/api/workflow-execution/jobs"
TR = "/api/transportation/transport-requests"
CHECKLIST = [{"item": item, "ok": True} for item in (
    "Motor and driver stop safely", "Encoders / odometry trusted", "Lidar and safety sensors work", "Pose is right on the map",
    "Connection is stable", "Cargo sits firmly", "STOP, collision monitor and watchdog active", "Battery enough for the way")]


def _recovery(api, job_id: str) -> dict:
    return api.call("GET", f"{JOBS}/{job_id}/recovery")["recovery"]


def _ref(rec: dict) -> dict:
    return {"caseId": rec["id"], "version": rec["version"]}


def _allowed(rec: dict, action: str) -> tuple[bool, str | None]:
    entry = next((a for a in rec["availableActions"] if a["action"] == action), None)
    return (bool(entry and entry["allowed"]), entry and entry.get("reason"))


def _onboard(job: dict) -> bool:
    return any(c["status"] == "ONBOARD" for c in job.get("containers", []))


def _moving(job: dict) -> bool:
    return any(st.get("stepType") == "MOVE" and st.get("status") == "EXECUTING" for t in job["tasks"] for st in t["steps"])


def _wait(cond, timeout: float, what: str, every: float = 1.0):
    end = time.time() + timeout
    last = None
    while time.time() < end:
        last = cond()
        if last:
            return last
        time.sleep(every)
    raise AssertionError(f"timed out after {timeout:.0f}s waiting for {what}")


MAINTENANCE_OK = {"sensorsOk": True, "localizationOk": True, "stopTestOk": True, "trafficClear": True, "notes": "e2e"}


def _back_in_service(api, tech, robot) -> None:
    """The technician releases the held robot (RESUME) and signs it back into service (maintenance checklist)."""
    api.call("POST", f"/api/fleet/robots/{robot.robot_id}/commands/resume", {}, ok=(200, 202, 409))
    if api.call("GET", f"/api/fleet/robots/{robot.robot_id}")["status"] == "MAINTENANCE":
        tech.call("POST", f"/api/fleet/robots/{robot.robot_id}/maintenance/complete", MAINTENANCE_OK)
    _wait(lambda: api.call("GET", f"/api/fleet/robots/{robot.robot_id}")["status"] == "AVAILABLE", 30, "the robot back in service")


def _sim(pair, robot_id: str):
    return pair[1] if pair[1].robot_id == robot_id else pair[2]


def test_PR_A_broken_robot_unloaded_carried_away_then_a_second_robot_delivers_on_the_same_job(api, pair):
    flows._free_both_or_explain(api, pair[1], pair[2], "PR-A")
    eps = base.endpoints()
    tr, jobs = base.request(api, pair[0], [(EP("EP-INBOUND"), EP("EP-SHELF-B"))])
    job_id = jobs[0]
    w = base.Watch(api, [pair[1], pair[2]], "PR-A").start()
    paused = {}

    def pause_with_cargo(states):
        job = states[job_id]
        if not paused and job["status"] == "RUNNING" and _onboard(job) and _moving(job):
            api.call("POST", f"{JOBS}/{job_id}/pause", {"reason": "e2e PR-A: robot cannot go on"})
            paused["at"] = time.time()

    w.run_until(lambda s: bool(paused), 400, jobs, on_tick=pause_with_cargo)
    failed_id = base.assignments(job_id)[-1][0]
    failed = _sim(pair, failed_id)
    other = pair[2] if failed is pair[1] else pair[1]
    steps: dict[str, object] = {}
    staff = harness.role_api(api, "staff")
    tech = harness.role_api(api, "technician", [pair[1].robot_id, pair[2].robot_id])

    # Staff ask for a payload recovery (twice: one case).
    first = staff.call("POST", f"{JOBS}/{job_id}/recovery/request", {"reason": "e2e"})["recovery"]
    again = staff.call("POST", f"{JOBS}/{job_id}/recovery/request", {"reason": "pressed twice"})["recovery"]
    assert first["id"] == again["id"] and first["phase"] == "ASSESSMENT_REQUIRED", first
    assert first["fault"]["x"] is not None, first["fault"]

    # Before the technician: nobody asked for a rescue robot; an administrator cannot do floor steps.
    rec = _recovery(staff, job_id)
    rec = staff.call("POST", f"{JOBS}/{job_id}/recovery/claim", _ref(rec))["recovery"]
    assert rec.get("rescue") is None, rec.get("rescue")
    api.call("POST", f"{JOBS}/{job_id}/recovery/unload-confirm", {**_ref(rec), "scans": [], "holder": "STAFF"}, ok=(403,))

    # The technician confirms the robot cannot move (it is held), staff scan the cargo off it, the technician carries
    # it to a free parking place, where it sets its place (LOCALIZE); then the system sends a second robot.
    rec = tech.call("POST", f"{JOBS}/{job_id}/recovery/assessment",
                   {**_ref(rec), "result": "MANUAL_RECOVERY_REQUIRED", "checklist": [{"item": "Motor or driver", "ok": False}],
                    "note": "e2e: drive fault"})["recovery"]
    assert rec["assessment"]["result"] == "MANUAL_RECOVERY_REQUIRED", rec["assessment"]
    scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in rec["containers"]]
    rec = staff.call("POST", f"{JOBS}/{job_id}/recovery/unload-confirm",
                   {**_ref(rec), "scans": scans, "holder": "STAFF", "note": "e2e: staff took the cargo off"})["recovery"]
    assert all(c["holderType"] == "STAFF" for c in rec["containers"]), rec["containers"]
    source_points = tech.call("GET", f"{JOBS}/{job_id}/recovery/endpoint-candidates?for=SOURCE")["items"]
    steps["sourcePoints"] = [(p["code"], p["pathMeters"], p["unsuitable"]) for p in source_points]
    # The technician carries it out of everyone's way: the usable parking place farthest from where the cargo goes
    # (the first one listed may stand on the rescue robot's way to the destination: it then waits behind it for good).
    dest = eps[EP("EP-SHELF-B")]
    usable = [p for p in source_points if p["unsuitable"] in (None, "failed_robot_there", "no_path")]
    park = max(usable, key=lambda p: (p["endpointType"] == "PARK", (eps[p["code"]][1] - dest[1]) ** 2 + (eps[p["code"]][2] - dest[2]) ** 2))
    px, py = eps[park["code"]][1], eps[park["code"]][2]
    failed.carry_to(px, py)  # carried there by hand
    rec = tech.call("POST", f"{JOBS}/{job_id}/recovery/source-carried",
                   {**_ref(rec), "endpointId": park["endpointId"], "note": "e2e: carried by hand"})["recovery"]
    assert rec["phase"] == "SOURCE_SECURED" and rec["sourceEndpointId"] == park["endpointId"], rec
    assert rec["rescue"]["mode"] == "SYSTEM" and rec["rescue"]["requestedBy"] is None, rec["rescue"]  # the system asked
    steps["carriedTo"] = park["code"]

    # The system sends the second robot to a transfer point it chose, never the failed robot's place. Staff cannot pick.
    staff.call("POST", f"{JOBS}/{job_id}/recovery/rescue-robot", {**_ref(rec), "robotId": other.robot_id}, ok=(403,))
    rec = _wait(lambda: (r := _recovery(staff, job_id))["toRobotId"] and r, 120, "the system to send a rescue robot")
    assert rec["toRobotId"] == other.robot_id, rec["toRobotId"]
    assert rec["recoveryEndpointId"] != park["endpointId"], rec["recoveryEndpointId"]
    steps["transferPoint"] = next((code for code, ep in eps.items() if ep[0] == rec["recoveryEndpointId"]), rec["recoveryEndpointId"])
    rec = _wait(lambda: (r := _recovery(staff, job_id))["robotArrived"] and r["phase"] == "AWAITING_TRANSFER" and r, 300,
                "the second robot at the transfer point")
    assert rec["phase"] == "AWAITING_TRANSFER", rec["phase"]

    scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in rec["containers"]]
    staff.call("POST", f"{JOBS}/{job_id}/recovery/transfer-confirm", {**_ref(rec), "robotId": other.robot_id, "scans": scans, "note": "e2e"})
    done = _recovery(api, job_id)
    assert done["status"] == "TRANSFERRED", done["status"]
    assert all(c["holderType"] == "ROBOT" and c["holderId"] == other.robot_id for c in done["containers"]), done["containers"]
    assert base.assignments(job_id)[-1][0] == other.robot_id

    staff.call("POST", f"{JOBS}/{job_id}/resume", {})
    states = w.run_until(base.terminal, 400, jobs)
    w.stop()
    w.assert_safe()
    request = api.call("GET", f"{TR}/{tr}")
    summary = {"job": states[job_id]["status"], "request": request["status"], **steps}
    print("[PR-A] " + json.dumps(summary))
    (flows.ARTIFACTS / "payload_recovery_summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    assert states[job_id]["status"] == "COMPLETED", states[job_id]["status"]
    assert request["status"] == "COMPLETED", request["status"]

    # The failed robot stays held and in maintenance: the technician releases it and returns it to service.
    _back_in_service(api, tech, failed)


def test_PR_B_lab_breakdown_opens_the_case_by_itself_and_the_robot_drives_again_once_repaired(api, pair):
    """The demo on the real robots (2026-12-04): Fault Injection Lab PR-01 breaks the carrying robot down. Its NAVIGATE
    ends FAILED ROBOT_DRIVE_FAULT, the Job pauses as the robot's fault and the system opens the payload recovery by itself;
    each role does its steps, the system sends the other robot and the request completes. Meanwhile nothing sends the
    broken robot anywhere; repaired and released, it drives again."""
    flows._free_both_or_explain(api, pair[1], pair[2], "PR-B")
    eps = base.endpoints()
    tr, jobs = base.request(api, pair[0], [(EP("EP-INBOUND"), EP("EP-SHELF-B"))])
    job_id = jobs[0]
    w = base.Watch(api, [pair[1], pair[2]], "PR-B").start()
    broken: dict[str, str] = {}

    def break_down_with_cargo(states):
        job = states[job_id]
        if not broken and job["status"] == "RUNNING" and _onboard(job) and _moving(job):
            robot = next(s for s in (pair[1], pair[2]) if s.robot_id == base.assignments(job_id)[-1][0])
            broken["id"] = api.call("POST", "/api/lab/injections", {"scenarioId": "PR-01", "robotCode": robot.code, "ttlSeconds": 1800})["id"]
            broken["robot"] = robot.robot_id

    w.run_until(lambda s: bool(broken), 400, jobs, on_tick=break_down_with_cargo)
    failed = _sim(pair, broken["robot"])
    other = pair[2] if failed is pair[1] else pair[1]
    staff = harness.role_api(api, "staff")
    tech = harness.role_api(api, "technician", [pair[1].robot_id, pair[2].robot_id])

    # The robot's fault, not a person's: PAUSED with ROBOT_DRIVE_FAULT, reported in its telemetry.
    job = _wait(lambda: (j := api.call("GET", f"{JOBS}/{job_id}"))["status"] in ("PAUSED", "RECOVERY_REQUIRED") and j, 60,
                "the Job to stop on the breakdown")
    robot = api.call("GET", f"/api/fleet/robots/{failed.robot_id}")
    assert robot["errorCode"] == "ROBOT_DRIVE_FAULT", robot.get("errorCode")
    # Nobody presses anything: the system opens the case (Recovery:AutoOpenOnRobotFaultPauseSeconds, 60 s).
    rec = _wait(lambda: (r := _recovery(staff, job_id)) and r, 150, "the system to open the payload recovery")
    assert rec["phase"] == "ASSESSMENT_REQUIRED", rec["phase"]
    assert rec["fault"]["errorCode"] == "ROBOT_DRIVE_FAULT", rec["fault"]  # what broke, not "recovery_requested"
    opened_at = time.time()
    rec = staff.call("POST", f"{JOBS}/{job_id}/recovery/claim", _ref(rec))["recovery"]
    rec = tech.call("POST", f"{JOBS}/{job_id}/recovery/assessment",
                    {**_ref(rec), "result": "MANUAL_RECOVERY_REQUIRED", "checklist": [{"item": "Motor or driver", "ok": False}],
                     "note": "e2e PR-B: drive fault"})["recovery"]
    scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in rec["containers"]]
    rec = staff.call("POST", f"{JOBS}/{job_id}/recovery/unload-confirm", {**_ref(rec), "scans": scans, "holder": "STAFF"})["recovery"]
    # The technician cannot report it working again while it still reports its fault.
    tech.call("POST", f"{JOBS}/{job_id}/recovery/robot-recovered", {**_ref(rec), "note": "e2e"}, ok=(409,))
    source_points = tech.call("GET", f"{JOBS}/{job_id}/recovery/endpoint-candidates?for=SOURCE")["items"]
    dest = eps[EP("EP-SHELF-B")]
    usable = [p for p in source_points if p["unsuitable"] in (None, "failed_robot_there", "no_path")]
    park = max(usable, key=lambda p: (p["endpointType"] == "PARK", (eps[p["code"]][1] - dest[1]) ** 2 + (eps[p["code"]][2] - dest[2]) ** 2))
    failed.carry_to(eps[park["code"]][1], eps[park["code"]][2])
    rec = tech.call("POST", f"{JOBS}/{job_id}/recovery/source-carried", {**_ref(rec), "endpointId": park["endpointId"]})["recovery"]
    assert rec["phase"] == "SOURCE_SECURED", rec["phase"]

    rec = _wait(lambda: (r := _recovery(staff, job_id))["toRobotId"] and r, 120, "the system to send a rescue robot")
    assert rec["toRobotId"] == other.robot_id, rec["toRobotId"]
    rec = _wait(lambda: (r := _recovery(staff, job_id))["robotArrived"] and r["phase"] == "AWAITING_TRANSFER" and r, 300,
                "the second robot at the transfer point")
    scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in rec["containers"]]
    staff.call("POST", f"{JOBS}/{job_id}/recovery/transfer-confirm", {**_ref(rec), "robotId": other.robot_id, "scans": scans})
    staff.call("POST", f"{JOBS}/{job_id}/resume", {})
    states = w.run_until(base.terminal, 400, jobs)
    w.stop()
    w.assert_safe()
    request = api.call("GET", f"{TR}/{tr}")
    assert states[job_id]["status"] == "COMPLETED", states[job_id]["status"]
    assert request["status"] == "COMPLETED", request["status"]
    # While broken, nothing sent it anywhere (no NAVIGATE after the breakdown was refused or re-sent in a loop).
    refused = base.psql(
        "select count(*) from fleet.robot_commands where robot_id = '%s' and type = 'NAVIGATE_TO_POSE' "
        "and reject_reason_code = 'ROBOT_DRIVE_FAULT'" % failed.robot_id)
    assert int(refused[0][0]) == 0, f"{refused[0][0]} NAVIGATE sent to the broken robot"

    # Repaired (the Lab stops the fault) and released (RESUME): it reports no fault any more and may drive again.
    # Not back in service while it still reports its fault.
    if api.call("GET", f"/api/fleet/robots/{failed.robot_id}")["status"] == "MAINTENANCE":
        tech.call("POST", f"/api/fleet/robots/{failed.robot_id}/maintenance/complete", MAINTENANCE_OK, ok=(409,))
    api.call("POST", f"/api/lab/injections/{broken['id']}/stop", {})
    _wait(lambda: api.call("GET", f"/api/fleet/robots/{failed.robot_id}")["errorCode"] is None, 30, "the fault to clear")
    _back_in_service(api, tech, failed)
    flows._free_both_or_explain(api, pair[1], pair[2], "PR-B end")  # it can take work again
    print("[PR-B] " + json.dumps({"job": states[job_id]["status"], "request": request["status"], "carriedTo": park["code"],
                                  "caseOpenedAfterBreakdownS": round(opened_at - w.started_at, 1) if hasattr(w, "started_at") else None}))
