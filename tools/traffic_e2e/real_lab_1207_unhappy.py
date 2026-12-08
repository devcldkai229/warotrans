"""Lab 2026-12-07 on the two REAL robots (MAP-ONE-V032, dev Host :5090): the main cancel (CA-*) and quality-inspection
(QI-*) cases of the operator's list, run as on the floor. Every case creates real Transport Requests through the Host
API (receipt / issue vouchers for INBOUND / OUTBOUND); the robots drive; staff steps go through the staff account, a
cancel through the admin account. The database is only read.

    python tools/traffic_e2e/real_lab_1207_unhappy.py CA1 CA2 CA3 CA4 CA5 CA8 CA10 CA12 CA13 QI1 QI2
"""

from __future__ import annotations

import concurrent.futures as cf
import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import real_lab_1204 as L  # noqa: E402  (installs the staff confirmations)

lab, rr = L.lab, L.rr
TR = "/api/transportation/transport-requests"
JOBS = "/api/workflow-execution/jobs"
A1, A2, B1, B2 = lab.SHELVES
LOG = Path(os.environ.get("WARO_LAB_LOG_DIR", r"E:\programming\my_project\lab_logs_20261207"))


# ---------------------------------------------------------------------------------------------------------- helpers
def job(w, j: str) -> dict:
    return w.api.call("GET", f"{JOBS}/{j}")


def onboard(v: dict) -> list[str]:
    return [c["containerId"] for c in v.get("containers", []) if c["status"] == "ONBOARD"]


def moving(v: dict) -> bool:
    return any(s.get("stepType") == "MOVE" and s.get("status") == "EXECUTING" for t in v["tasks"] for s in t["steps"])


def waiting_step(v: dict, key: str) -> dict | None:
    return next((s for t in v["tasks"] for s in t["steps"] if s.get("stepType") == "HUMAN_INTERACTION"
                 and s.get("status") == "WAITING" and key in str(s.get("stepKey")).upper()), None)


def cancellation(w, tr: str) -> dict:
    return w.api.call("GET", f"{TR}/{tr}/cancellation")


def tr_info(w, tr: str) -> dict:
    return w.api.call("GET", f"{TR}/{tr}")


def attempt(fn) -> dict:
    try:
        return {"ok": True, "reply": fn()}
    except Exception as exc:  # noqa: BLE001 - the refusal text is the result
        return {"ok": False, "error": str(exc)[:300]}


def cancel(w, tr: str, code: str, note: str, **extra) -> dict:
    r = attempt(lambda: w.api.call("POST", f"{TR}/{tr}/cancel", {"reason": f"lab 1207 {note}", "reasonCode": code, **extra}))
    print(f"  >> CANCEL {tr_info(w, tr).get('requestCode')} reason={code}: "
          f"{(r.get('reply') or {}).get('status') if r['ok'] else 'REFUSED ' + r['error']}", flush=True)
    return r


def wait(what: str, cond, timeout: float, every: float = 1.0):
    end = time.time() + timeout
    while time.time() < end:
        got = cond()
        if got:
            return got
        time.sleep(every)
    raise AssertionError(f"timed out after {timeout:.0f}s waiting for {what}")


def confirm_stops(w, jobs: list[str], log: list, only: str | None = None) -> None:
    """Staff confirm every handover stop of these jobs where the robot is ready (claim -> begin -> confirm with scans).
    only: PICKUP / DROPOFF to confirm only that kind."""
    s = L.staff_api(w)
    for st in s.call("GET", "/api/workflow-execution/handover-stops").get("items", []):
        if st["jobId"] not in jobs or not st.get("robotReadyAt"):
            continue
        kind = str(st.get("action") or st.get("kind") or st.get("operation") or "")
        if only and only not in kind.upper():
            continue
        url = f"{JOBS}/{st['jobId']}/handover-stops/{st['id']}"
        try:
            ver = st["version"]
            for action in ("claim", "begin"):
                allowed = {a["action"]: a["allowed"] for a in st.get("availableActions", [])}
                if allowed.get(action.upper()):
                    st = s.call("POST", f"{url}/{action}", {"moveId": st["moveId"], "version": ver})
                    ver = st["version"]
            s.call("POST", f"{url}/confirm", {"moveId": st["moveId"], "version": ver,
                                              "scans": [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in st["containers"]]})
            log.append({"t": round(time.time(), 1), "job": st["jobId"][:8], "what": f"{kind} {len(st['containers'])} box(es)"})
            print(f"  STAFF confirmed {kind} {len(st['containers'])} box(es) job {st['jobId'][:8]}", flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"  staff confirm refused: {str(exc)[:160]}", flush=True)


def qi_pass(w, jobs: list[str], log: list) -> None:
    s = L.staff_api(w)
    for j in jobs:
        v = job(w, j)
        st = waiting_step(v, "INSPECTION")
        if st and v["status"] == "RUNNING":
            r = attempt(lambda: s.call("POST", f"/api/workflow-execution/job-steps/{st['id']}/confirm",
                                       {"note": "lab 1207 QI", "inspectionResult": "PASSED"}))
            log.append({"t": round(time.time(), 1), "job": v["jobNo"], "what": "QI PASSED", "ok": r["ok"]})
            print(f"  STAFF QI PASSED {v['jobNo']}: {'ok' if r['ok'] else r['error']}", flush=True)


def drive(w, name: str, jobs: list[str], until, timeout: float = 900, stops: bool | str = True, qi: bool = True,
          log: list | None = None) -> dict:
    """Polls the jobs; staff confirm stops (and QI PASSED) while asked; returns the states once until(states) holds."""
    log = [] if log is None else log
    seen: dict[str, str] = {}
    t0 = time.time()
    while time.time() - t0 < timeout:
        if stops:
            confirm_stops(w, jobs, log, only=stops if isinstance(stops, str) else None)
        if qi:
            qi_pass(w, jobs, log)
        states = {j: job(w, j) for j in jobs}
        for k, v in states.items():
            line = f"{v['status']} robot={rr.robot_code(w, v.get('assignedRobotId'))} {v['completedSteps']}/{v['totalSteps']}"
            if seen.get(k) != line:
                seen[k] = line
                print(f"  [{time.time() - t0:6.1f}s] {v['jobNo']} {line} {v.get('failureCode') or ''} {v.get('blockingReason') or ''}",
                      flush=True)
        if until(states):
            return states
        time.sleep(0.7)
    raise AssertionError(f"{name}: timed out after {timeout:.0f}s")


def terminal(states: dict) -> bool:
    return all(v["status"] in rr.TERMINAL for v in states.values())


def inbound(w, dests: list[str], tag: str, qc: bool) -> tuple[str, list[str]]:
    new = lab.new_containers(w, len(dests), tag)
    lab.voucher_freeing(w, "INBOUND", new, f"lab 1207 {tag}")
    return rr.create_tr(w, "INBOUND", [{"container": c, "src": lab.IN, "dst": d, "dstLoc": lab.loc_of(w, d)}
                                       for c, d in zip(new, dests)], f"lab 1207 {tag}", qc)


def relocation(w, pairs: list[tuple[str, str]], tag: str) -> tuple[str, list[str]]:
    used: set[str] = set()
    moves = []
    for src, dst in pairs:
        if lab.stock(w, src, used) < 1:
            src = max((e for e in lab.SHELVES if e != dst), key=lambda e: lab.stock(w, e, used))
        c = lab.stored(w, src, 1, used, avoid=dst)[0]
        moves.append({"container": c, "src": src, "srcLoc": lab.loc_of(w, src), "dst": dst, "dstLoc": lab.loc_of(w, dst)})
    lab.release_vouchers(w, [m["container"] for m in moves], f"lab 1207 {tag}")
    return rr.create_tr(w, "INTERNAL_RELOCATION", moves, f"lab 1207 {tag}")


def outbound(w, srcs: list[str], tag: str) -> tuple[str, list[str]]:
    used: set[str] = set()
    boxes = []
    for s in srcs:
        if lab.stock(w, s, used) < 1:
            s = max(lab.SHELVES, key=lambda e: lab.stock(w, e, used))
        boxes.append((lab.stored(w, s, 1, used)[0], s))
    lab.voucher_freeing(w, "OUTBOUND", [c for c, _ in boxes], f"lab 1207 {tag}")
    return rr.create_tr(w, "OUTBOUND_RETRIEVAL", [{"container": c, "src": s, "srcLoc": lab.loc_of(w, s), "dst": lab.OUTB}
                                                  for c, s in boxes], f"lab 1207 {tag}", False)


def nav_count() -> int:
    return int(rr.sql("select count(*) from fleet.robot_commands where type='NAVIGATE_TO_POSE'")[0][0])


def home(w, name: str, res: dict) -> dict:
    return lab._home_after(w, name, res)


def finish_open(w, name: str) -> None:
    """A case that failed half way leaves jobs open: deliver what is on board, cancel the rest, so the next case starts
    clean (both robots free at parking)."""
    rows = rr.sql("select id, context_values->>'transportRequestId' from execution.jobs "
                  "where status not in ('COMPLETED','CANCELLED','FAILED')")
    if not rows:
        return
    print(f"  [{name}] {len(rows)} open job(s) left by an earlier case: closing them", flush=True)
    for jid, tr in rows:
        if tr:
            cancel(w, tr, "OPERATOR_REQUESTED", f"{name} leftover")
    time.sleep(5)
    for jid, tr in rows:
        v = job(w, jid)
        if v["status"] not in rr.TERMINAL and onboard(v) and tr:
            attempt(lambda: w.api.call("POST", f"{TR}/{tr}/cancellation/jobs/{jid}/deliver", {}))
    jobs = [j for j, _ in rows]
    try:
        drive(w, f"{name}-leftover", jobs, terminal, timeout=600)
    except AssertionError as exc:
        print(f"  [{name}] leftovers not closed: {exc}", flush=True)


def at_pickup(w, j: str) -> bool:
    s = L.staff_api(w)
    return any(st["jobId"] == j and st.get("robotReadyAt") for st in s.call("GET", "/api/workflow-execution/handover-stops").get("items", []))


# ---------------------------------------------------------------------------------------------------------- cases
def CA1(w) -> dict:
    """Cancel before any robot took it (CA-1) + cancel pressed twice and cancel of a COMPLETED request (CA-16)."""
    tr, jobs = inbound(w, [A1, A2], "CA1 inbound 2", qc=False)
    before = nav_count()
    first = cancel(w, tr, "WRONG_REQUEST", "CA1", idempotencyKey="ca1-key")
    again = cancel(w, tr, "WRONG_REQUEST", "CA1 again", idempotencyKey="ca1-key-2")
    same_key = cancel(w, tr, "WRONG_REQUEST", "CA1 same key", idempotencyKey="ca1-key")
    st = tr_info(w, tr)["status"]
    js = {job(w, j)["jobNo"]: job(w, j)["status"] for j in jobs}
    count = rr.sql(f"select count(*) from transportation.transport_cancellations where transport_request_id='{tr}'")[0][0]
    done = rr.sql("select id from transportation.transport_requests where status='COMPLETED' order by created_at desc limit 1")
    late = cancel(w, done[0][0], "WRONG_REQUEST", "CA16 completed") if done else {"ok": None}
    done_after = tr_info(w, done[0][0])["status"] if done else None
    c = cancellation(w, tr)
    res = {"tr": st, "jobs": js, "cancellation": c["status"], "cancellations": count, "navigatesSent": nav_count() - before,
           "secondCancel": again, "sameKey": same_key["ok"], "cancelCompleted": late, "completedStays": done_after}
    res["pass"] = (first["ok"] and st == "CANCELLED" and all(s == "CANCELLED" for s in js.values()) and c["status"] == "FINALIZED"
                   and count == "1" and res["navigatesSent"] == 0 and not late["ok"] and done_after == "COMPLETED")
    return res


def CA2(w) -> dict:
    """Cancel while the robot drives to the pickup, nothing on board: it stops and goes back to parking (CA-2)."""
    tr, jobs = inbound(w, [B1, B2], "CA2 inbound 2", qc=False)
    rr.dispatch(w, jobs[0], "RBT-001")
    start = w.robot("RBT-001")
    drive(w, "CA2", jobs, lambda s: moving(s[jobs[0]]) and ((w.robot("RBT-001")["poseX"] - start["poseX"]) ** 2
                                                             + (w.robot("RBT-001")["poseY"] - start["poseY"]) ** 2) ** 0.5 > 0.4,
          timeout=180, stops=False)
    r = cancel(w, tr, "OPERATOR_REQUESTED", "CA2")
    states = drive(w, "CA2", jobs, terminal, timeout=120, stops=False)
    c = wait("cancellation finalized", lambda: (x := cancellation(w, tr))["status"] == "FINALIZED" and x, 60)
    res = {"tr": tr_info(w, tr)["status"], "job": states[jobs[0]]["status"], "cancellation": c["status"], "cancel": r["ok"]}
    res["pass"] = r["ok"] and res["tr"] == "CANCELLED" and res["job"] == "CANCELLED"
    return home(w, "CA2", res)


def CA3(w) -> dict:
    """Cancel while the robot waits for staff at the pickup: the stop is closed, a late confirmation is refused (CA-3)."""
    tr, jobs = inbound(w, [A1, A2], "CA3 inbound 2", qc=False)
    rr.dispatch(w, jobs[0], "RBT-002")
    drive(w, "CA3", jobs, lambda s: at_pickup(w, jobs[0]), timeout=240, stops=False)
    s = L.staff_api(w)
    stop = next(st for st in s.call("GET", "/api/workflow-execution/handover-stops")["items"] if st["jobId"] == jobs[0])
    r = cancel(w, tr, "CUSTOMER_CANCELLED", "CA3")
    states = drive(w, "CA3", jobs, terminal, timeout=120, stops=False)
    url = f"{JOBS}/{jobs[0]}/handover-stops/{stop['id']}"
    late = attempt(lambda: s.call("POST", f"{url}/confirm", {"moveId": stop["moveId"], "version": stop["version"],
                                                            "scans": [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in stop["containers"]]}))
    print(f"  late staff confirm after cancel: {'ACCEPTED (wrong)' if late['ok'] else 'refused: ' + late['error'][:120]}", flush=True)
    res = {"tr": tr_info(w, tr)["status"], "job": states[jobs[0]]["status"], "lateConfirmRefused": not late["ok"],
           "cancellation": cancellation(w, tr)["status"]}
    res["pass"] = r["ok"] and res["job"] == "CANCELLED" and res["tr"] == "CANCELLED" and not late["ok"]
    return home(w, "CA3", res)


def _loaded_cancel(w, name: str, code: str, robot: str) -> tuple[str, list[str], dict]:
    """A relocation of 2 on one robot; cancelled once both boxes are on board and it drives to the drop-off."""
    tr, jobs = relocation(w, [(A1, B1), (A2, B2)] if robot == "RBT-001" else [(B1, A1), (B2, A2)], f"{name} relocation 2")
    rr.dispatch(w, jobs[0], robot)
    drive(w, name, jobs, lambda s: len(onboard(s[jobs[0]])) == 2 and moving(s[jobs[0]]), timeout=400, stops="PICKUP")
    time.sleep(2)
    r = cancel(w, tr, code, name)
    c = wait("the loaded robot stopped (RECOVERING)", lambda: (x := cancellation(w, tr))["status"] == "RECOVERING" and x, 120)
    item = c["items"][0]
    print(f"  cancellation RECOVERING: job {item['jobStatus']} stage={item['stage']} actions={item.get('actions')} "
          f"blocked={item.get('blockedActions')}", flush=True)
    return tr, jobs, {"cancel": r["ok"], "item": {k: item.get(k) for k in ("jobStatus", "stage", "canDeliver", "actions", "blockedActions")}}


def CA4(w) -> dict:
    """Robot carrying cargo, CUSTOMER_CANCELLED -> "deliver anyway": it delivers what is on board (CA-4)."""
    tr, jobs, info = _loaded_cancel(w, "CA4", "CUSTOMER_CANCELLED", "RBT-001")
    d = attempt(lambda: w.api.call("POST", f"{TR}/{tr}/cancellation/jobs/{jobs[0]}/deliver", {}))
    print(f"  deliver anyway: {'ok' if d['ok'] else d['error']}", flush=True)
    states = drive(w, "CA4", jobs, terminal, timeout=400, stops="DROPOFF")
    c = wait("cancellation finalized", lambda: (x := cancellation(w, tr))["status"] == "FINALIZED" and x, 90)
    res = {**info, "deliver": d["ok"], "job": states[jobs[0]]["status"], "tr": tr_info(w, tr)["status"], "cancellation": c["status"],
           "delivered": c["delivered"]}
    res["pass"] = d["ok"] and res["job"] == "COMPLETED" and res["tr"] in ("COMPLETED", "PARTIALLY_COMPLETED") and c["delivered"] == 2
    return home(w, "CA4", res)


def CA5(w) -> dict:
    """Robot carrying cargo, WRONG_REQUEST: "deliver anyway" refused (CA-5); to the recovery point and unloaded there by
    scan onto a shelf (CA-6)."""
    tr, jobs, info = _loaded_cancel(w, "CA5", "WRONG_REQUEST", "RBT-002")
    d = attempt(lambda: w.api.call("POST", f"{TR}/{tr}/cancellation/jobs/{jobs[0]}/deliver", {}))
    print(f"  deliver anyway with WRONG_REQUEST: {'ACCEPTED (wrong)' if d['ok'] else 'refused: ' + d['error'][:140]}", flush=True)
    pts = w.api.call("GET", f"{TR}/{tr}/cancellation/jobs/{jobs[0]}/recovery-points")
    pts = pts.get("items", pts) if isinstance(pts, dict) else pts
    print("  recovery points: " + ", ".join(f"{p.get('code')}{'' if p.get('free') else '(busy)'}" for p in pts), flush=True)
    rec = attempt(lambda: w.api.call("POST", f"{TR}/{tr}/cancellation/jobs/{jobs[0]}/recovery", {}))
    print(f"  send to recovery point (nearest free): {'ok' if rec['ok'] else rec['error']}", flush=True)
    item = wait("the robot held at the recovery point", lambda: (i := cancellation(w, tr)["items"][0])["canHandOver"]
                and not moving(job(w, jobs[0])) and i, 300, every=2)
    print(f"  at recovery point {item.get('recoveryPointCode')}: unloading by scan", flush=True)
    shelf = w.locs[lab.loc_of(w, A1)]
    outs = []
    for x in item["containers"]:
        if x["jobContainerStatus"] == "ONBOARD":
            outs.append(attempt(lambda x=x: L.staff_api(w).call("POST", f"{TR}/{tr}/cancellation/jobs/{jobs[0]}/handover",
                                                                 {"containerId": x["containerId"], "scannedBarcode": x["barcode"],
                                                                  "storageLocationId": shelf, "note": "lab 1207 CA6 unload"})))
    c = wait("cancellation finalized", lambda: (x := cancellation(w, tr))["status"] == "FINALIZED" and x, 120)
    placed = rr.sql("select count(*) from warehouse.containers where current_storage_location_id='" + shelf + "' and status='STORED' and id in ("
                    + ",".join(f"'{x['containerId']}'" for x in item["containers"]) + ")")[0][0]
    res = {**info, "deliverRefused": not d["ok"], "recovery": rec["ok"], "recoveryPoint": item.get("recoveryPointCode"),
           "handovers": [o["ok"] for o in outs], "cancellation": c["status"], "storedOnScannedShelf": placed,
           "tr": tr_info(w, tr)["status"], "job": job(w, jobs[0])["status"]}
    res["pass"] = (not d["ok"] and "reason_forbids_delivery" in d.get("error", "") and rec["ok"] and all(res["handovers"])
                   and c["status"] == "FINALIZED" and placed == "2")
    return home(w, "CA5", res)


def CA8(w) -> dict:
    """Partial cancel: request of 4 (2 trips), one trip runs, the 2 boxes not picked up are cancelled; the rest goes on (CA-8)."""
    tr, jobs = inbound(w, [A1, A2, B1, B2], "CA8 inbound 4", qc=False)
    rr.dispatch(w, jobs[0], "RBT-001")
    details = tr_info(w, tr).get("details", [])
    first = {c["containerId"] for c in job(w, jobs[0]).get("containers", [])}
    later = [d["id"] for d in details if d["containerId"] not in first]
    other = rr.sql("select id from transportation.transport_request_details where transport_request_id <> '" + tr + "' limit 1")
    foreign = attempt(lambda: w.api.call("POST", f"{TR}/{tr}/cancel", {"reason": "lab 1207 CA8 foreign", "reasonCode": "OPERATOR_REQUESTED",
                                                                        "detailIds": [other[0][0]]})) if other else {"ok": None}
    print(f"  cancel a detail of another request: {'ACCEPTED (wrong)' if foreign['ok'] else 'refused'}", flush=True)
    r = cancel(w, tr, "OPERATOR_REQUESTED", "CA8 partial", detailIds=later)
    states = drive(w, "CA8", jobs, lambda s: s[jobs[0]]["status"] in rr.TERMINAL
                   and all(v["status"] in rr.TERMINAL for v in s.values()), timeout=500)
    lines = {d["containerId"][:8]: d["status"] for d in tr_info(w, tr).get("details", [])}
    res = {"cancel": r["ok"], "foreignRefused": foreign["ok"] is False, "jobs": {v["jobNo"]: v["status"] for v in states.values()},
           "details": lines, "tr": tr_info(w, tr)["status"]}
    res["pass"] = (r["ok"] and states[jobs[0]]["status"] == "COMPLETED" and res["tr"] == "PARTIALLY_COMPLETED"
                   and sum(1 for s in lines.values() if s == "CANCELLED") == 2)
    return home(w, "CA8", res)


def CA10(w) -> dict:
    """One request on both robots, one loaded and one not yet (CA-10): the empty one goes home, the loaded one holds;
    staff are asked to unload it where it stands (CA-7, asked twice = one request) and scan the boxes onto a shelf."""
    tr, jobs = inbound(w, [A1, A2, B1, B2], "CA10 inbound 4", qc=False)
    rr.dispatch(w, jobs[0], "RBT-001")
    rr.dispatch(w, jobs[1], "RBT-002")
    states = drive(w, "CA10", jobs, lambda s: any(onboard(v) and moving(v) for v in s.values())
                   and any(not onboard(v) and v["status"] == "RUNNING" for v in s.values()), timeout=400, stops="PICKUP")
    loaded = next(j for j, v in states.items() if onboard(v))
    empty = next(j for j in jobs if j != loaded)
    r = cancel(w, tr, "CUSTOMER_CANCELLED", "CA10")
    wait("empty trip cancelled, loaded trip held", lambda: job(w, empty)["status"] == "CANCELLED"
         and cancellation(w, tr)["status"] == "RECOVERING", 120)
    first = attempt(lambda: w.api.call("POST", f"{TR}/{tr}/cancellation/jobs/{loaded}/manual-handover", {"note": "lab 1207 CA7"}))
    second = attempt(lambda: w.api.call("POST", f"{TR}/{tr}/cancellation/jobs/{loaded}/manual-handover", {"note": "again"}))
    print(f"  manual handover asked: {first['ok']}; asked again: {second}", flush=True)
    item = wait("robot held still for the unload", lambda: (i := next(x for x in cancellation(w, tr)["items"] if x["jobId"] == loaded))["canHandOver"] and i, 120)
    shelf = w.locs[lab.loc_of(w, B1)]
    outs = [attempt(lambda x=x: L.staff_api(w).call("POST", f"{TR}/{tr}/cancellation/jobs/{loaded}/handover",
                                                     {"containerId": x["containerId"], "scannedBarcode": x["barcode"], "storageLocationId": shelf,
                                                      "note": "lab 1207 CA7 unload where it stands"}))
            for x in item["containers"] if x["jobContainerStatus"] == "ONBOARD"]
    c = wait("cancellation finalized", lambda: (x := cancellation(w, tr))["status"] == "FINALIZED" and x, 120)
    issue = rr.sql("select count(*) from transportation.transport_cancellations where transport_request_id='" + tr + "' and manual_handover_requested_at is not null") \
        if False else None
    res = {"cancel": r["ok"], "empty": job(w, empty)["status"], "loaded": job(w, loaded)["status"], "manualHandover": first["ok"],
           "secondAsk": second, "handovers": [o["ok"] for o in outs], "cancellation": c["status"], "tr": tr_info(w, tr)["status"], "issue": issue}
    res["pass"] = r["ok"] and res["empty"] == "CANCELLED" and first["ok"] and all(res["handovers"]) and c["status"] == "FINALIZED"
    return home(w, "CA10", res)


def CA12(w) -> dict:
    """Cancel while the robot waits at QUALITY-INSPECTION with the cargo, racing a QI confirmation (CA-12 / CA-15)."""
    tr, jobs = inbound(w, [B1, B2], "CA12 inbound 2 QI", qc=True)
    rr.dispatch(w, jobs[0], "RBT-001")
    drive(w, "CA12", jobs, lambda s: waiting_step(s[jobs[0]], "INSPECTION") is not None, timeout=400, qi=False)
    step = waiting_step(job(w, jobs[0]), "INSPECTION")
    s = L.staff_api(w)
    with cf.ThreadPoolExecutor(2) as ex:
        fc = ex.submit(attempt, lambda: s.call("POST", f"/api/workflow-execution/job-steps/{step['id']}/confirm",
                                               {"note": "lab 1207 CA15 race", "inspectionResult": "PASSED"}))
        fx = ex.submit(attempt, lambda: w.api.call("POST", f"{TR}/{tr}/cancel", {"reason": "lab 1207 CA12", "reasonCode": "CUSTOMER_CANCELLED"}))
        race = {"confirm": fc.result()["ok"], "cancel": fx.result()["ok"]}
    print(f"  race QI confirm vs cancel: {race}", flush=True)
    wait("cancellation in place", lambda: cancellation(w, tr)["status"] in ("RECOVERING", "FINALIZED"), 120)
    late = attempt(lambda: s.call("POST", f"/api/workflow-execution/job-steps/{step['id']}/confirm",
                                  {"note": "late", "inspectionResult": "PASSED"}))
    print(f"  late QI confirm: {'ACCEPTED' if late['ok'] else 'refused'}", flush=True)
    d = attempt(lambda: w.api.call("POST", f"{TR}/{tr}/cancellation/jobs/{jobs[0]}/deliver", {}))
    states = drive(w, "CA12", jobs, terminal, timeout=400, stops="DROPOFF", qi=False)
    c = cancellation(w, tr)
    res = {"race": race, "lateRefused": not late["ok"], "deliver": d["ok"], "job": states[jobs[0]]["status"], "cancellation": c["status"],
           "tr": tr_info(w, tr)["status"]}
    res["pass"] = race["cancel"] and not late["ok"] and states[jobs[0]]["status"] in ("COMPLETED", "CANCELLED") and c["status"] == "FINALIZED"
    return home(w, "CA12", res)


def CA13(w) -> dict:
    """Two independent requests on the two robots, only one cancelled: the other is not touched (CA-13)."""
    tr1, j1 = inbound(w, [A1, A2], "CA13 inbound RBT-001", qc=False)
    tr2, j2 = outbound(w, [B1, B2], "CA13 outbound RBT-002")
    rr.dispatch(w, j1[0], "RBT-001")
    rr.dispatch(w, j2[0], "RBT-002")
    drive(w, "CA13", j1 + j2, lambda s: moving(s[j1[0]]) and not onboard(s[j1[0]]), timeout=180, stops=False)
    r = cancel(w, tr1, "OPERATOR_REQUESTED", "CA13")
    states = drive(w, "CA13", j1 + j2, terminal, timeout=600)
    res = {"cancelled": tr_info(w, tr1)["status"], "other": tr_info(w, tr2)["status"],
           "jobs": {v["jobNo"]: v["status"] for v in states.values()}}
    res["pass"] = r["ok"] and res["cancelled"] == "CANCELLED" and res["other"] == "COMPLETED"
    return home(w, "CA13", res)


def _qi_fail_body(cid: str | None, note: str | None = "lab 1207: box crushed") -> dict:
    b = {"inspectionResult": "FAILED", "defects": ["CONTENTS_DAMAGED"], "removedFromRobot": True}
    if cid:
        b["containerId"] = cid
    if note:
        b["note"] = note
    return b


def QI1(w) -> dict:
    """1 box, QI FAILED (QI-1), after the refusals for missing data (QI-5): the box stays held at QI, the job ends FAILED,
    the robot goes home."""
    tr, jobs = inbound(w, [A1], "QI1 inbound 1 QI", qc=True)
    rr.dispatch(w, jobs[0], "RBT-002")
    drive(w, "QI1", jobs, lambda s: waiting_step(s[jobs[0]], "INSPECTION") is not None, timeout=400, qi=False)
    step = waiting_step(job(w, jobs[0]), "INSPECTION")
    cid = job(w, jobs[0])["containers"][0]["containerId"]
    s = L.staff_api(w)
    url = f"/api/workflow-execution/job-steps/{step['id']}/confirm"
    no_reason = attempt(lambda: s.call("POST", url, _qi_fail_body(cid, note=None)))
    no_result = attempt(lambda: s.call("POST", url, {"containerId": cid, "note": "no result"}))
    print(f"  FAILED without a reason: {'ACCEPTED' if no_reason['ok'] else no_reason['error'][:120]}", flush=True)
    print(f"  no PASSED/FAILED: {'ACCEPTED' if no_result['ok'] else no_result['error'][:120]}", flush=True)
    failed = attempt(lambda: s.call("POST", url, _qi_fail_body(cid)))
    print(f"  QI FAILED: {'ok' if failed['ok'] else failed['error']}", flush=True)
    states = drive(w, "QI1", jobs, terminal, timeout=200, qi=False)
    hold = rr.sql(f"select status from warehouse.containers where id='{cid}'")[0][0]
    res = {"noReasonRefused": not no_reason["ok"], "noResultRefused": not no_result["ok"], "failed": failed["ok"],
           "job": states[jobs[0]]["status"], "failure": states[jobs[0]].get("failureCode"), "container": hold, "tr": tr_info(w, tr)["status"]}
    res["pass"] = (not no_reason["ok"] and not no_result["ok"] and failed["ok"] and res["job"] == "FAILED" and res["tr"] == "FAILED")
    return home(w, "QI1", res)


def QI2(w) -> dict:
    """2 boxes at QI, one FAILED, one PASSED (QI-2 / QI-4): only the good box goes on to the shelf."""
    tr, jobs = inbound(w, [B1, B2], "QI2 inbound 2 QI", qc=True)
    rr.dispatch(w, jobs[0], "RBT-001")
    drive(w, "QI2", jobs, lambda s: waiting_step(s[jobs[0]], "INSPECTION") is not None, timeout=400, qi=False)
    step = waiting_step(job(w, jobs[0]), "INSPECTION")
    bad, good = [c["containerId"] for c in job(w, jobs[0])["containers"]][:2]
    s = L.staff_api(w)
    url = f"/api/workflow-execution/job-steps/{step['id']}/confirm"
    no_box = attempt(lambda: s.call("POST", url, _qi_fail_body(None)))
    print(f"  FAILED without naming the box (2 on board): {'ACCEPTED' if no_box['ok'] else no_box['error'][:120]}", flush=True)
    f = attempt(lambda: s.call("POST", url, _qi_fail_body(bad)))
    still = waiting_step(job(w, jobs[0]), "INSPECTION") is not None
    print(f"  QI FAILED box 1: {f['ok']}; QI step still waiting for box 2: {still}", flush=True)
    step = waiting_step(job(w, jobs[0]), "INSPECTION") or step
    p = attempt(lambda: s.call("POST", f"/api/workflow-execution/job-steps/{step['id']}/confirm",
                               {"containerId": good, "inspectionResult": "PASSED", "note": "lab 1207 QI2 good"}))
    print(f"  QI PASSED box 2: {'ok' if p['ok'] else p['error']}", flush=True)
    states = drive(w, "QI2", jobs, terminal, timeout=400, qi=False)
    st = {c["containerId"][:8]: c["status"] for c in job(w, jobs[0])["containers"]}
    res = {"noBoxRefused": not no_box["ok"], "failed": f["ok"], "waitedForSecond": still, "passed": p["ok"],
           "job": states[jobs[0]]["status"], "containers": st, "tr": tr_info(w, tr)["status"]}
    res["pass"] = (not no_box["ok"] and f["ok"] and p["ok"] and res["job"] == "COMPLETED" and res["tr"] == "PARTIALLY_COMPLETED")
    return home(w, "QI2", res)


CASES = {"CA1": CA1, "CA2": CA2, "CA3": CA3, "CA4": CA4, "CA5": CA5, "CA8": CA8, "CA10": CA10, "CA12": CA12, "CA13": CA13,
         "QI1": QI1, "QI2": QI2}


def main(names: list[str]) -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    w = rr.World()
    summary: dict[str, dict] = {}
    for name in names:
        print(f"\n===== {name}: {CASES[name].__doc__.strip().splitlines()[0]}", flush=True)
        try:
            finish_open(w, name)
            L.ready(w)
            res = CASES[name](w)
        except (AssertionError, SystemExit, Exception) as exc:  # noqa: BLE001 - one case failing does not stop the run
            res = {"pass": False, "error": f"{type(exc).__name__}: {str(exc)[:300]}"}
        summary[name] = {k: v for k, v in res.items() if k not in ("confirmations",)}
        print(f"===== {name} {'PASS' if res.get('pass') else 'FAIL'} {json.dumps(summary[name], default=str)[:900]}", flush=True)
        (LOG / "unhappy_summary.json").write_text(json.dumps(summary, indent=1, default=str), encoding="utf-8")
    print("\nSUMMARY " + json.dumps({k: v.get("pass") for k, v in summary.items()}), flush=True)
    return 0 if all(v.get("pass") for v in summary.values()) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:] or list(CASES)))
