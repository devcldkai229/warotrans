"""Lab 2026-12-04 on the two REAL robots, MAP-ONE-V032 (dev Host :5090, profile RealRobot): the happy cases H1-H7 of
real_v030_lab.py, run as on the floor.

  * Transport Requests are created through the Host API (system -> robot), INBOUND with a receipt voucher (phieu nhap),
    OUTBOUND with an issue voucher (phieu xuat).
  * INBOUND takes boxes from the CREATED stock (boxes with contents, in no active request). Boxes held by another open
    voucher are freed for it (DRAFT cancelled, CONFIRMED closed short); only when the stock runs out are boxes made.
  * Person steps are confirmed by the STAFF account, the way the phone does it: handover stop claim -> begin -> confirm
    with every box scanned; the quality inspection step confirmed PASSED. When both robots wait at once the two are
    confirmed together from two threads (held up to WARO_CONFIRM_TOGETHER_S for the other robot to wait too).
  * Before each case both robots must be online, LOCALIZED, with no fault, and standing at parking.

    python tools/traffic_e2e/real_lab_1204.py H1 H2 H3 H4 H5 H6 H7 [--rounds 2]
"""

from __future__ import annotations

import os
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import harness  # noqa: E402
import real_two_robot_run as rr  # noqa: E402

_staff: dict[str, harness.Api] = {}


def staff_api(w: rr.World) -> harness.Api:
    if "s" not in _staff:
        _staff["s"] = harness.role_api(w.api, "staff")
    return _staff["s"]


def _container_ids(j: dict, t: dict, step: dict) -> str | None:
    return (step.get("resolvedInputs") or {}).get("containerId") or t.get("containerId")


def staff_confirm(w: rr.World, jobs: list[str], log: list) -> dict[str, dict]:
    """Every person step waiting now, confirmed by staff as on the phone; steps of both robots at once in parallel."""
    s = staff_api(w)
    states = {j: w.api.call("GET", f"/api/workflow-execution/jobs/{j}") for j in jobs}
    todo: list[tuple] = []
    stop_jobs: set[str] = set()
    for st in s.call("GET", "/api/workflow-execution/handover-stops").get("items", []):
        if st["jobId"] in states and st.get("robotReadyAt"):
            todo.append(("stop", states[st["jobId"]], st))
            stop_jobs.add(st["jobId"])
    for job, j in states.items():
        for t in j["tasks"]:
            for step in t["steps"]:
                if step["status"] != "WAITING" or step.get("stepType") != "HUMAN_INTERACTION":
                    continue
                if step.get("operationCode") == "INSPECTION_CONFIRM" or "INSPECTION" in str(step.get("stepKey")):
                    todo.append(("insp", j, (t, step)))

    def one(item):
        kind, j, payload = item
        try:
            if kind == "stop":
                st = payload
                url = f"/api/workflow-execution/jobs/{st['jobId']}/handover-stops/{st['id']}"
                ver = st["version"]
                for action in ("claim", "begin"):
                    allowed = {a["action"]: a["allowed"] for a in st.get("availableActions", [])}
                    if allowed.get(action.upper()):
                        st = s.call("POST", f"{url}/{action}", {"moveId": st["moveId"], "version": ver})
                        ver = st["version"]
                s.call("POST", f"{url}/confirm", {"moveId": st["moveId"], "version": ver,
                                                  "scans": [{"containerId": c["containerId"], "barcode": c["barcode"]}
                                                            for c in st["containers"]]})
                what = f"{st.get('kind') or st.get('operation') or 'handover'} {len(st['containers'])} box(es) at {st.get('endpointCode') or ''}"
            else:
                t, step = payload
                cid = _container_ids(j, t, step)
                body = {"containerId": cid, "note": "lab 2026-12-04 QI", "inspectionResult": "PASSED"}
                s.call("POST", f"/api/workflow-execution/job-steps/{step['id']}/confirm", body)
                what = f"quality inspection PASSED {(cid or 'all')[:8]}"
            return item, what, None
        except Exception as exc:  # noqa: BLE001 - a stop another thread already moved on is not a failure
            return item, kind, str(exc)[:200]

    if todo:
        robots = {rr.robot_code(w, j.get("assignedRobotId")) for _, j, _ in todo}
        together = len(robots) > 1
        results: list = []
        threads = [threading.Thread(target=lambda it=it: results.append(one(it))) for it in todo]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        for (kind, j, _), what, err in results:
            who = rr.robot_code(w, j.get("assignedRobotId"))
            log.append({"t": round(time.time(), 1), "job": j["jobNo"], "robot": who, "what": what, "together": together, "error": err})
            print(f"  {'STAFF confirmed' if not err else 'confirm refused'} {j['jobNo']} [{who}] {what}"
                  f"{'  (SIMULTANEOUS with the other robot)' if together else ''}{'  ' + err if err else ''}", flush=True)
    return states


# Installed before real_v030_lab is imported: it wraps rr.confirm_waiting with the "wait for the other robot" hold.
rr.confirm_waiting = staff_confirm
import real_v030_lab as lab  # noqa: E402


def stock_boxes(w: rr.World, n: int, tag: str) -> list[str]:
    """n CREATED boxes with contents in no active request: free ones first, then ones another open voucher holds (the
    caller frees that voucher); only what is still missing is made."""
    rows = rr.sql(
        "select c.id, exists(select 1 from warehouse.stock_voucher_lines l join warehouse.stock_vouchers v on v.id=l.stock_voucher_id "
        "where l.container_id=c.id and l.closed_short_at is null and v.status in ('DRAFT','CONFIRMED')) as held "
        "from warehouse.containers c where c.status='CREATED' and c.contents_quantity is not null "
        "and not exists(select 1 from transportation.transport_request_details d where d.container_id=c.id "
        "and d.status in ('PENDING','QUEUED','IN_PROGRESS','CANCEL_PENDING_RECOVERY')) "
        "and not exists(select 1 from transportation.stock_postings p where p.container_id=c.id and p.posted_at is null) "
        "order by held, c.barcode")
    got = [c for c, _ in rows][:n]
    held = sum(1 for c, h in rows[:n] if h == "t")
    if held:
        print(f"  >> {held} of the boxes are on another open voucher: it gives them up", flush=True)
    if len(got) < n:
        print(f"  >> CREATED stock has {len(got)} box(es), {n} needed: making {n - len(got)}", flush=True)
        got += rr.new_containers(w, n - len(got), tag)
    codes = [b for b, in rr.sql("select barcode from warehouse.containers where id in (" + ",".join(f"'{c}'" for c in got) + ") order by barcode")]
    print(f"  >> boxes {', '.join(codes)}", flush=True)
    return got


lab.new_containers = stock_boxes
HOMES = {"RBT-001": "EP-PARKING-A", "RBT-002": "EP-PARKING-B"}


def ready(w: rr.World) -> None:
    """Both robots online, LOCALIZED, no fault, not held, at parking (within 0.5 m of either parking point)."""
    deadline = time.time() + 180
    while True:
        bad = []
        for code in ("RBT-001", "RBT-002"):
            r = w.robot(code)
            home = lab._home_dist(w, r)
            if not r.get("isOnline") or r.get("localizationStatus") != "LOCALIZED" or r.get("errorCode") or r.get("motionHeld") \
                    or r.get("status") not in ("AVAILABLE", "IDLE") or home > 0.5:
                bad.append(f"{code} online={r.get('isOnline')} {r.get('localizationStatus')} {r.get('status')} "
                           f"err={r.get('errorCode')} held={r.get('motionHeld')} {home:.2f} m from parking")
        if not bad:
            return
        if time.time() > deadline:
            raise SystemExit("robots not ready: " + "; ".join(bad))
        time.sleep(3)


def main(argv: list[str]) -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    rounds = 1
    if "--rounds" in argv:
        i = argv.index("--rounds")
        rounds = int(argv[i + 1])
        argv = argv[:i] + argv[i + 2:]
    names = argv or ["H1", "H2", "H3", "H4", "H5", "H6", "H7"]
    w = rr.World()
    assert w.map_id == rr.sql("select id from navigation.map_versions where code='MAP-ONE-V032'")[0][0], "published map is not V032"
    summary: dict[str, dict] = {}
    for k in range(1, rounds + 1):
        for name in names:
            key = f"{name}#{k}"
            print(f"\n===== {key}: {lab.CASES[name].__doc__ or ''}".rstrip(), flush=True)
            ready(w)
            try:
                res = lab.CASES[name](w)
            except AssertionError as exc:  # set-up refused (no stock, API said no): this case fails, the run goes on
                print(f"  >> {key} could not start: {exc}", flush=True)
                res = {"pass": False, "error": str(exc)[:300]}
            summary[key] = {f: res.get(f) for f in ("pass", "seconds", "minBodyGapM", "safetyStop", "parallelPct", "backHomeS")}
            conf = res.get("confirmations", [])
            summary[key]["staffConfirms"] = len(conf)
            summary[key]["simultaneousConfirms"] = sum(1 for c in conf if c.get("together"))
            summary[key]["refusedConfirms"] = sum(1 for c in conf if c.get("error"))
            summary[key]["jobs"] = {j: (v["robot"], v["status"], v.get("failure")) for j, v in (res.get("jobs") or {}).items()}
            print(f"===== {key} {'PASS' if res.get('pass') else 'FAIL'} {summary[key]}", flush=True)
            if not res.get("pass") and (res.get("safetyStop") or os.environ.get("WARO_LAB_CONTINUE") != "1"):
                print("===== stop here", flush=True)
                break
        else:
            continue
        break
    rr.OUT.mkdir(parents=True, exist_ok=True)
    (rr.OUT / "lab_1204_summary.json").write_text(lab.json.dumps(summary, indent=1, default=str), encoding="utf-8")
    print("\nSUMMARY", lab.json.dumps(summary, indent=1, default=str), "\nartifacts:", rr.OUT, flush=True)
    return 0 if all(v["pass"] for v in summary.values()) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
