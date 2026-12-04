"""Payload recovery on the two REAL robots, MAP-ONE-V030: the failed robot CANNOT drive any more (lab 2026-11-29).

One INTERNAL_RELOCATION request of 7 boxes -> trips 3 + 3 + 1. Trip 1 on RBT-002, trip 2 on RBT-001, the 1-box trip waits
for the next free robot. RBT-002 fails half way to its drop-off with its 3 boxes (held: it cannot move). Staff take the
boxes off, carry the robot to the parking place picked beforehand, and the system localizes it there: RBT-001, which may
have waited behind it, drives on. RBT-001 finishes its own trip and the 1-box trip, then takes the 3 boxes from staff
at a rescue point and delivers them on the SAME Job (no new request).

Each person step is a GATE (see real_pr_common.gate): done on the web, or <GO_DIR>/pr_go_<GATE> = done through the API.

    WARO_REAL_MAP=MAP-ONE-V030 python tools/traffic_e2e/real_pr_carry_v030.py [CARRY_TO=EP-PARKING-B] [KIND=REL|IN|OUT]
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from real_pr_common import FAILED, RESCUER, WEB, barcode, gate, names, say  # noqa: E402
from real_recovery_run import FLEET, JOBS, TR, Run, _advance, active_jobs_of, delivered, job_get, moving_to, onboard, rec_get, ref  # noqa: E402
from real_two_robot_run import TERMINAL, World, _pick, create_tr, dispatch, robot_code, sql  # noqa: E402
from real_v027_run import shelves  # noqa: E402


def _moves(w: World, kind: str, used: set) -> tuple[str, list[dict]]:
    """7 boxes (trips 3 + 3 + 1) for REL (shelf to shelf), IN (INBOUND, receipt voucher) or OUT (OUTBOUND, issue voucher).
    IN / OUT vouchers free boxes held by older open vouchers first (real_v030_lab)."""
    from real_v030_lab import new_containers, release_vouchers, stored, voucher_freeing  # noqa: PLC0415
    S = shelves(w)
    if kind == "IN":
        dst = ["B-1"] * 3 + ["B-2"] * 3 + ["A-2"]
        new = new_containers(w, len(dst), "PR-CARRY-IN")
        voucher_freeing(w, "INBOUND", new, "lab V030 PR-CARRY-IN")
        return "INBOUND", [{"container": c, "src": "EP-INBOUND", "dst": f"EP-SHELF-{d}", "dstLoc": S[d]} for c, d in zip(new, dst)]
    if kind == "OUT":
        src = ["B-1"] * 3 + ["B-2"] * 3 + ["A-2"]
        boxes = [(stored(w, f"EP-SHELF-{s}", 1, used)[0], s) for s in src]
        voucher_freeing(w, "OUTBOUND", [c for c, _ in boxes], "lab V030 PR-CARRY-OUT")
        return "OUTBOUND_RETRIEVAL", [{"container": c, "src": f"EP-SHELF-{s}", "srcLoc": S[s], "dst": "EP-OUTBOUND"} for c, s in boxes]
    # Sources by stock (lab V032 2026-12-02: A-1 had 1 box left; B-1 13, A-2 8): the two robots cross between the rooms.
    pairs = [("B-1", "A-1")] * 3 + [("A-2", "B-2")] * 3 + [("B-1", "A-2")]
    moves = [{"container": stored(w, f"EP-SHELF-{s}", 1, used)[0], "src": f"EP-SHELF-{s}", "srcLoc": S[s], "dst": f"EP-SHELF-{d}", "dstLoc": S[d]}
             for s, d in pairs]
    release_vouchers(w, [m["container"] for m in moves], "lab V030 PR-CARRY-REL")
    return "INTERNAL_RELOCATION", moves


def main(carry_to: str, kind: str = "REL") -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    w = World()
    used: set = set()
    workflow, moves = _moves(w, kind, used)
    before = int(sql("select count(*) from transportation.transport_requests")[0][0])
    tr, jobs = create_tr(w, workflow, moves, f"lab V030 payload recovery PR-CARRY-{kind} (robot cannot drive)")
    info = {j: job_get(w, j) for j in jobs}
    has = lambda c: next(j for j, v in info.items() if any(x["containerId"] == c for x in v["containers"]))  # noqa: E731
    j2, j1 = has(moves[0]["container"]), has(moves[3]["container"])
    rest = [j for j in jobs if j not in (j2, j1)]
    for j, v in info.items():
        who = FAILED if j == j2 else RESCUER if j == j1 else "next free robot (RBT-001)"
        legs = [f"{barcode(c['containerId'])} {next(m for m in moves if m['container'] == c['containerId'])['srcLoc']}->"
                f"{next(m for m in moves if m['container'] == c['containerId'])['dstLoc']}" for c in v["containers"]]
        print(f"  >> TRIP {v['jobNo']} ({len(v['containers'])} box) -> {who}: " + "; ".join(legs), flush=True)
    dispatch(w, j2, FAILED)
    dispatch(w, j1, RESCUER)
    for j in rest:
        w.api.call("POST", f"{JOBS}/{j}/enqueue", {})
    jn = info[j2]["jobNo"]
    print(f"  >> web: {WEB}/monitor/jobs/{j2}  (job {jn} of {FAILED})", flush=True)
    nm = names(w)
    carry_ep = w.eps[carry_to][0]

    run = Run(w, "PR-CARRY", jobs)
    run.hold.add(j2)
    res: dict = {"tr": tr, "job": jn, "carriedTo": carry_to}
    start: dict = {}
    try:
        # 1) RBT-002 loads its 3 boxes, drives off; half way (0.6 m from its last pickup) it breaks down
        def half_way(_w, j) -> bool:
            if not (moving_to(j) and len(onboard(j)) == len(j["containers"]) and not delivered(j)):
                return False
            r = w.robot(FAILED)
            x0, y0 = start.setdefault("p", (r["poseX"], r["poseY"]))
            return math.hypot(r["poseX"] - x0, r["poseY"] - y0) >= 0.6
        run.until(lambda s: _advance(w, s[j2], half_way) or (s[j2]["status"] == "RUNNING" and half_way(w, s[j2]) and s[j2]), 1500,
                  f"{FAILED} half way with all its boxes")
        w.api.call("POST", f"{FLEET}/{w.robots[FAILED]}/commands/stop", {"reason": "lab PR-CARRY: drive fault, robot cannot move"},
                   ok=(200, 202, 409))
        w.api.call("POST", f"{JOBS}/{j2}/pause", {"reason": "lab PR-CARRY: RBT-002 cannot move any more (fault injected)"})
        run.until(lambda s: s[j2]["status"] == "PAUSED", 60, "the job paused")
        r2 = w.robot(FAILED)
        boxes = [barcode(c["containerId"]) for c in onboard(job_get(w, j2))]
        res["onboardAtFault"] = boxes
        say(f"FAULT: {FAILED} cannot move, held at ({r2['poseX']:.2f}, {r2['poseY']:.2f}) with {boxes}; job {jn} PAUSED")

        gate(run, "REQUEST", f"Nhan vien bam 'Request payload recovery' tren job {jn}",
             lambda: job_get(w, j2)["status"] == "RECOVERY_REQUIRED",
             lambda: w.api.call("POST", f"{JOBS}/{j2}/recovery/request", {"reason": "lab PR-CARRY: robot cannot move with cargo"}))
        run.until(lambda s: s[j2]["status"] == "RECOVERY_REQUIRED", 60, "the case to open")
        r = rec_get(w, j2)
        say(f"case open: phase={r['phase']} last seen=({r['fault']['x']:.2f}, {r['fault']['y']:.2f}) boxes={[c['barcode'] for c in r['containers']]}")

        gate(run, "ASSESS", "Ky thuat vien danh gia: MANUAL_RECOVERY_REQUIRED (robot khong tu chay duoc)",
             lambda: rec_get(w, j2).get("assessment") is not None,
             lambda: w.api.call("POST", f"{JOBS}/{j2}/recovery/assessment",
                                {**ref(rec_get(w, j2)), "result": "MANUAL_RECOVERY_REQUIRED",
                                 "checklist": [{"item": "Motor and driver stop safely", "ok": False}], "note": "lab: drive fault"}))
        def do_unload():
            x = rec_get(w, j2)
            if not x.get("claimedBy"):
                x = w.api.call("POST", f"{JOBS}/{j2}/recovery/claim", ref(x))["recovery"]
            scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in x["containers"]]
            w.api.call("POST", f"{JOBS}/{j2}/recovery/unload-confirm",
                       {**ref(x), "scans": scans, "holder": "STAFF", "note": "lab: staff took the boxes off"})
        gate(run, "UNLOAD", f"Nhan vien nhan case (Claim), do {len(boxes)} thung khoi {FAILED} va quet tung ma (giu tren tay)",
             lambda: all(c["holderType"] != "ROBOT" for c in rec_get(w, j2)["containers"]), do_unload)

        gate(run, "CARRY", f"Nhan vien be {FAILED} toi {carry_to} (da chon truoc), roi bam 'Robot carried here': he thong tu localize",
             lambda: rec_get(w, j2).get("sourceEndpointId") == carry_ep,
             lambda: w.api.call("POST", f"{JOBS}/{j2}/recovery/source-carried",
                                {**ref(rec_get(w, j2)), "endpointId": carry_ep, "note": "lab: carried by hand"}))
        time.sleep(4)
        r2 = w.robot(FAILED)
        e = w.eps[carry_to]
        res["afterCarry"] = {"pose": (round(r2["poseX"], 2), round(r2["poseY"], 2)), "offM": round(math.hypot(r2["poseX"] - e[1], r2["poseY"] - e[2]), 3),
                             "localization": r2.get("localizationStatus")}
        say(f"{FAILED} localized at {carry_to}: {res['afterCarry']}")

        run.until(lambda s: not [j for j in jobs if j != j2 and s[j]["status"] not in TERMINAL] and not active_jobs_of(w, RESCUER),
                  2400, f"{RESCUER} to finish its own trips")
        say(f"{RESCUER} finished its own trip and the 1-box trip: "
            f"{[(v['jobNo'], v['status'], robot_code(w, v.get('assignedRobotId'))) for k, v in run.states.items() if k != j2]}")

        targets = w.api.call("GET", f"{JOBS}/{j2}/recovery/endpoint-candidates?for=TARGET")["items"]
        say("rescue points: " + ", ".join(f"{p['code']}({p['pathMeters']}m{', ' + p['unsuitable'] if p['unsuitable'] else ''})" for p in targets))
        target = next(p for p in targets if p["unsuitable"] is None)

        def do_assign():
            x = rec_get(w, j2)
            if not x.get("claimedBy"):
                x = w.api.call("POST", f"{JOBS}/{j2}/recovery/claim", ref(x))["recovery"]
            w.api.call("POST", f"{JOBS}/{j2}/recovery/assign", {**ref(x), "robotId": w.robots[RESCUER], "endpointId": target["endpointId"]})
        gate(run, "ASSIGN", f"Nhan vien gui {RESCUER} toi {target['code']} de nhan {len(boxes)} thung tu tay nhan vien",
             lambda: rec_get(w, j2).get("toRobotId") is not None, do_assign)
        r = rec_get(w, j2)
        tgt = nm.get(r.get("recoveryEndpointId"), target["code"])
        res["rescuePoint"] = tgt
        run.until(lambda s: rec_get(w, j2)["robotArrived"], 600, f"{RESCUER} at {tgt}")
        say(f"{RESCUER} arrived at {tgt}")

        def do_transfer():
            x = rec_get(w, j2)
            scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in x["containers"]]
            w.api.call("POST", f"{JOBS}/{j2}/recovery/transfer-confirm",
                       {**ref(x), "robotId": w.robots[RESCUER], "scans": scans, "note": "lab: staff loaded the boxes on the rescue robot"})
        gate(run, "TRANSFER", f"Nhan vien dat {len(boxes)} thung len {RESCUER} va quet tung ma",
             lambda: rec_get(w, j2)["status"] == "TRANSFERRED", do_transfer)
        r = rec_get(w, j2)
        say(f"boxes now held by: {[(c['barcode'], c['holderType'], robot_code(w, c.get('holderId'))) for c in r['containers']]}")

        gate(run, "MAINTENANCE", f"Ky thuat vien dua {FAILED} vao bao tri (khong nhan viec moi)",
             lambda: str(w.robot(FAILED).get("status")).upper() == "MAINTENANCE",
             lambda: w.api.call("POST", f"{FLEET}/{w.robots[FAILED]}/maintenance/start", {"reason": "payload recovery lab: drive fault"}))
        gate(run, "RESUME", f"Nhan vien bam Resume job {jn}: {RESCUER} giao tiep {len(boxes)} thung",
             lambda: job_get(w, j2)["status"] in ("RUNNING", "COMPLETED"),
             lambda: w.api.call("POST", f"{JOBS}/{j2}/resume", {}))
        run.hold.discard(j2)
        run.until(lambda s: all(v["status"] in TERMINAL for v in s.values()), 1500, "every trip to finish")
        res["failedRobotTookWork"] = bool(active_jobs_of(w, FAILED))

        gate(run, "RETURN", f"Ky thuat vien kiem tra xong {FAILED}: hoan tat bao tri, cho nhan viec lai",
             lambda: str(w.robot(FAILED).get("status")).upper() != "MAINTENANCE",
             lambda: w.api.call("POST", f"{FLEET}/{w.robots[FAILED]}/maintenance/complete",
                                {"sensorsOk": True, "localizationOk": True, "stopTestOk": True, "trafficClear": True, "notes": "lab: back in service"}))
        w.api.call("POST", f"{FLEET}/{w.robots[FAILED]}/commands/resume", {}, ok=(200, 202, 409))
    finally:
        run.stop()

    j = job_get(w, j2)
    req = w.api.call("GET", f"{TR}/{tr}")
    hist = [robot_code(w, x) for x, in sql(f"select robot_id from execution.job_robot_assignments where job_id='{j2}' order by assigned_at")]
    res.update({"request": req["status"], "jobStatus": j["status"], "assignmentHistory": hist,
                "newRequestsCreated": int(sql("select count(*) from transportation.transport_requests")[0][0]) - before - 1,
                "jobs": {v["jobNo"]: f"{v['status']} {robot_code(w, v.get('assignedRobotId'))}" for v in run.states.values()},
                "minBodyGapM": round(run.watch.min_gap, 3)})
    res["pass"] = (res["request"] == "COMPLETED" and res["jobStatus"] == "COMPLETED" and res["newRequestsCreated"] == 0
                   and hist[:1] == [FAILED] and RESCUER in hist and not res["failedRobotTookWork"])
    print(json.dumps(res, indent=1, ensure_ascii=False), flush=True)
    print(f"##### PR-CARRY {'PASS' if res['pass'] else 'FAIL'}", flush=True)
    return 0 if res["pass"] else 1


if __name__ == "__main__":
    arg = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("CARRY_TO=")), "EP-PARKING-B")
    kind = next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith("KIND=")), "REL").upper()
    sys.exit(main(arg, kind))
