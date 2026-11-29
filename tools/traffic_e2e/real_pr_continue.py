"""Continue a real payload-recovery run from where it stands (after a Host restart), by the failed trip's job number.

From TARGET_ASSIGNED on: the rescue robot (RBT-001) is sent to the transfer point again when it is not standing there
(it was sent home by the idle auto-park before the fix), then TRANSFER, MAINTENANCE, RESUME, every trip done, RETURN.
Same gates as real_pr_common.gate (web, or <GO_DIR>/pr_go_<GATE> = through the API).

    WARO_REAL_MAP=MAP-ONE-V030 python tools/traffic_e2e/real_pr_continue.py J291126043 [POINT=EP-QUEUE-B]
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from real_pr_common import FAILED, RESCUER, WEB, gate, say  # noqa: E402
from real_recovery_run import FLEET, JOBS, TR, Run, active_jobs_of, job_get, rec_get, ref  # noqa: E402
from real_two_robot_run import TERMINAL, World, robot_code, sql  # noqa: E402


def main(job_no: str, point: str) -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    w = World()
    j2, tr = sql(f"select id, context_values->>'transportRequestId' from execution.jobs where job_no='{job_no}'")[0]
    jobs = [j for j, in sql(f"select id from execution.jobs where context_values->>'transportRequestId'='{tr}' order by job_no")]
    before = int(sql(f"select count(*) from transportation.transport_requests where created_at <= "
                     f"(select created_at from transportation.transport_requests where id='{tr}')")[0][0])
    ep = w.eps[point]
    print(f"  >> continue {job_no} (TR {tr[:8]}), web: {WEB}/monitor/jobs/{j2}", flush=True)
    run = Run(w, "PR-CONTINUE", jobs)
    run.hold.add(j2)
    res: dict = {"job": job_no}
    try:
        r = rec_get(w, j2)
        say(f"case status={r['status']} phase={r['phase']} rescuer={robot_code(w, r.get('toRobotId'))} "
            f"boxes={[(c['barcode'], c['holderType']) for c in r['containers']]}")
        rb = w.robot(RESCUER)
        if r["status"] == "TARGET_ASSIGNED" and r["robotArrived"] and math.hypot(rb["poseX"] - ep[1], rb["poseY"] - ep[2]) > 0.12:
            say(f"{RESCUER} is not at {point} ({rb['poseX']:.2f}, {rb['poseY']:.2f}): it is sent there again")
            v0 = r["version"]

            def do_resend():
                x = rec_get(w, j2)
                if x["status"] == "TARGET_ASSIGNED":
                    x = w.api.call("POST", f"{JOBS}/{j2}/recovery/unassign", ref(x))["recovery"]
                w.api.call("POST", f"{JOBS}/{j2}/recovery/assign", {**ref(x), "robotId": w.robots[RESCUER], "endpointId": ep[0]})
            gate(run, "RESEND", f"Nhan vien bam 'Call the second robot back' roi gui lai {RESCUER} toi {point} (Send the second robot)",
                 lambda: (x := rec_get(w, j2))["version"] >= v0 + 2 and x["status"] == "TARGET_ASSIGNED", do_resend)
        run.until(lambda s: rec_get(w, j2)["robotArrived"] and math.hypot(w.robot(RESCUER)["poseX"] - ep[1], w.robot(RESCUER)["poseY"] - ep[2]) <= 0.12
                  and w.robot(RESCUER)["navigationStatus"] in ("IDLE", "SUCCEEDED"), 600, f"{RESCUER} standing at {point}")
        say(f"{RESCUER} stands at {point} and waits to be loaded")

        def do_transfer():
            x = rec_get(w, j2)
            scans = [{"containerId": c["containerId"], "barcode": c["barcode"]} for c in x["containers"]]
            w.api.call("POST", f"{JOBS}/{j2}/recovery/transfer-confirm",
                       {**ref(x), "robotId": w.robots[RESCUER], "scans": scans, "note": "lab: staff loaded the boxes on the rescue robot"})
        gate(run, "TRANSFER", f"Nhan vien dat 3 thung len {RESCUER} va quet tung ma, bam 'All cargo is on {RESCUER}: confirm'",
             lambda: rec_get(w, j2)["status"] == "TRANSFERRED", do_transfer)
        r = rec_get(w, j2)
        say(f"boxes now held by: {[(c['barcode'], c['holderType'], robot_code(w, c.get('holderId'))) for c in r['containers']]}")

        gate(run, "MAINTENANCE", f"Ky thuat vien dua {FAILED} vao bao tri (khong nhan viec moi)",
             lambda: str(w.robot(FAILED).get("status")).upper() == "MAINTENANCE",
             lambda: w.api.call("POST", f"{FLEET}/{w.robots[FAILED]}/maintenance/start", {"reason": "payload recovery lab: drive fault"}))
        gate(run, "RESUME", f"Nhan vien bam Resume job {job_no}: {RESCUER} giao tiep 3 thung",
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
                "newRequestsAfter": int(sql("select count(*) from transportation.transport_requests")[0][0]) - before,
                "jobs": {v["jobNo"]: f"{v['status']} {robot_code(w, v.get('assignedRobotId'))}" for v in run.states.values()},
                "minBodyGapM": round(run.watch.min_gap, 3)})
    res["pass"] = (res["request"] == "COMPLETED" and res["jobStatus"] == "COMPLETED" and res["newRequestsAfter"] == 0
                   and hist[:1] == [FAILED] and RESCUER in hist and not res["failedRobotTookWork"])
    print(json.dumps(res, indent=1, ensure_ascii=False), flush=True)
    print(f"##### PR-CARRY {'PASS' if res['pass'] else 'FAIL'}", flush=True)
    return 0 if res["pass"] else 1


if __name__ == "__main__":
    point = next((a.split("=", 1)[1] for a in sys.argv[2:] if a.startswith("POINT=")), "EP-QUEUE-B")
    sys.exit(main(sys.argv[1], point))
