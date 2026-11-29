"""Lab deadlock breaker (2026-11-26, MAP-ONE-V029 without the centre zone).

Both robots stand still for BREAK_AFTER_S while the Host keeps refusing them (traffic waiting): if one of them only
drives home (a ROBOT_RETURN_TO_PARK job), that job is canceled so the robot with work goes first; the idle robot is
sent home again by the Host later. A robot with cargo is never touched. Every action is printed.

    python tools/traffic_e2e/deadlock_breaker.py
"""
from __future__ import annotations

import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from real_two_robot_run import World, sql  # noqa: E402

BREAK_AFTER_S = 45.0
STILL_M = 0.05


def main() -> None:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    w = World()
    last = {}
    still_since = None
    print("deadlock breaker on", flush=True)
    while True:
        try:
            poses = {c: w.robot(c) for c in ("RBT-001", "RBT-002")}
            moved = any(c in last and math.hypot(r["poseX"] - last[c][0], r["poseY"] - last[c][1]) > STILL_M
                        for c, r in poses.items())
            busy = all(r.get("status") == "EXECUTING" for r in poses.values())
            snap = w.api.call("GET", "/api/fleet/traffic/snapshot")
            waiting = sum(1 for r in snap.get("robots", []) if r.get("waitingReason") not in (None, "None"))
            if moved or not busy or waiting == 0:
                still_since = None
                last = {c: (r["poseX"], r["poseY"]) for c, r in poses.items()}
            elif still_since is None:
                still_since = time.time()
            elif time.time() - still_since >= BREAK_AFTER_S:
                parks = sql("select j.id, j.job_no, r.code from execution.jobs j join execution.workflows wf on wf.id=j.workflow_id "
                            "join execution.job_robot_assignments a on a.job_id=j.id and a.ended_at is null "
                            "join fleet.robots r on r.id=a.robot_id where wf.code='ROBOT_RETURN_TO_PARK' "
                            "and j.status in ('RUNNING','QUEUED','ASSIGNED')")
                if parks:
                    jid, jno, code = parks[0]
                    w.api.call("POST", f"/api/workflow-execution/jobs/{jid}/cancel",
                               {"reason": f"lab deadlock breaker: {code} only drives home and blocks the robot with work"})
                    print(f"BREAK both robots still {time.time() - still_since:.0f}s: canceled {jno} (return to park of {code})", flush=True)
                else:
                    print(f"STUCK both robots still {time.time() - still_since:.0f}s, both with work: operator needed", flush=True)
                still_since = None
        except Exception as exc:  # noqa: BLE001
            print("breaker error:", str(exc)[:160], flush=True)
        time.sleep(3)


if __name__ == "__main__":
    main()
