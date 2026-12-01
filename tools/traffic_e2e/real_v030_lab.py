"""Lab script of 2026-12-01 on the two REAL robots, MAP-ONE-V030 (dev Host :5090, profile RealRobot).

Every case creates real Transport Requests through the Host API, as staff do on the web: INBOUND with a receipt voucher
(phieu nhap), OUTBOUND with an issue voucher (phieu xuat). A box held by an older open voucher is freed first (DRAFT ->
cancelled, CONFIRMED -> closed short with a reason). Person steps (pickup / inspection / storage confirmations) are
confirmed as soon as they wait; when both robots wait at the same moment they are confirmed together from two threads
(real_two_robot_run.confirm_waiting). The safety watch STOPs both robots when their bodies come within 0.06 m.

    python tools/traffic_e2e/real_v030_lab.py H1 H2 H3 H4 H5 H6 H7

    H1  1 TR INBOUND 6 boxes, 2 per shelf, through quality inspection (both robots)
    H2  1 TR RELOCATION 6 boxes, 2 per shelf (both robots)
    H3  1 TR OUTBOUND 6 boxes, 2 per shelf, through quality inspection (both robots)
    H4  TR INBOUND 2 boxes for RBT-002 + TR OUTBOUND 2 boxes for RBT-001, created and sent together
    H5  INBOUND (RBT-001) + RELOCATION (RBT-002), 2 boxes each, together
    H6  INBOUND + INBOUND, 2 boxes each, together
    H7  RELOCATION (RBT-001) + OUTBOUND (RBT-002), 2 boxes each, together
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from real_two_robot_run import (OUT, World, _home_after, create_tr, dispatch, new_containers, run_jobs,  # noqa: E402
                                sql, voucher)

import os  # noqa: E402

import real_two_robot_run as rr  # noqa: E402

# Confirmations together (user 2026-12-01: "try several confirmations at the same moment"): while one robot waits for a
# person and the other still has work, hold its confirmation up to TOGETHER_S for the other one to wait too, then confirm
# both from two threads. After that, each alone (sequential). 0 = confirm at once.
TOGETHER_S = float(os.environ.get("WARO_CONFIRM_TOGETHER_S", "8"))
_held_since: dict[str, float] = {}
# Held once per stop: the first confirmation at a place waits for the other robot, the next ones at that place do not
# (lab 2026-12-01 H2: holding every box 15 s kept RBT-002 45 s in ROOM-B while RBT-001 waited for the room).
_held_at: dict[str, tuple[float, float]] = {}
_orig_confirm = rr.confirm_waiting


def _confirm_together(w: World, jobs: list[str], log: list) -> dict[str, dict]:
    states = {j: w.api.call("GET", f"/api/workflow-execution/jobs/{j}") for j in jobs}
    waiting = {rr.robot_code(w, v.get("assignedRobotId")) for v in states.values()
               if any(s["status"] == "WAITING" and s.get("stepType") == "HUMAN_INTERACTION" for t in v["tasks"] for s in t["steps"])}
    busy = {rr.robot_code(w, v.get("assignedRobotId")) for v in states.values() if v["status"] not in rr.TERMINAL}
    now = time.time()
    if TOGETHER_S > 0 and len(waiting) == 1 and len(busy) > 1:
        who = next(iter(waiting))
        r = w.robot(who)
        last = _held_at.get(who)
        here = (r["poseX"], r["poseY"])
        if last is None or (here[0] - last[0]) ** 2 + (here[1] - last[1]) ** 2 > 0.3 ** 2:
            since = _held_since.setdefault(who, now)
            if now - since < TOGETHER_S:
                return states
            _held_at[who] = here
    if len(waiting) > 1:
        for who in waiting:
            r = w.robot(who)
            _held_at[who] = (r["poseX"], r["poseY"])
    _held_since.clear()
    return _orig_confirm(w, jobs, log)


rr.confirm_waiting = _confirm_together

SHELVES = ("EP-SHELF-A-1", "EP-SHELF-A-2", "EP-SHELF-B-1", "EP-SHELF-B-2")
IN, OUTB = "EP-INBOUND", "EP-OUTBOUND"


def loc_of(w: World, ep: str) -> str:
    """The storage location (shelf) at an endpoint of the published map."""
    return next(l for l, e in w.loc_ep.items() if e == ep)


def _open_voucher_rows(containers: list[str]) -> list[list[str]]:
    if not containers:
        return []
    ids = ",".join(f"'{c}'" for c in containers)
    return sql("select distinct v.id, v.code, v.status, v.type from warehouse.stock_vouchers v join warehouse.stock_voucher_lines l "
               f"on l.stock_voucher_id=v.id where l.container_id in ({ids}) and l.closed_short_at is null "
               "and v.status in ('DRAFT','CONFIRMED')")


def release_vouchers(w: World, containers: list[str], why: str) -> None:
    """Older open vouchers holding these boxes give them up: DRAFT cancelled, CONFIRMED closed short."""
    for vid, code, status, kind in _open_voucher_rows(containers):
        if status == "DRAFT":
            w.api.call("POST", f"/api/warehouse/stock-vouchers/{vid}/cancel", {})
        else:
            w.api.call("POST", f"/api/warehouse/stock-vouchers/{vid}/close-short", {"reason": f"lab 2026-12-01: boxes needed for {why}"})
        print(f"  >> freed {kind} voucher {code} ({status} -> {'CANCELLED' if status == 'DRAFT' else 'closed short'}) for {why}", flush=True)


def voucher_freeing(w: World, kind: str, containers: list[str], note: str) -> str:
    release_vouchers(w, containers, note)
    return voucher(w, kind, containers, note)


def stored(w: World, ep: str, n: int, used: set[str]) -> list[str]:
    """n STORED boxes on the shelf at ep: boxes on no open voucher first, then the oldest."""
    loc = loc_of(w, ep)
    rows = sql("select c.id, exists(select 1 from warehouse.stock_voucher_lines l join warehouse.stock_vouchers v on v.id=l.stock_voucher_id "
               "where l.container_id=c.id and l.closed_short_at is null and v.status in ('DRAFT','CONFIRMED')) as busy "
               "from warehouse.containers c join warehouse.storage_locations sl on sl.id=c.current_storage_location_id "
               f"where c.status='STORED' and sl.code='{loc}' order by busy, c.created_at")
    got = [c for c, _ in rows if c not in used][:n]
    if len(got) < n:
        raise AssertionError(f"only {len(got)} STORED box(es) on {loc}, {n} needed")
    used.update(got)
    return got


def inbound(w: World, dests: list[str], tag: str, qc: bool) -> list[str]:
    new = new_containers(w, len(dests), tag)
    voucher_freeing(w, "INBOUND", new, f"real V030 {tag}")
    return create_tr(w, "INBOUND", [{"container": c, "src": IN, "dst": d, "dstLoc": loc_of(w, d)} for c, d in zip(new, dests)],
                     f"real V030 {tag}", qc)[1]


def relocation(w: World, pairs: list[tuple[str, str]], tag: str, used: set[str]) -> list[str]:
    moves = []
    for src, dst in pairs:
        c = stored(w, src, 1, used)[0]
        moves.append({"container": c, "src": src, "srcLoc": loc_of(w, src), "dst": dst, "dstLoc": loc_of(w, dst)})
    release_vouchers(w, [m["container"] for m in moves], f"real V030 {tag}")
    return create_tr(w, "INTERNAL_RELOCATION", moves, f"real V030 {tag}")[1]


def outbound(w: World, srcs: list[str], tag: str, used: set[str], qc: bool) -> list[str]:
    boxes = [(stored(w, s, 1, used)[0], s) for s in srcs]
    voucher_freeing(w, "OUTBOUND", [c for c, _ in boxes], f"real V030 {tag}")
    return create_tr(w, "OUTBOUND_RETRIEVAL", [{"container": c, "src": s, "srcLoc": loc_of(w, s), "dst": OUTB} for c, s in boxes],
                     f"real V030 {tag}", qc)[1]


def queued(w: World, name: str, jobs: list[str]) -> dict:
    """Trips of one request: every one into the robot queue, the system picks the robots (both)."""
    for j in jobs:
        w.api.call("POST", f"/api/workflow-execution/jobs/{j}/enqueue", {})
    time.sleep(3)
    for j in jobs:
        v = w.api.call("GET", f"/api/workflow-execution/jobs/{j}")
        print(f"  >> trip {v['jobNo']} {v.get('tripNo')}/{v.get('tripCount')} ({len(v.get('containers') or [])} box) -> "
              f"{v.get('assignedRobotCode') or (v.get('contextValues') or {}).get('assignedRobotCode') or v['status']}", flush=True)
    return _home_after(w, name, run_jobs(w, name, jobs, timeout_s=2400))


def pinned(w: World, name: str, made: list[tuple[str, list[str]]]) -> dict:
    """Independent requests created together, each sent to its robot at the same moment."""
    jobs = []
    for code, js in made:
        for j in js:
            dispatch(w, j, code)
            jobs.append(j)
    return _home_after(w, name, run_jobs(w, name, jobs, timeout_s=1800))


def H1(w: World) -> dict:
    return queued(w, "H1", inbound(w, [SHELVES[0]] * 2 + [SHELVES[2]] * 2 + [SHELVES[1]] * 2, "H1 inbound 6", qc=True))


def H2(w: World) -> dict:
    used: set[str] = set()
    A1, A2, B1, B2 = SHELVES
    return queued(w, "H2", relocation(w, [(A1, B1), (A1, B1), (B2, A2), (B2, A2), (A2, B2), (A2, B2)], "H2 relocation 6", used))


def H3(w: World) -> dict:
    used: set[str] = set()
    A1, A2, B1, _ = SHELVES
    return queued(w, "H3", outbound(w, [A1, A1, B1, B1, A2, A2], "H3 outbound 6", used, qc=True))


def H4(w: World) -> dict:
    used: set[str] = set()
    A1, A2, B1, B2 = SHELVES
    made = [("RBT-002", inbound(w, [A1, A2], "H4 inbound RBT-002", qc=False)),
            ("RBT-001", outbound(w, [B1, B2], "H4 outbound RBT-001", used, qc=False))]
    return pinned(w, "H4", made)


def H5(w: World) -> dict:
    used: set[str] = set()
    A1, A2, B1, B2 = SHELVES
    made = [("RBT-001", inbound(w, [B1, B2], "H5 inbound RBT-001", qc=False)),
            ("RBT-002", relocation(w, [(A1, B2), (A2, B1)], "H5 relocation RBT-002", used))]
    return pinned(w, "H5", made)


def H6(w: World) -> dict:
    A1, A2, B1, B2 = SHELVES
    made = [("RBT-001", inbound(w, [A1, A2], "H6 inbound RBT-001", qc=False)),
            ("RBT-002", inbound(w, [B1, B2], "H6 inbound RBT-002", qc=False))]
    return pinned(w, "H6", made)


def H7(w: World) -> dict:
    used: set[str] = set()
    A1, A2, B1, B2 = SHELVES
    made = [("RBT-001", relocation(w, [(B1, A1), (B2, A2)], "H7 relocation RBT-001", used)),
            ("RBT-002", outbound(w, [A1, B1], "H7 outbound RBT-002", used, qc=False))]
    return pinned(w, "H7", made)


CASES = {"H1": H1, "H2": H2, "H3": H3, "H4": H4, "H5": H5, "H6": H6, "H7": H7}


def main(names: list[str]) -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    w = World()
    assert w.map_id == sql("select id from navigation.map_versions where code='MAP-ONE-V030'")[0][0], "published map is not V030"
    summary = {}
    for name in names:
        print(f"\n===== {name}: {CASES[name].__doc__ or ''}".rstrip(), flush=True)
        for code in ("RBT-001", "RBT-002"):
            r = w.robot(code)
            print(f"  {code}: {r.get('status')} online={r.get('isOnline')} {r.get('localizationStatus')} "
                  f"({r.get('poseX'):.2f}, {r.get('poseY'):.2f}) battery={r.get('batteryPercent')}", flush=True)
        res = CASES[name](w)
        summary[name] = {k: res.get(k) for k in ("pass", "seconds", "minBodyGapM", "safetyStop", "parallelPct", "bothMovingSeconds", "backHomeS")}
        summary[name]["simultaneousConfirms"] = sum(1 for c in res.get("confirmations", []) if c.get("together"))
        if not res["pass"]:
            print(f"===== {name} FAILED: stop here", flush=True)
            break
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "v030_lab_summary.json").write_text(json.dumps(summary, indent=1), encoding="utf-8")
    print("\nSUMMARY", json.dumps(summary, indent=1), "\nartifacts:", OUT, flush=True)
    return 0 if all(v["pass"] for v in summary.values()) and len(summary) == len(names) else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:] or list(CASES)))
