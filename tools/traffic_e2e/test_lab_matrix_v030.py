"""The lab's happy-case matrix (2026-11-30) on the two-robot sim, MAP-ONE-V030 + Zones:

    WARO_E2E_HOST_DLL=<Host build> WARO_E2E_MAP=map_one_v030 WARO_E2E_MODEL=Zones \
        python -m pytest tools/traffic_e2e/test_lab_matrix_v030.py -s

H1  1 request of 6 boxes INBOUND, 2 per shelf, through quality inspection: both robots at once (trips of 3).
H2  1 request of 6 boxes RELOCATION, 2 per shelf: both robots at once.
H3  1 request of 6 boxes OUTBOUND, 2 per shelf, through quality inspection: both robots at once.
H4  2 independent requests sent at the same moment: INBOUND (2 boxes) for R2 (RBT-002), OUTBOUND (2 boxes) for R1.
H5-H7  each robot its own request of 2 boxes at the same moment: INBOUND + RELOCATION, INBOUND + INBOUND,
    RELOCATION + OUTBOUND.

Every case is watched at 20 Hz (no corridor held twice, no motion with the gate shut, body gap) by the v027 harness;
staff confirm every hand-over and pass every inspection. A case passes when every Job is COMPLETED.
"""

from __future__ import annotations

import json
import time

import test_flows_v027 as flows
from test_flows_v027 import api, host, pair  # noqa: F401 - pytest fixtures

base = flows.base
RESULTS: dict[str, dict] = {}


def _pinned(api, pair, host, name: str, requests: list[tuple[str | None, bool, list[tuple[str, str]]]], timeout: float = 1500) -> dict:
    """requests: (robot "R1" / "R2" / None = dispatch picks, through inspection, moves). All are created first, then
    started at the same moment (a pinned request's Jobs start on its robot, the others are queued)."""
    wh, r1, r2 = pair
    flows._free_both_or_explain(api, r1, r2, name)
    created: list[tuple[str | None, list[str]]] = []
    for who, qc, moves in requests:
        _, jobs = flows._request(api, wh, moves, enqueue=False, check_quality=qc)
        created.append((who, jobs))
    jobs_all: list[str] = []
    for who, jobs in created:
        sim = {"R1": r1, "R2": r2}.get(who or "")
        for job in jobs:
            if sim is not None:
                api.call("POST", f"/api/workflow-execution/jobs/{job}/start", {"robotId": sim.robot_id})
            else:
                api.call("POST", f"/api/workflow-execution/jobs/{job}/enqueue", {}, ok=(200, 201, 202, 204, 409))
            jobs_all.append(job)
    t0 = time.time()
    w = base.Watch(api, [r1, r2], name).start()
    error = None
    try:
        states = w.run_until(base.terminal, timeout, jobs_all)
    except AssertionError as e:
        error, states = str(e)[:300], {}
        (flows.ARTIFACTS / f"{name}_fail_snapshot.json").write_text(json.dumps(api.snapshot(), indent=1), encoding="utf-8")
    w.stop()
    print("\n" + w.report())
    robots = {j[:8]: (base.assignments(j)[-1][0] if base.assignments(j) else None) for j in jobs_all}
    pins_ok = all((base.assignments(j)[0][0] if base.assignments(j) else None) == {"R1": r1, "R2": r2}[who].robot_id
                  for who, jobs in created if who for j in jobs)
    result = {
        "ok": error is None and all(s["status"] == "COMPLETED" for s in states.values()) and pins_ok,
        "error": error,
        "seconds": round(time.time() - t0, 1),
        "minGapM": round(w.min_gap, 3),
        "bothMovingPct": round(100 * w.both_moving_s / max(1.0, time.time() - t0), 1),
        "jobs": {k[:8]: v["status"] for k, v in states.items()},
        "pinnedRobotsKept": pins_ok,
        "capacityBreaches": len(w.capacity_breaches),
        "robots": {k: (v or "")[:8] for k, v in robots.items()},
    }
    RESULTS[name] = result
    (flows.ARTIFACTS / f"{name}.result.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    (flows.ARTIFACTS / "matrix_summary.json").write_text(json.dumps(RESULTS, indent=1), encoding="utf-8")
    w.assert_safe()
    assert result["ok"], result
    return result


IN, OUT = "EP-INBOUND", "EP-OUTBOUND"
A1, A2, B1, B2 = "EP-SHELF-A-1", "EP-SHELF-A-2", "EP-SHELF-B-1", "EP-SHELF-B-2"


def test_H1_inbound_6_boxes_two_per_shelf_through_inspection(api, pair, host):
    flows.scenario(api, pair, host, "H1_in6_qc", [("QC", [(IN, A1), (IN, A1), (IN, B1), (IN, B1), (IN, A2), (IN, A2)])], timeout=1800)


def test_H2_relocation_6_boxes_two_per_shelf(api, pair, host):
    flows.scenario(api, pair, host, "H2_rel6", [[(A1, B1), (A1, B1), (B2, A2), (B2, A2), (A2, B2), (A2, B2)]], timeout=1800)


def test_H3_outbound_6_boxes_two_per_shelf_through_inspection(api, pair, host):
    flows.scenario(api, pair, host, "H3_out6_qc", [("QC", [(A1, OUT), (A1, OUT), (B1, OUT), (B1, OUT), (A2, OUT), (A2, OUT)])], timeout=1800)


def test_H4_inbound_for_r2_and_outbound_for_r1_sent_together(api, pair, host):
    _pinned(api, pair, host, "H4_in_r2_out_r1", [("R2", False, [(IN, A1), (IN, A2)]), ("R1", False, [(B1, OUT), (B2, OUT)])])


def test_H5_inbound_and_relocation_together(api, pair, host):
    _pinned(api, pair, host, "H5_in_rel", [("R1", False, [(IN, B1), (IN, B2)]), ("R2", False, [(A1, B2), (A2, B1)])])


def test_H6_inbound_and_inbound_together(api, pair, host):
    _pinned(api, pair, host, "H6_in_in", [("R1", False, [(IN, A1), (IN, A2)]), ("R2", False, [(IN, B1), (IN, B2)])])


def test_H7_relocation_and_outbound_together(api, pair, host):
    _pinned(api, pair, host, "H7_rel_out", [("R1", False, [(B1, A1), (B2, A2)]), ("R2", False, [(A1, OUT), (B1, OUT)])])
