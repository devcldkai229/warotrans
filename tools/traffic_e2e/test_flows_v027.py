"""Transport flows on MAP-ONE-V027 (the lab map scanned 2026-11-26; same harness as test_flows_v024.py) with the RealRobot traffic settings: cells, not zone chain;
step-by-step grants (SemanticPrefixGrant) that end only where a robot may wait (not in NO_STOP, not in a single-occupancy
zone it does not hold); a robot bound for INBOUND / OUTBOUND waits at EP-QUEUE while the other one works there.

Robots = SimRobot (the robot gateway's own traffic code from this repo) on A* lane-aware paths. Staff confirm every
hand-over. Every scenario is watched at 20 Hz: no resource over capacity, no motion with the gate shut, body gap.
The share of time both robots move (bothMovingS / seconds) is the number this map is tuned for (lab: 2-24 %).

    WARO_E2E_HOST_DLL=<Host build> python -m pytest tools/traffic_e2e/test_flows_v024.py -s
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
import uuid

import pytest

import test_multi_robot_waitpoints_v013 as base
import harness
from harness import ROBOT_REPO, Host

SLUG = os.environ.get("WARO_E2E_MAP", "map_one_v027")
BUNDLE = ROBOT_REPO / "ros2_ws" / "src" / "warotrans_navigation" / "maps" / SLUG
MANIFEST = json.loads((BUNDLE / "semantic_manifest.json").read_text(encoding="utf-8"))
TRAFFIC_ZONES = json.loads((BUNDLE / "traffic_zones.json").read_text(encoding="utf-8"))["zones"]
ARTIFACTS = base.HERE / "artifacts" / "flows_v027" / time.strftime("%Y%m%d_%H%M%S")
RESULTS: dict[str, dict] = {}
RELOCATION = "E2E_RELOCATION"  # INTERNAL_RELOCATION without its business rules
OUTBOUND = "E2E_OUTBOUND"  # OUTBOUND_RETRIEVAL without its business rules


def _request(api, warehouse_id: str, moves: list[tuple[str, str]], enqueue: bool = True,
             check_quality: bool = False) -> tuple[str, list[str]]:
    eps = base.endpoints()
    cat = api.call("POST", "/api/warehouse/product-categories", {"code": f"E2E-{base.RUN}-{uuid.uuid4().hex[:4]}", "name": "E2E"})["id"]
    prod = api.call("POST", "/api/warehouse/products", {"categoryId": cat, "sku": f"E2E-{uuid.uuid4().hex[:8]}", "name": "E2E box"})["id"]
    # How many goods each box holds is required for a voucher: the batch shape says it (1 per box).
    made = api.call("POST", "/api/warehouse/containers", {
        "warehouseId": warehouse_id, "requestId": str(uuid.uuid4()), "containerCount": len(moves),
        "groups": [{"groupKey": "e2e", "productId": prod, "containerCount": len(moves), "quantityPerContainer": 1}]})
    containers = [c["id"] for c in (made.get("containers") or made.get("items") or [])]
    assert len(containers) == len(moves), made
    # Every box needs a CONFIRMED inbound voucher (phiếu nhập) before a robot may move it, unless it goes straight from
    # the Inbound gate to the Outbound gate.
    admitted = [c for c, (s, d) in zip(containers, moves) if not (s == "EP-INBOUND" and d == "EP-OUTBOUND")]
    if admitted:
        api.call("POST", "/api/warehouse/stock-vouchers", {"warehouseId": warehouse_id, "type": "INBOUND",
                                                           "note": f"E2E {base.RUN}", "containerIds": admitted, "confirm": True})
    if all(s == "EP-INBOUND" for s, _ in moves):
        code = base.WORKFLOW
    elif all(d == "EP-OUTBOUND" for _, d in moves):
        code = OUTBOUND
    else:
        code = RELOCATION
    wf = next(w for w in api.call("GET", "/api/workflow-execution/workflows?pageSize=100")["items"] if w["code"] == code)["id"]
    tr = api.call("POST", "/api/transportation/transport-requests", {
        "warehouseId": warehouse_id, "mapVersionId": base.MAP_ID, "workflowId": wf, "workflowInputs": {"checkQuality": check_quality},
        "note": f"E2E flows v027 {base.RUN}",
        "details": [{"sequenceNo": i + 1, "containerId": c, "sourceEndpointId": eps[s][0], "destinationEndpointId": eps[d][0]}
                    for i, (c, (s, d)) in enumerate(zip(containers, moves))]})["id"]
    jobs = [j["jobId"] for j in api.call("POST", f"/api/transportation/transport-requests/{tr}/queue", {})["jobs"]]
    if enqueue:
        for job in jobs:
            api.call("POST", f"/api/workflow-execution/jobs/{job}/enqueue", {}, ok=(200, 201, 202, 204, 409))
    return tr, jobs


base.request = _request
base.BUNDLE = BUNDLE
base.MANIFEST = MANIFEST
base.ZONES = json.loads((BUNDLE / "single_occupancy.json").read_text(encoding="utf-8"))["zones"]
base.NO_STOP = json.loads((BUNDLE / "no_stop.json").read_text(encoding="utf-8"))["zones"]
base.MAP_ID, base.MAP_CODE, base.FINGERPRINT = MANIFEST["mapVersionId"], MANIFEST["mapCode"], MANIFEST["semanticMapFingerprint"]
base.PATHS = base.MapPaths(BUNDLE, lane_prefer=float(os.environ.get("WARO_E2E_LANE_PREFER", "0.15")))
base.ARTIFACTS = ARTIFACTS
base.WAIT_POINT_CODES = set()
RUN = base.RUN

# WARO_E2E_MODEL=Zones: the RealRobot profile of 2026-11-28 (zones by body rectangle, just in time, corridors in one
# piece, per-robot bodies: R1 = RBT-001, R2 = RBT-002, STEP_BACK in the deadlock breaker).
ZONES_ENV: dict[str, str] = {}
if os.environ.get("WARO_E2E_MODEL", "").lower() == "zones":
    ZONES_ENV = {
        "Traffic__SemanticResourceModel": "Zones",
        "Traffic__SemanticZoneLookahead": "4",
        "Traffic__SemanticZoneRequestMeters": "0.6",
        "Traffic__Footprint__PaddingMeters": "0.0",
        "Traffic__Footprint__LengthMeters": "0.32",
        "Traffic__Footprint__WidthMeters": "0.27",
        "Traffic__SemanticLaneHalfWidthMeters": "0.14",
        "Traffic__WaitBodyGapMeters": "0.10",
        f"Traffic__RobotFootprints__E2E-{RUN}-R1__LengthMeters": "0.32",
        f"Traffic__RobotFootprints__E2E-{RUN}-R1__WidthMeters": "0.26",
        f"Traffic__RobotFootprints__E2E-{RUN}-R1__CenterOffsetMeters": "0.05",
        f"Traffic__RobotFootprints__E2E-{RUN}-R2__LengthMeters": "0.27",
        f"Traffic__RobotFootprints__E2E-{RUN}-R2__WidthMeters": "0.24",
        f"Traffic__RobotFootprints__E2E-{RUN}-R2__CenterOffsetMeters": "0.0",
    }
    # Never two robots in one corridor. Two robots stopped close together may share a yard / slot / bay edge (the body
    # gap is checked on its own, every tick).
    _traffic_codes = {f"zone:{z['code']}" for z in TRAFFIC_ZONES if str(z.get("kind")).lower() == "transit"}
    base.CONFLICT_RESOURCE = lambda rid: rid in _traffic_codes

_staff_handovers = base.Watch.staff


def _staff(self, jobs: list[str]) -> None:
    """Handovers as before, plus the quality inspection (HUMAN_INTERACTION ...INSPECTION...): staff passes the box."""
    _staff_handovers(self, jobs)
    for job_id in jobs:
        try:
            job = self.api.call("GET", f"/api/workflow-execution/jobs/{job_id}")
        except AssertionError:
            continue
        for task in job.get("tasks") or []:
            for step in task.get("steps") or []:
                if (step.get("status") == "WAITING" and step.get("stepType") == "HUMAN_INTERACTION"
                        and "INSPECTION" in str(step.get("stepKey")).upper()):
                    container = (step.get("resolvedInputs") or {}).get("containerId") or task.get("containerId")
                    try:
                        self.api.call("POST", f"/api/workflow-execution/job-steps/{step['id']}/confirm",
                                      {"containerId": container, "inspectionResult": "PASSED", "note": "sim staff"})
                        self.confirmations += 1
                    except AssertionError as refused:
                        self.notes.append(f"inspection retry: {str(refused)[:160]}")


base.Watch.staff = _staff


def _zone_at(x: float, y: float) -> dict | None:
    """The traffic zone owning the point: slot first, then bay, then corridors / yard (smallest first)."""
    order = {"SLOT": 0, "BAY": 1}
    best = None
    for z in TRAFFIC_ZONES:
        if any(base._in_ring(x, y, ring) for ring in z["rings"]):
            key = (order.get(z["kind"], 2),)
            if best is None or key < best[0]:
                best = (key, z)
    return best[1] if best else None


# WARO_E2E_HOST_MQTT_PROXY=<port>: the Host reaches the broker through harness.MqttProxy (test_link_loss.py L3/L4 take
# the Host's own link away), with a fixed client id and a kept session as on AWS IoT Core (appsettings.Production.json).
_HOST_LINK_PROXY = (harness.MqttProxy(int(os.environ["WARO_E2E_HOST_MQTT_PROXY"]))
                    if os.environ.get("WARO_E2E_HOST_MQTT_PROXY") else None)
_HOST_LINK_ENV = ({"Mqtt__Port": os.environ["WARO_E2E_HOST_MQTT_PROXY"], "Mqtt__ClientIdIncludesProcessId": "false",
                   "Mqtt__PersistentSession": "true"} if _HOST_LINK_PROXY is not None else {})


@pytest.fixture(scope="module")
def host():
    ARTIFACTS.mkdir(parents=True, exist_ok=True)
    seed = base.HERE / "seed_test_db.py"
    for args in (["--cleanup-e2e-robots"],
                 ["--map-code", base.MAP_CODE, "--allow-draft", "--workflow-code", "INBOUND", "--workflow-alias", base.WORKFLOW],
                 ["--map-code", base.MAP_CODE, "--allow-draft", "--workflow-code", "INTERNAL_RELOCATION", "--workflow-alias", RELOCATION],
                 ["--map-code", base.MAP_CODE, "--allow-draft", "--workflow-code", "OUTBOUND_RETRIEVAL", "--workflow-alias", OUTBOUND]):
        done = subprocess.run([sys.executable, str(seed), *args], capture_output=True, text=True)
        assert done.returncode == 0, done.stderr
    eps = base.endpoints()
    for wf in base.psql(f"select id, variables_schema::text from execution.workflows where code in ('{base.WORKFLOW}', '{RELOCATION}', '{OUTBOUND}')"):
        variables = json.loads(wf[1])
        for v in variables:
            code = {"inboundEndpointId": "EP-INBOUND", "inspectionEndpointId": "EP-QUALITY-INSPECTION",
                    "outboundEndpointId": "EP-OUTBOUND"}.get(v["key"])
            if code:
                v["configuredValue"] = eps[code][0]
        base.psql(f"update execution.workflows set variables_schema = $v${json.dumps(variables)}$v$::jsonb where id = '{wf[0]}'")
    h = Host(ARTIFACTS, name="host", extra_env={
        # = launchSettings "RealRobot", minus hardware.
        "Traffic__SemanticMapDirectory": str(BUNDLE),
        "Traffic__SemanticHorizonMeters": "20",
        "Traffic__StandingMarginMeters": "0.0",
        "Traffic__Footprint__PaddingMeters": "0.01",
        "Traffic__SemanticZoneMarginMeters": "0.05",
        "Traffic__SemanticLaneHalfWidthMeters": "0.20",
        "Traffic__SemanticPrefixGrant": os.environ.get("WARO_E2E_PREFIX_GRANT", "true"),
        "Traffic__SemanticCellSizeMeters": "0.10",
        "Traffic__SemanticPathToleranceMeters": "0.15",
        # V027: INBOUND is the left end of the top yard, its queue QUEUE-A stands below it (outside its box);
        # OUTBOUND and QUALITY-INSPECTION are pockets on the right wall, served from QUEUE-B by the parking places.
        "FleetIdle__AutoReturnToPark": "true",
        "FleetIdle__IdleSeconds": "3",
        "FleetIdle__FallbackEndpointCodes": "EP-QUEUE-B",
        "FleetIdle__GoalQueueEndpoints": "EP-INBOUND=EP-QUEUE-A,EP-OUTBOUND=EP-QUEUE-B,EP-QUALITY-INSPECTION=EP-QUEUE-B",
        "FleetIdle__GoalCorridors": "EP-INBOUND=1.00,2.05,2.45,2.90;EP-OUTBOUND=3.70,1.82,4.50,2.90;"
                                    "EP-QUALITY-INSPECTION=3.75,0.72,4.50,1.76",
        "JobPlanning__MaxContainersPerJob": "3",  # as in the lab: M1 = two Jobs of three boxes
        "Lab__Enabled": "true",  # Fault Injection Lab: PR-01 breaks a robot down as on the real robots (lab_controller.py)
        **ZONES_ENV,
        **_HOST_LINK_ENV,
    })
    h.mqtt_proxy = _HOST_LINK_PROXY
    h.start()
    yield h
    if _HOST_LINK_PROXY is not None:
        _HOST_LINK_PROXY.close()
    for r in base.ROBOTS:
        r.stop()
    h.stop()
    (ARTIFACTS / "summary.json").write_text(json.dumps(RESULTS, indent=1), encoding="utf-8")
    print("\n=== flows " + SLUG + " ===")
    for name, r in RESULTS.items():
        print(f"{name:<26} {json.dumps(r)}")


@pytest.fixture(scope="module")
def api(host):
    a = base.Api()
    a.login()
    return a


@pytest.fixture(scope="module")
def pair(api):
    wh = base.warehouse()
    eps = base.endpoints()
    return wh, base.robot(api, wh, "R1", eps["EP-PARKING-A"]), base.robot(api, wh, "R2", eps["EP-PARKING-B"])


def _free_both_or_explain(api, r1, r2, name: str) -> None:
    try:
        base.free_both(api, r1, r2)
    except AssertionError:
        for s in (r1, r2):
            g = s.client.grant
            print(f"  NOT FREE {s.code[-2:]} at ({s.x:.2f}, {s.y:.2f}, {s.yaw:.2f}) block={s.client.last_block_reason} "
                  f"grant={'rev %s cells %d' % (g.plan_revision, len(g.resource_ids)) if g else 'no'} "
                  f"planRev={s.client.plan_revision} status={api.call('GET', f'/api/fleet/robots/{s.robot_id}')['status']}")
        (ARTIFACTS / f"{name}_not_free_snapshot.json").write_text(json.dumps(api.snapshot(), indent=1), encoding="utf-8")
        raise


def scenario(api, pair, host, name: str, requests: list[list[tuple[str, str]]], timeout: float = 900,
             check_quality: bool = False) -> dict:
    wh, r1, r2 = pair
    _free_both_or_explain(api, r1, r2, name)
    log_before = len(host.log_text())
    jobs: list[str] = []
    for moves in requests:
        # A request may carry its own "through quality inspection" flag: ("QC", [moves]).
        qc, moves = (True, moves[1]) if moves and moves[0] == "QC" else (check_quality, moves)
        _, js = base.request(api, wh, moves, check_quality=qc)
        jobs += js
    t0 = time.time()
    w = base.Watch(api, [r1, r2], name).start()
    error = None
    try:
        states = w.run_until(base.terminal, timeout, jobs)
    except AssertionError as e:
        error, states = str(e)[:300], {}
        try:
            (ARTIFACTS / f"{name}_fail_snapshot.json").write_text(json.dumps(api.snapshot(), indent=1), encoding="utf-8")
        except Exception:  # noqa: BLE001 - diagnostics only
            pass
        for s in (r1, r2):
            grant = s.client.grant
            print(f"  {s.code[-2:]} at ({s.x:.2f}, {s.y:.2f}, {s.yaw:.2f}) block={s.client.last_block_reason} "
                  f"grant={'yes' if grant else 'no'} path={len(s.nav.path or [])}")
    w.stop()
    print("\n" + w.report())
    log = host.log_text()[log_before:]
    # Where the robots stood while they had work: never on a corridor (TRANSIT) or in the yard's open floor.
    waits: dict[str, float] = {}
    eps = base.endpoints()
    for st in w.stops:
        if not st["busy"]:
            continue
        place = st["place"]
        if place.startswith("on the way ("):
            xy = place[len("on the way ("):].split(")")[0].split(",")
            z = _zone_at(float(xy[0]), float(xy[1]))
        else:
            code = place.split(" ")[0]
            z = _zone_at(eps[code][1], eps[code][2]) if code in eps else None
        kind = (z or {}).get("kind", "NONE")
        key = f"{kind}:{(z or {}).get('code', '?')}"
        waits[key] = round(waits.get(key, 0) + st["seconds"], 1)
    result = {
        "ok": error is None and all(s["status"] == "COMPLETED" for s in states.values()),
        "error": error,
        "seconds": round(time.time() - t0, 1),
        "minGapM": round(w.min_gap, 3),
        "bothMovingS": round(w.both_moving_s, 1),
        "waitsByZone": waits,
        "transitWaitS": round(sum(v for k, v in waits.items() if k.startswith(("TRANSIT", "YARD"))), 1),
        "backOffs": log.count("backs off"),
        "queueLegs": log.count("the robot goes to"),
        "waitHere": log.count("the robot waits where it stands"),
        "deadlockRejects": log.count("DEADLOCK_RISK"),
        "capacityBreaches": len(w.capacity_breaches),
    }
    RESULTS[name] = result
    (ARTIFACTS / f"{name}.result.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    result["bothMovingPct"] = round(100 * result["bothMovingS"] / max(1.0, result["seconds"]), 1)
    (ARTIFACTS / f"{name}.result.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
    w.assert_safe()
    assert result["ok"], result
    return result


def test_s1_two_inbound_at_once(api, pair, host):
    """Both pick up at INBOUND: the second waits at EP-QUEUE-A, then goes in when the first has left."""
    scenario(api, pair, host, "S1_two_inbound", [[("EP-INBOUND", "EP-SHELF-A-1")], [("EP-INBOUND", "EP-SHELF-B-1")]])


def test_s2_two_outbound_at_once(api, pair, host):
    """Both deliver to OUTBOUND (a pocket on the right wall): the second waits at EP-QUEUE-B."""
    scenario(api, pair, host, "S2_two_outbound", [[("EP-SHELF-A-1", "EP-OUTBOUND")], [("EP-SHELF-B-1", "EP-OUTBOUND")]])


def test_s3_inbound_against_outbound(api, pair, host):
    scenario(api, pair, host, "S3_in_vs_out", [[("EP-INBOUND", "EP-SHELF-A-2")], [("EP-SHELF-B-2", "EP-OUTBOUND")]])


def test_s4_two_relocations_crossing(api, pair, host):
    """A -> B and B -> A at the same time: the shelf rooms are single-occupancy, the lanes one-way."""
    scenario(api, pair, host, "S4_two_relocations", [[("EP-SHELF-A-1", "EP-SHELF-B-1")], [("EP-SHELF-B-2", "EP-SHELF-A-2")]])


def test_s5_shelf_to_outbound_and_inbound_to_shelf(api, pair, host):
    scenario(api, pair, host, "S5_a_out_in_b", [[("EP-SHELF-A-2", "EP-OUTBOUND")], [("EP-INBOUND", "EP-SHELF-B-2")]])


def test_u3_two_through_inspection(api, pair, host):
    """Both robots go through QUALITY-INSPECTION; the second waits at EP-QUEUE-B, not in the inspection pocket."""
    scenario(api, pair, host, "U3_two_inspection", [("QC", [("EP-INBOUND", "EP-SHELF-A-1")]), ("QC", [("EP-INBOUND", "EP-SHELF-B-1")])],
             timeout=1200)


def test_m1_six_boxes_inbound(api, pair, host):
    """One INBOUND request of 6 boxes, 2 per shelf: two trips of 3, both robots at once."""
    scenario(api, pair, host, "M1_six_inbound", [[("EP-INBOUND", "EP-SHELF-A-1"), ("EP-INBOUND", "EP-SHELF-A-1"),
                                                  ("EP-INBOUND", "EP-SHELF-B-1"), ("EP-INBOUND", "EP-SHELF-B-1"),
                                                  ("EP-INBOUND", "EP-SHELF-A-2"), ("EP-INBOUND", "EP-SHELF-B-2")]], timeout=1500)


def test_u2_six_relocations(api, pair, host):
    scenario(api, pair, host, "U2_six_reloc", [[("EP-SHELF-A-1", "EP-SHELF-B-1"), ("EP-SHELF-A-1", "EP-SHELF-B-1"),
                                                ("EP-SHELF-B-2", "EP-SHELF-A-2"), ("EP-SHELF-B-2", "EP-SHELF-A-2"),
                                                ("EP-SHELF-A-2", "EP-SHELF-B-2"), ("EP-SHELF-B-1", "EP-SHELF-A-1")]], timeout=1500)
