"""Checks a bundle's traffic zone partition against its endpoints and the robots' bodies ("Zones" traffic, lab 2026-11-28).

For every endpoint and robot body (rectangle at the endpoint's yaw, centre offset, grown by the localization margin):
  * the body lies in exactly one zone (zone precedence as on the Host: Slot, Bay, then the rest, smaller area first);
    a body across two zones makes a robot parked there hold both;
  * that zone is a place a robot may stop (not Transit).
Also: no point of the bundle's map box between the zones is left in no zone where lanes run (lanes.json centre lines).

    python tools/traffic_e2e/check_zone_endpoints.py ros2_ws/src/warotrans_navigation/maps/map_one_v029 [--endpoints eps.json]

Exit code 1 when something fails. Endpoints: a JSON list of {"code","x","y","yaw"}; default the V029 lab endpoints.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

V029_ENDPOINTS = [
    ("EP-CHARGE", 4.180, -0.268, 1.57), ("EP-INBOUND", 1.609, 2.369, 0.0), ("EP-OUTBOUND", 4.105, 2.390, 3.14),
    ("EP-PARKING-A", 4.114, 0.293, 1.57), ("EP-PARKING-B", 4.074, -0.825, 1.57),
    ("EP-QUALITY-INSPECTION", 4.126, 1.287, 1.57), ("EP-QUEUE-A", 1.857, 1.722, 3.14), ("EP-QUEUE-B", 3.508, -0.321, 1.57),
    ("EP-SHELF-A-1", 1.532, -0.413, 3.14), ("EP-SHELF-A-2", 1.532, -0.912, 0.0), ("EP-SHELF-B-1", 1.568, 1.031, 3.14),
    ("EP-SHELF-B-2", 1.538, 0.523, 0.0),
]
# (half length, half width, centre offset) per robot, as Traffic:RobotFootprints on the RealRobot profile.
BODIES = {"RBT-001": (0.16, 0.13, 0.05), "RBT-002": (0.135, 0.12, 0.0)}
MARGIN = 0.05
PRECEDENCE = {"Slot": 0, "Bay": 1}


def point_in_ring(x: float, y: float, ring) -> bool:
    inside = False
    j = len(ring) - 1
    for i in range(len(ring)):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-15) + xi:
            inside = not inside
        j = i
    return inside


def area(ring) -> float:
    return abs(sum(ring[j][0] * ring[i][1] - ring[i][0] * ring[j][1] for i, j in zip(range(len(ring)), [len(ring) - 1, *range(len(ring) - 1)]))) / 2


def zone_at(zones, x: float, y: float):
    best = None
    for z in zones:
        if not point_in_ring(x, y, z["ring"]):
            continue
        key = (PRECEDENCE.get(z["kind"], 2), z["area"])
        if best is None or key < best[0]:
            best = (key, z)
    return None if best is None else best[1]


def body_zones(zones, x, y, yaw, hl, hw, off, margin=MARGIN):
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = x + off * c, y + off * s
    hl, hw = hl + margin, hw + margin
    codes = set()
    n_l, n_w = max(2, math.ceil(2 * hl / 0.02)), max(2, math.ceil(2 * hw / 0.02))
    pts = [(-hl + 2 * hl * k / n_l, side) for k in range(n_l + 1) for side in (-hw, hw)]
    pts += [(side, -hw + 2 * hw * k / n_w) for k in range(1, n_w) for side in (-hl, hl)]
    pts += [(-hl + 2 * hl * a / 4, -hw + 2 * hw * b / 4) for a in range(1, 4) for b in range(1, 4)]
    for lx, ly in pts:
        z = zone_at(zones, cx + lx * c - ly * s, cy + lx * s + ly * c)
        if z is not None:
            codes.add(z["code"])
    return codes


def load_zones(bundle: Path):
    raw = json.loads((bundle / "traffic_zones.json").read_text(encoding="utf-8"))["zones"]
    zones = []
    for z in raw:
        for ring in z["rings"]:
            r = [(float(p[0]), float(p[1])) for p in ring]
            zones.append({"code": z["code"], "kind": z["kind"], "ring": r, "area": area(r)})
    return zones


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("bundle", type=Path)
    ap.add_argument("--endpoints", type=Path)
    args = ap.parse_args()
    zones = load_zones(args.bundle)
    eps = V029_ENDPOINTS
    if args.endpoints:
        eps = [(e["code"], e["x"], e["y"], e["yaw"]) for e in json.loads(args.endpoints.read_text(encoding="utf-8"))]
    kinds = {z["code"]: z["kind"] for z in zones}
    failures = 0
    for code, x, y, yaw in eps:
        for robot, (hl, hw, off) in BODIES.items():
            touched = body_zones(zones, x, y, yaw, hl, hw, off)
            ok = len(touched) == 1 and all(kinds[c] != "Transit" for c in touched)
            failures += 0 if ok else 1
            print(f"{'ok  ' if ok else 'FAIL'} {code:22} {robot}: {sorted(touched)}")
    lanes_file = args.bundle / "lanes.json"
    if lanes_file.exists():
        for lane in json.loads(lanes_file.read_text(encoding="utf-8")).get("lanes", []):
            coords = lane.get("coordinates") or []
            for (ax, ay), (bx, by) in zip(coords, coords[1:]):
                n = max(1, math.ceil(math.hypot(bx - ax, by - ay) / 0.05))
                for k in range(n + 1):
                    px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
                    if zone_at(zones, px, py) is None:
                        failures += 1
                        print(f"FAIL lane {lane.get('code')} point ({px:.2f}, {py:.2f}) is in no zone")
                        break
    print(f"{failures} failure(s)")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
