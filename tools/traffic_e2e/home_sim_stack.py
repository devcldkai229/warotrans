"""A whole WaroTrans system with two simulated robots, kept running so the web (and the phone) can be used as in the lab.

What runs:
  * the real WaroTrans.Host (your current build) on http://127.0.0.1:5090, the port the web dev server proxies to, with
    the RealRobot traffic settings (Zones) and the map bundle of MAP-ONE-V032 (WARO_E2E_MAP to change it);
  * the Evidence Recorder on http://127.0.0.1:5095 (its own test database), for the Transport journals screens;
  * two SimRobots, R1 at EP-PARKING-A and R2 at EP-PARKING-B: the robot gateway's own command / traffic / gate code over
    the real MQTT broker; only the motors are simulated (a robot moves along its path while the gate lets it).

Safe by construction: the TEST database (warotrans_test, copied map + workflows from the dev database, which is only
read) and the harness topic tree warotrans-e2e/v1, never warotrans/v1, so no real robot is ever addressed.

    cd warotrans-system/backend && dotnet build src/WaroTrans.Host        (stop your own Host on 5090 first)
    python tools/traffic_e2e/home_sim_stack.py
    cd warotrans-system/web && npm run dev                                   -> http://localhost:5173

Accounts of the test database: admin / Admin@123, staff / Staff@123, technician / Technician@123 (dev seeder only).
Type `help` in this window for robot faults (stuck, offline, lost, carried by hand). Ctrl+C or `quit` stops it all.
"""

from __future__ import annotations

import os
import socket
import subprocess
import sys
import threading
import uuid

os.environ.setdefault("WARO_E2E_PORT", "5090")
os.environ.setdefault("WARO_E2E_MAP", "map_one_v032")
os.environ.setdefault("WARO_E2E_MODEL", "zones")
os.environ.setdefault("WARO_E2E_EVIDENCE_DB", "warotrans_evidence_home_test")  # only the journals of this stack

import harness  # noqa: E402
import test_flows_v027 as flows  # noqa: E402

base = flows.base
RECORDER_PORT = 5095  # the port the web dev server proxies /api/evidence to


class _HostWithJournal(harness.Host):
    """The harness Host, pushing its events to the stack's Evidence Recorder (Transport journals on the web)."""

    recorder: "harness.EvidenceRecorder | None" = None

    def env(self) -> dict[str, str]:
        e = super().env()
        if self.recorder is not None:
            e.update(self.recorder.host_env())
        e["Lab__Enabled"] = "true"  # Fault Injection Lab (/tech/lab): PR-01 breaks a simulated robot down, reversibly
        if os.environ.get("WARO_HOME_LAN") == "1":
            # A phone on the same Wi-Fi reaches the Host (the app swaps localhost for the PC's LAN address).
            e["ASPNETCORE_URLS"] = f"http://0.0.0.0:{self.port}"
        return e


flows.Host = _HostWithJournal  # the v027 host fixture builds its Host from this name
REAL_WORKFLOWS = ("INBOUND", "INTERNAL_RELOCATION", "OUTBOUND_RETRIEVAL", "ROBOT_RETURN_TO_PARK", "ROBOT_CHARGING")
VARIABLE_ENDPOINTS = {"inboundEndpointId": "EP-INBOUND", "inspectionEndpointId": "EP-QUALITY-INSPECTION",
                      "outboundEndpointId": "EP-OUTBOUND"}

HELP = """
  status                      where each robot is, its speed, online / localized
  stuck R1                    R1 stops moving (motor fault): its NAVIGATE fails after ~60 s, the Job pauses
  go R1                       R1 moves again (normal speed)
  offline R1 / online R1      R1 loses / gets back its connection (heartbeat stops)
  lost R1 / found R1          R1 loses / gets back its localization
  carry R1 EP-PARKING-A       a technician carries R1 by hand to that point (pose jumps there; a payload recovery step)
  boxes 3                     make 3 new containers (CREATED) and print their barcodes, for an INBOUND request
  quit                        stop everything
"""


def _port_free(port: int) -> bool:
    with socket.socket() as s:
        return s.connect_ex(("127.0.0.1", port)) != 0


def _seed_real_workflows() -> None:
    """The real workflows too (the E2E_* copies are made by the harness), so the web composer looks as in production."""
    seed = base.HERE / "seed_test_db.py"
    for code in REAL_WORKFLOWS:
        done = subprocess.run([sys.executable, str(seed), "--map-code", base.MAP_CODE, "--workflow-code", code],
                              capture_output=True, text=True)
        if done.returncode != 0:
            print(f"  (workflow {code} not copied: {done.stderr.strip().splitlines()[-1] if done.stderr.strip() else '?'})")
    eps = base.endpoints()
    codes = "', '".join(REAL_WORKFLOWS)
    for wf_id, schema in base.psql(f"select id, variables_schema::text from execution.workflows where code in ('{codes}')"):
        variables = flows.json.loads(schema)
        for v in variables:
            if v["key"] in VARIABLE_ENDPOINTS:
                v["configuredValue"] = eps[VARIABLE_ENDPOINTS[v["key"]]][0]
        base.psql(f"update execution.workflows set variables_schema = $v${flows.json.dumps(variables)}$v$::jsonb where id = '{wf_id}'")


def _copy_map_files() -> None:
    """The map picture (PGM / YAML / preview PNG) the web shows. The Host serves /map-assets from data/maps under its
    content root: the project folder for `dotnet run`, but bin/Debug/net10.0 for this Host (started from its DLL), which
    has no files. Copied from the developer's folder, never moved."""
    import shutil

    source_root = harness.SYSTEM_REPO / "backend" / "src" / "WaroTrans.Host" / "data" / "maps"
    target_root = harness.HOST_DLL.parent / "data" / "maps"
    for (uri,) in base.psql(f"select preview_image_uri from navigation.map_versions where id = '{base.MAP_ID}'"):
        if not uri or not uri.startswith("/map-assets/"):
            continue
        folder = uri.removeprefix("/map-assets/").rsplit("/", 1)[0]
        source, target = source_root / folder, target_root / folder
        if source.is_dir():
            shutil.copytree(source, target, dirs_exist_ok=True)
        else:
            print(f"  (no map files at {source}: the map shows without its picture)")


def _copy_shelves() -> None:
    """The shelves of the map (needed for stock vouchers, put-away and outbound); added once, never replaced."""
    import seed_test_db as seed

    where = f"endpoint_id IN (SELECT id FROM navigation.endpoints WHERE map_version_id = '{base.MAP_ID}')"
    found = seed.rows("warotrans", "warehouse.storage_locations", where)
    if found:
        seed.psql(harness.TEST_DB, "INSERT INTO warehouse.storage_locations SELECT * FROM "
                  f"jsonb_populate_recordset(null::warehouse.storage_locations, $seed${flows.json.dumps(found)}$seed$::jsonb) "
                  "ON CONFLICT DO NOTHING;")


def _boxes(api, n: int) -> None:
    cat = api.call("POST", "/api/warehouse/product-categories", {"code": f"HOME-{uuid.uuid4().hex[:6]}", "name": "Home test"})["id"]
    prod = api.call("POST", "/api/warehouse/products", {"categoryId": cat, "sku": f"HOME-{uuid.uuid4().hex[:8]}", "name": "Home test box"})["id"]
    for _ in range(n):
        c = api.call("POST", "/api/warehouse/containers", {"productId": prod})
        print(f"  container {c.get('barcode') or c['id']}")


def _console(api, robots: dict, stop: threading.Event) -> None:
    eps = base.endpoints()
    speeds = {name: r.speed for name, r in robots.items()}
    print(HELP)
    while not stop.is_set():
        try:
            line = input("sim> ").strip()
        except (EOFError, KeyboardInterrupt):
            stop.set()
            return
        if not line:
            continue
        cmd, *args = line.split()
        r = robots.get(args[0].upper()) if args else None
        try:
            if cmd == "quit":
                stop.set()
            elif cmd == "help":
                print(HELP)
            elif cmd == "status":
                for name, s in robots.items():
                    print(f"  {name} {s.code}: x={s.x:.2f} y={s.y:.2f} speed={s.speed} "
                          f"{'online' if s.heartbeat_enabled else 'OFFLINE'} {'localized' if s.localized else 'LOST'}")
            elif cmd == "boxes":
                _boxes(api, int(args[0]) if args else 1)
            elif r is None:
                print("  which robot? R1 or R2 (help for the list)")
            elif cmd == "stuck":
                r.speed = 0.0
            elif cmd == "go":
                r.speed = speeds[args[0].upper()]
            elif cmd == "offline":
                r.heartbeat_enabled = False
                r.disconnect()
            elif cmd == "online":
                r.reconnect()
                r.heartbeat_enabled = True
            elif cmd == "lost":
                r.localized = False
            elif cmd == "found":
                r.localized = True
            elif cmd == "carry" and len(args) > 1 and args[1].upper() in eps:
                _, x, y, _ = eps[args[1].upper()]
                r.carry_to(x, y)
            else:
                print("  ? (help for the list)")
        except Exception as error:  # a typo must not end the stack
            print(f"  failed: {error}")


def main() -> None:
    if not _port_free(harness.PORT):
        raise SystemExit(f"port {harness.PORT} is in use: stop your own Host (or the web's API) first")
    print(f"map {base.MAP_CODE}, test database {harness.TEST_DB}, topic tree {harness.PREFIX}")
    _seed_real_workflows()
    _copy_map_files()
    _copy_shelves()
    recorder = None
    if not _port_free(RECORDER_PORT):
        print(f"  (port {RECORDER_PORT} in use: Transport journals stay off; stop your own Evidence Recorder to have them)")
    elif harness.EvidenceRecorder.available():
        flows.ARTIFACTS.mkdir(parents=True, exist_ok=True)
        recorder = harness.EvidenceRecorder(flows.ARTIFACTS, core_base=harness.BASE, port=RECORDER_PORT)
        recorder.start()
        _HostWithJournal.recorder = recorder
    else:
        print("  (Evidence Recorder not built: dotnet build backend/src/WaroTrans.Evidence/Recorder for Transport journals)")
    host_fixture = flows.host.__pytest_wrapped__.obj()  # the harness Host, exactly as the v027 flows start it
    next(host_fixture)
    stop = threading.Event()
    try:
        api = base.Api()
        api.login()
        wh, eps = base.warehouse(), base.endpoints()
        robots = {"R1": base.robot(api, wh, "R1", eps["EP-PARKING-A"]), "R2": base.robot(api, wh, "R2", eps["EP-PARKING-B"])}
        harness.role_api(api, "technician", [r.robot_id for r in robots.values()])  # the technician may work on both
        print(f"\nREADY  Host {harness.BASE}  robots {', '.join(r.code for r in robots.values())}")
        print("web:   cd warotrans-system/web && npm run dev  ->  http://localhost:5173")
        print("login: admin / Admin@123 | staff / Staff@123 | technician / Technician@123 (test database)")
        _console(api, robots, stop)
    finally:
        try:
            next(host_fixture)
        except StopIteration:
            pass
        if recorder is not None:
            recorder.stop()


if __name__ == "__main__":
    main()
