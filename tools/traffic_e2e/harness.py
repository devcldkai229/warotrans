"""Backend process + REST helpers for the traffic E2E harness (isolated DB, isolated MQTT topic tree)."""

from __future__ import annotations

import json
import os
import subprocess
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Optional

ROBOT_REPO = Path(__file__).resolve().parents[2]
SYSTEM_REPO = Path(os.environ.get("WAROTRANS_SYSTEM_REPO", ROBOT_REPO.parent / "warotrans-system"))
# WARO_E2E_HOST_DLL: a Host built to its own folder, so a developer's running Host (bin/Debug) keeps its files.
HOST_DLL = Path(os.environ.get("WARO_E2E_HOST_DLL")
                or SYSTEM_REPO / "backend" / "src" / "WaroTrans.Host" / "bin" / "Debug" / "net10.0" / "WaroTrans.Host.dll")
BUNDLE = ROBOT_REPO / "ros2_ws" / "src" / "warotrans_navigation" / "maps" / "map_one_v004"
RECORDER_DLL = (SYSTEM_REPO / "backend" / "src" / "WaroTrans.Evidence" / "Recorder" / "bin" / "Debug" / "net10.0"
                / "WaroTrans.Evidence.Recorder.dll")

# Evidence Recorder of the harness (docs/adr/0012 of warotrans-system): own port, own *test* database, own token.
EVIDENCE_DB = os.environ.get("WARO_E2E_EVIDENCE_DB", "warotrans_evidence_e2e_test")
EVIDENCE_PORT = int(os.environ.get("WARO_E2E_EVIDENCE_PORT", "5198"))
EVIDENCE_TOKEN = "warotrans-e2e-evidence-service-token-0123456789"
WORKER_DLL = (SYSTEM_REPO / "backend" / "src" / "WaroTrans.Evidence" / "Worker" / "bin" / "Debug" / "net10.0"
              / "WaroTrans.Evidence.Worker.dll")
# The Host of the harness signs with its Development key; the Recorder must accept the same tokens.
EVIDENCE_JWT_KEY = "warotrans-dev-signing-key-change-me-32chars!"
EVIDENCE_STORE = Path(os.environ.get("WARO_E2E_EVIDENCE_STORE", str(Path(__file__).resolve().parent / "artifacts" / "evidence-store")))


def evidence_shared_env() -> dict[str, str]:
    """Storage and queues the harness Recorder and Worker share (Local providers: folder + Postgres queue)."""
    return {
        "ConnectionStrings__Evidence": f"Host=127.0.0.1;Port=5433;Database={EVIDENCE_DB};Username=warotrans;Password=warotrans",
        "Evidence__Storage__Provider": "Local",
        "Evidence__Storage__LocalRoot": str(EVIDENCE_STORE),
        "Evidence__Queues__Provider": "Local",
        "Logging__Console__FormatterName": "simple",
        "Logging__Console__FormatterOptions__TimestampFormat": "HH:mm:ss.fff ",
    }


def mint_jwt(role: str = "ADMIN", key: str = EVIDENCE_JWT_KEY, minutes: int = 30) -> str:
    """An access token like Identity's (HS256, issuer warotrans, audience warotrans-clients), for the harness Recorder."""
    import base64
    import hashlib
    import hmac
    import uuid as _uuid

    def b64(data: bytes) -> str:
        return base64.urlsafe_b64encode(data).rstrip(b"=").decode()

    now = int(time.time())
    header = b64(json.dumps({"alg": "HS256", "typ": "JWT"}).encode())
    claims = b64(json.dumps({"sub": str(_uuid.uuid4()), "name": role.lower(), "role": role, "iss": "warotrans",
                             "aud": "warotrans-clients", "nbf": now - 5, "iat": now, "exp": now + 60 * minutes}).encode())
    signature = b64(hmac.new(key.encode(), f"{header}.{claims}".encode(), hashlib.sha256).digest())
    return f"{header}.{claims}.{signature}"

TEST_DB = os.environ.get("WARO_E2E_DB", "warotrans_test")
PREFIX = os.environ.get("WARO_E2E_PREFIX", "warotrans-e2e/v1")
PORT = int(os.environ.get("WARO_E2E_PORT", "5199"))
BASE = f"http://127.0.0.1:{PORT}"

if "test" not in TEST_DB.lower():  # never TRUNCATE-able dev data
    raise SystemExit(f"WARO_E2E_DB={TEST_DB}: the harness only runs against a *test* database")
if "test" not in EVIDENCE_DB.lower():
    raise SystemExit(f"WARO_E2E_EVIDENCE_DB={EVIDENCE_DB}: the harness only runs against a *test* database")
if PREFIX.strip("/") == "warotrans/v1":
    raise SystemExit("the harness must not use the live topic prefix warotrans/v1 (real robots listen there)")


class MqttProxy:
    """TCP relay between the Host and the broker, to take the Host's link away while the robots keep theirs (the Host's
    network or AWS IoT Core gone, 2026-12-05). Robots connect to the broker directly.

    cut(mode="blackhole"): bytes stop flowing both ways, sockets stay open (a silent outage: nothing tells the client).
    cut(mode="close"):     every relayed connection is closed and new ones are refused (the broker gone).
    restore():             relaying resumes (blackhole: what was held flows on; close: the Host reconnects).
    """

    def __init__(self, listen_port: int, upstream_port: int = 1883, upstream_host: str = "127.0.0.1") -> None:
        import socket
        self.listen_port, self.upstream = listen_port, (upstream_host, upstream_port)
        self._socket = socket
        self._srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._srv.bind(("127.0.0.1", listen_port))
        self._srv.listen(16)
        self._open = threading.Event()
        self._open.set()
        self._refuse = False
        self._pairs: list[tuple[Any, Any]] = []
        self._lock = threading.Lock()
        self._stop = False
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self) -> None:
        while not self._stop:
            try:
                client, _ = self._srv.accept()
            except OSError:
                return
            if self._refuse:
                client.close()
                continue
            try:
                up = self._socket.create_connection(self.upstream, timeout=5)
                up.settimeout(None)
            except OSError:
                client.close()
                continue
            with self._lock:
                self._pairs.append((client, up))
            threading.Thread(target=self._pump, args=(client, up), daemon=True).start()
            threading.Thread(target=self._pump, args=(up, client), daemon=True).start()

    def _pump(self, src: Any, dst: Any) -> None:
        try:
            while True:
                data = src.recv(65536)
                if not data:
                    break
                self._open.wait()           # blackhole: hold the bytes until restore()
                dst.sendall(data)
        except OSError:
            pass
        finally:
            for s in (src, dst):
                try:
                    s.close()
                except OSError:
                    pass

    def cut(self, mode: str = "blackhole") -> None:
        self._open.clear()
        if mode == "close":
            self._refuse = True
            with self._lock:
                pairs, self._pairs = self._pairs, []
            for a, b in pairs:
                for s in (a, b):
                    try:
                        s.shutdown(self._socket.SHUT_RDWR)
                        s.close()
                    except OSError:
                        pass

    def restore(self) -> None:
        self._refuse = False
        self._open.set()

    def close(self) -> None:
        self._stop = True
        self.restore()
        try:
            self._srv.close()
        except OSError:
            pass


class Host:
    """The real WaroTrans.Host (current build) in Semantic mode against the test database."""

    def __init__(self, log_dir: Path, port: int = PORT, name: str = "host", extra_env: Optional[dict] = None) -> None:
        self.log_dir = log_dir
        self.extra_env = extra_env or {}
        self.port = port
        self.name = name
        self.proc: Optional[subprocess.Popen] = None
        self.starts = 0

    @property
    def base(self) -> str:
        return f"http://127.0.0.1:{self.port}"

    def env(self) -> dict[str, str]:
        e = dict(os.environ)
        e.update({
            "ASPNETCORE_ENVIRONMENT": "Development",
            "ASPNETCORE_URLS": self.base,
            "ConnectionStrings__PostgreSQL": f"Host=127.0.0.1;Port=5433;Database={TEST_DB};Username=warotrans;Password=warotrans",
            "ConnectionStrings__MongoDB": "mongodb://warotrans:warotrans@localhost:27018/?authSource=admin",
            "Mongo__ConnectionString": "mongodb://warotrans:warotrans@localhost:27018/?authSource=admin",
            "Mongo__DatabaseName": "warotrans_operations_test",
            "MapAssetStorage__Provider": "Local",
            "Mqtt__Host": "127.0.0.1",
            "Mqtt__Port": "1883",
            "Mqtt__TopicPrefix": PREFIX,
            "Mqtt__ClientId": f"warotrans-e2e-{self.name}",
            "Mqtt__HeartbeatTimeoutSeconds": "5",
            "Mqtt__CommandAckTimeoutSeconds": "15",
            "Traffic__Mode": "Semantic",
            "Traffic__SemanticMapDirectory": str(BUNDLE),
            "Traffic__SemanticHorizonMeters": "4.0",
            "Traffic__SemanticCellSizeMeters": "0.25",
            "Traffic__SemanticPathToleranceMeters": "0.15",
            "Traffic__RequireCoordinatorLease": "true",
            "Traffic__AuthorityRenewIntervalSec": "1.0",
            "Traffic__AuthorityTtlSec": "30",
            # Most scenarios put several Containers on one Job; test_batch_flow.py uses the real limit of 1.
            "JobPlanning__MaxContainersPerJob": "10",
            "Logging__Console__FormatterName": "simple",
            "Logging__Console__FormatterOptions__TimestampFormat": "HH:mm:ss.fff ",
            "Logging__LogLevel__Default": "Information",
            "Logging__LogLevel__Microsoft.EntityFrameworkCore": "Warning",
            # Never push test events to a developer's Recorder on :5095; EvidenceRecorder.host_env() turns it on.
            "EvidenceBridge__Enabled": "false",
        })
        e.update(self.extra_env)
        return e

    def start(self, wait_for_lease: bool = True) -> None:
        try:
            self._start(wait_for_lease)
        except BaseException:
            # A Host that came up without the lease (or never answered) keeps the port and the advisory lock of
            # warotrans_test: left running, it makes every later run fail the same way. Stop it before failing.
            self.stop()
            raise

    def _start(self, wait_for_lease: bool) -> None:
        if not HOST_DLL.exists():
            raise SystemExit(f"{HOST_DLL} missing: dotnet build backend/src/WaroTrans.Host first")
        self.starts += 1
        out = open(self.log_dir / f"{self.name}-{self.starts}.log", "wb")
        self.proc = subprocess.Popen(["dotnet", str(HOST_DLL)], cwd=HOST_DLL.parent, env=self.env(),
                                     stdout=out, stderr=subprocess.STDOUT)
        deadline = time.time() + 90
        while time.time() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError(f"Host exited ({self.proc.returncode}); see {out.name}")
            try:
                urllib.request.urlopen(f"{self.base}/api/fleet/ping", timeout=2).read()
                break
            except (urllib.error.URLError, OSError):
                time.sleep(0.5)
        else:
            raise RuntimeError("Host did not come up within 90 s")
        if not wait_for_lease:
            return
        # Grants open only once the lease is held and the epoch announced.
        deadline = time.time() + 30
        while time.time() < deadline:
            if "grants open" in self.log_text():
                return
            time.sleep(0.3)
        # The event log line is internal; fall back to the info log of the lease service.
        if "grants open" not in self.log_text():
            raise RuntimeError("traffic coordinator never opened for grants")

    def log_text(self) -> str:
        return (self.log_dir / f"{self.name}-{self.starts}.log").read_text(encoding="utf-8", errors="replace")

    def stop(self) -> None:
        if self.proc is not None and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait(timeout=20)
        self.proc = None


class EvidenceRecorder:
    """The real Evidence Recorder (current build) on its own test database, fed by the harness Host's EvidenceBridge."""

    def __init__(self, log_dir: Path, core_base: str = BASE, port: int = EVIDENCE_PORT) -> None:
        self.log_dir = log_dir
        self.core_base = core_base
        self.port = port
        self.proc: Optional[subprocess.Popen] = None

    @property
    def base(self) -> str:
        return f"http://127.0.0.1:{self.port}"

    @staticmethod
    def available() -> bool:
        return RECORDER_DLL.exists()

    def env(self) -> dict[str, str]:
        e = dict(os.environ)
        e.update(evidence_shared_env())
        e.update({
            "ASPNETCORE_ENVIRONMENT": "Development",
            "ASPNETCORE_URLS": self.base,
            "Evidence__ServiceToken": EVIDENCE_TOKEN,
            "Evidence__CoreBaseUrl": self.core_base,
            "Evidence__ReconcileIntervalSeconds": "30",
            "Evidence__MaintenanceIntervalSeconds": "10",
            "Evidence__Storage__LocalPublicBaseUrl": self.base,
            "Evidence__Storage__LocalSigningKey": "warotrans-e2e-local-store-signing-key-0123456789",
            "Authentication__Jwt__Key": EVIDENCE_JWT_KEY,
        })
        return e

    def host_env(self) -> dict[str, str]:
        """What the harness Host needs to push its events here."""
        return {
            "EvidenceBridge__Enabled": "true",
            "EvidenceBridge__RecorderBaseUrl": self.base,
            "EvidenceBridge__ServiceToken": EVIDENCE_TOKEN,
            "EvidenceBridge__PollIntervalMs": "300",
        }

    def start(self) -> None:
        if not RECORDER_DLL.exists():
            raise SystemExit(f"{RECORDER_DLL} missing: dotnet build backend/src/WaroTrans.Evidence/Recorder first")
        out = open(self.log_dir / "evidence-recorder.log", "wb")
        self.proc = subprocess.Popen(["dotnet", str(RECORDER_DLL)], cwd=RECORDER_DLL.parent, env=self.env(),
                                     stdout=out, stderr=subprocess.STDOUT)
        deadline = time.time() + 60
        while time.time() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError(f"Evidence Recorder exited ({self.proc.returncode}); see {out.name}")
            try:
                urllib.request.urlopen(f"{self.base}/health", timeout=2).read()
                return
            except (urllib.error.URLError, OSError):
                time.sleep(0.5)
        self.stop()
        raise RuntimeError("Evidence Recorder did not come up within 60 s")

    def stop(self) -> None:
        if self.proc is not None and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait(timeout=20)
        self.proc = None

    def journal(self, api: "Api", transport_request_id: str) -> Optional[dict]:
        """The journal of a request as an Admin sees it (with the Host's access token), or None while there is none."""
        reader = Api(self.base)
        reader.token = api.token
        body = reader.call("GET", f"/api/evidence/journals/by-transport-request/{transport_request_id}", ok=(200, 404))
        return body if body.get("id") else None


class EvidenceWorker:
    """The real Evidence Worker (current build): queue consumers, outbox publisher, reconciliation."""

    def __init__(self, log_dir: Path, port: int = EVIDENCE_PORT + 1) -> None:
        self.log_dir = log_dir
        self.port = port
        self.proc: Optional[subprocess.Popen] = None

    @staticmethod
    def available() -> bool:
        return WORKER_DLL.exists()

    def start(self) -> None:
        if not WORKER_DLL.exists():
            raise SystemExit(f"{WORKER_DLL} missing: dotnet build backend/src/WaroTrans.Evidence/Worker first")
        env = dict(os.environ)
        env.update(evidence_shared_env())
        env.update({"ASPNETCORE_ENVIRONMENT": "Development", "ASPNETCORE_URLS": f"http://127.0.0.1:{self.port}",
                    "Evidence__Worker__WaitSeconds": "1", "Evidence__Worker__OutboxIntervalMs": "300",
                    "Evidence__Worker__ReconcileIntervalSeconds": "30"})
        out = open(self.log_dir / "evidence-worker.log", "wb")
        self.proc = subprocess.Popen(["dotnet", str(WORKER_DLL)], cwd=WORKER_DLL.parent, env=env,
                                     stdout=out, stderr=subprocess.STDOUT)
        deadline = time.time() + 60
        while time.time() < deadline:
            if self.proc.poll() is not None:
                raise RuntimeError(f"Evidence Worker exited ({self.proc.returncode}); see {out.name}")
            try:
                urllib.request.urlopen(f"http://127.0.0.1:{self.port}/health", timeout=2).read()
                return
            except (urllib.error.URLError, OSError):
                time.sleep(0.5)
        self.stop()
        raise RuntimeError("Evidence Worker did not come up within 60 s")

    def stop(self) -> None:
        if self.proc is not None and self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait(timeout=20)
        self.proc = None


class Api:
    def __init__(self, base: str = BASE) -> None:
        self.base = base
        self.token = ""
        # One kept-alive connection per thread: a new socket per call (20 Hz watch, hours of scenarios) used up the
        # ephemeral ports on Windows (WinError 10048, sim 2026-11-30).
        self._local = threading.local()

    def _send(self, method: str, path: str, data: Optional[bytes], headers: dict[str, str]) -> tuple[bytes, int]:
        import http.client
        from urllib.parse import urlsplit

        for attempt in range(3):
            conn = getattr(self._local, "conn", None)
            if conn is None:
                u = urlsplit(self.base)
                conn = http.client.HTTPConnection(u.hostname, u.port or 80, timeout=30)
                self._local.conn = conn
            try:
                conn.request(method, path, body=data, headers=headers)
                resp = conn.getresponse()
                return resp.read(), resp.status
            except (http.client.HTTPException, OSError):
                conn.close()
                self._local.conn = None
                if attempt == 2:
                    raise
                time.sleep(0.5 * (attempt + 1))
        raise AssertionError("unreachable")

    def login(self, username: str = "admin", password: str = "Admin@123") -> None:
        # Development seeder account of the *test* database (never a real credential).
        self._creds = (username, password)
        body = self.call("POST", "/api/identity/login", {"username": username, "password": password}, auth=False)
        self.token = body.get("accessToken") or body.get("data", {}).get("accessToken")

    def call(self, method: str, path: str, body: Any = None, *, auth: bool = True, ok=(200, 201, 202, 204)) -> Any:
        data = None if body is None else json.dumps(body).encode("utf-8")
        headers = {"Content-Type": "application/json"}
        if auth and self.token:
            headers["Authorization"] = f"Bearer {self.token}"
        raw, status = self._send(method, path, data, headers)
        parsed = json.loads(raw) if raw else {}
        if status == 401 and auth and self.token and not getattr(self, "_relogging", False):
            # The access token outlives no long scenario (15 min): log in again once and repeat the call.
            self._relogging = True
            try:
                self.login(*getattr(self, "_creds", ("admin", "Admin@123")))
            finally:
                self._relogging = False
            return self.call(method, path, body, auth=auth, ok=ok)
        if status not in ok:
            raise AssertionError(f"{method} {path} → {status}: {parsed}")
        return parsed

    def snapshot(self) -> dict[str, Any]:
        return self.call("GET", "/api/fleet/traffic/snapshot")


# Development seeder accounts of the *test* database, one per role (2026-12-03: a role is all an account has).
SEEDED = {"admin": ("admin", "Admin@123"), "staff": ("staff", "Staff@123"), "technician": ("technician", "Technician@123")}


def role_api(admin: "Api", role: str, robot_ids: Optional[list[str]] = None) -> "Api":
    """A session of the seeded account of that role; a technician is first assigned the robots it has to work on."""
    username, password = SEEDED[role]
    if role == "technician" and robot_ids:
        accounts = admin.call("GET", "/api/identity/accounts")
        items = accounts.get("items", accounts) if isinstance(accounts, dict) else accounts
        tech = next(a for a in items if a["username"] == username)
        admin.call("PUT", f"/api/identity/accounts/{tech['id']}/robot-scope", {"robotIds": robot_ids})
    session = Api(admin.base)
    session.login(username, password)
    return session


def wait_for(predicate, timeout: float, interval: float = 0.2, what: str = "condition"):
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        last = predicate()
        if last:
            return last
        time.sleep(interval)
    raise AssertionError(f"timed out after {timeout}s waiting for {what} (last={last!r})")
