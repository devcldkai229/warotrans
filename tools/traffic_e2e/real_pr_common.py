"""Shared pieces of the real payload-recovery runs (MAP-ONE-V030, lab 2026-11-29): the robots and the person GATE.

Every person step of the recovery is a GATE: the script prints what it means and waits until
  - the step was done on the web (the script sees the new state), or
  - the file <WARO_GO_DIR>/pr_go_<GATE> exists (the operator said "ok": the script does it through the API).
"""

from __future__ import annotations

import os
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from real_recovery_run import Run  # noqa: E402
from real_two_robot_run import World, sql  # noqa: E402

FAILED, RESCUER = "RBT-002", "RBT-001"
GO_DIR = Path(os.environ.get("WARO_GO_DIR", str(Path(tempfile.gettempdir()) / "warotrans_pr_go")))
WEB = os.environ.get("WARO_WEB", "http://localhost:5174")


def say(msg: str) -> None:
    print(f"  ## {msg}", flush=True)


def gate(run: Run, name: str, explain: str, done, do) -> str:
    """Wait for the person: done() -> True when it happened on the web; the go file -> do() through the API."""
    GO_DIR.mkdir(parents=True, exist_ok=True)
    go = GO_DIR / f"pr_go_{name}"
    print(f"##### GATE {name}: {explain}", flush=True)
    while True:
        run.tick()
        if done():
            print(f"  >> GATE {name}: done on the web", flush=True)
            return "web"
        if go.exists():
            go.unlink()
            try:
                do()
            except AssertionError as exc:
                print(f"  >> GATE {name}: API refused {str(exc)[:300]} (still waiting)", flush=True)
                continue
            print(f"  >> GATE {name}: done through the API", flush=True)
            return "api"
        time.sleep(1)


def names(w: World) -> dict[str, str]:
    return {v[0]: k for k, v in w.eps.items()}


def barcode(cid: str) -> str:
    r = sql(f"select coalesce(barcode, id::text) from warehouse.containers where id='{cid}'")
    return r[0][0] if r else cid[:8]
