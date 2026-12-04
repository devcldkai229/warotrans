"""Bring both lab Pis to the robot code of this laptop: the gateway package (warotrans_fleet) and the map bundle in use.

Compares every file by md5 (text files with LF endings, as on the Pi) and only writes the ones that differ. Before writing,
the Pi's own copies of those files go into ~/warotrans_backups/sync_<stamp>.tgz. Dry run by default.

    set WARO_PI_PW for this command only (never stored), then:
    python tools/pi_sync.py                     # what differs on each Pi (nothing is written)
    python tools/pi_sync.py --apply             # back up + write the differing files
    python tools/pi_sync.py --apply --robot RBT-002

Restart the robot stack afterwards, and give each robot a pose verified against its scan before any work.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import sys
import time
from pathlib import Path

import paramiko

ROOT = Path(__file__).resolve().parents[2]  # E:/programming/my_project
ROBOTS = {
    # code: (host, Pi workspace src, local repo src)
    "RBT-001": ("warotrans.local", "/home/waro/ros2_ws/src", ROOT / "warotrans" / "ros2_ws" / "src"),
    "RBT-002": ("warotrans-rbt002.local", "/home/waro/warotrans_rbt2_ws/src", ROOT / "warotrans-rbt2" / "ros2_ws" / "src"),
}
MAP_BUNDLE = os.environ.get("WARO_MAP_BUNDLE", "map_one_v032")
TEXT = {".py", ".json", ".yaml", ".yml", ".sh", ".xml", ".txt", ".cfg"}


def local_files(src: Path) -> dict[str, bytes]:
    """Relative path -> bytes as they must be on the Pi."""
    rels = sorted(p for p in (src / "warotrans_fleet" / "warotrans_fleet").glob("*.py"))
    rels += sorted(p for p in (src / "warotrans_navigation" / "maps" / MAP_BUNDLE).glob("*") if p.is_file())
    out: dict[str, bytes] = {}
    for p in rels:
        data = p.read_bytes()
        if p.suffix in TEXT:
            data = data.replace(b"\r\n", b"\n")
        out[p.relative_to(src).as_posix()] = data
    return out


def client(host: str) -> paramiko.SSHClient:
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(host, username="waro", password=os.environ["WARO_PI_PW"], timeout=15, allow_agent=False, look_for_keys=False)
    return c


def run(c: paramiko.SSHClient, cmd: str) -> str:
    _, out, err = c.exec_command(cmd, timeout=120)
    text = out.read().decode(errors="replace")
    out.channel.recv_exit_status()
    return text


def sync(code: str, apply: bool) -> bool:
    host, rsrc, lsrc = ROBOTS[code]
    files = local_files(lsrc)
    print(f"\n== {code} ({host}) {rsrc}: {len(files)} files checked")
    try:
        c = client(host)
    except Exception as error:  # robot off / not on this network
        print(f"   cannot reach it: {error}")
        return False
    try:
        listing = run(c, f"cd {rsrc} && md5sum {' '.join(files)} 2>/dev/null")
        remote = {line.split(None, 1)[1].strip(): line.split()[0] for line in listing.splitlines() if "  " in line}
        differ = [rel for rel, data in files.items() if remote.get(rel) != hashlib.md5(data).hexdigest()]
        if not differ:
            print("   up to date")
            return True
        for rel in differ:
            print(f"   {'NEW ' if rel not in remote else 'DIFF'} {rel}")
        if not apply:
            print("   (dry run: --apply to write them)")
            return True
        existing = [rel for rel in differ if rel in remote]
        stamp = time.strftime("%Y%m%d_%H%M%S")
        if existing:
            print("   " + run(c, f"mkdir -p ~/warotrans_backups && cd {rsrc} && tar -czf ~/warotrans_backups/sync_{stamp}.tgz "
                                f"{' '.join(existing)} && echo backup ~/warotrans_backups/sync_{stamp}.tgz").strip())
        s = c.open_sftp()
        for rel in differ:
            run(c, f"mkdir -p {rsrc}/{os.path.dirname(rel)}")
            with s.open(f"{rsrc}/{rel}", "wb") as f:
                f.write(files[rel])
        s.close()
        after = run(c, f"cd {rsrc} && md5sum {' '.join(differ)}")
        bad = [line for line in after.splitlines()
               if line.split()[0] != hashlib.md5(files[line.split(None, 1)[1].strip()]).hexdigest()]
        print(f"   written {len(differ)} file(s), " + ("all verified" if not bad else f"MISMATCH: {bad}"))
        return not bad
    finally:
        c.close()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--apply", action="store_true")
    ap.add_argument("--robot", choices=[*ROBOTS, "all"], default="all")
    a = ap.parse_args()
    if not os.environ.get("WARO_PI_PW"):
        print("set WARO_PI_PW for this command only", file=sys.stderr)
        return 2
    ok = all([sync(code, a.apply) for code in ROBOTS if a.robot in (code, "all")])
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
