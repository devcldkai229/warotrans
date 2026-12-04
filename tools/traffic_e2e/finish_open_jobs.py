"""Finish the jobs already running on the Host: staff confirms like the phone, then wait for both robots at parking."""
import sys
sys.path.insert(0, ".")
import real_lab_1204  # noqa: F401  (installs the staff confirm before real_v030_lab)
import real_two_robot_run as rr
import real_v030_lab as lab
w = rr.World()
jobs = [j for j, in rr.sql("select id from execution.jobs where status in ('RUNNING','PAUSED','QUEUED','ASSIGNED') order by job_no")]
print("open jobs", jobs, flush=True)
res = lab._home_after(w, "finish", rr.run_jobs(w, "finish", jobs, timeout_s=1800))
print("FINISH", res.get("pass"), {j: (v["robot"], v["status"]) for j, v in (res.get("jobs") or {}).items()}, flush=True)
