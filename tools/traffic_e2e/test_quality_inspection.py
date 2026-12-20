"""Containers that fail the quality inspection, from there to their shelf, their gate, or out of the stock (2026-12-20).

The real Host with two SimRobots, the real workflows (INBOUND / OUTBOUND_RETRIEVAL with the inspection stop), staff and
admin over the API as the app and the web call it: FAILED with a photo, the report with a second photo, then by hand or
by a robot in a new Job of the same request.

    python -m pytest tools/traffic_e2e/test_quality_inspection.py -s

Its own database: WARO_E2E_DB (default warotrans_qi_test) must be a migrated copy of warotrans_test, e.g.
    docker exec warotrans-postgres createdb -U warotrans -T warotrans_test warotrans_qi_test
"""

from __future__ import annotations

import json
import os
import subprocess
import time
import uuid

os.environ.setdefault("WARO_E2E_DB", "warotrans_qi_test")
os.environ.setdefault("WARO_E2E_MAP", "map_one_v039")
os.environ.setdefault("WARO_E2E_MODEL", "zones")
os.environ.setdefault("WARO_E2E_PORT", "5199")

import pytest  # noqa: E402

import harness  # noqa: E402
import home_sim_stack as home  # noqa: E402
import test_flows_v027 as flows  # noqa: E402

base = flows.base
TR = "/api/transportation/transport-requests"
QI = "/api/transportation/inspection-cases"
IN, OUT, QC = "EP-INBOUND", "EP-OUTBOUND", "EP-QUALITY-INSPECTION"
A1, A2, B1, B2 = "EP-SHELF-A-1", "EP-SHELF-A-2", "EP-SHELF-B-1", "EP-SHELF-B-2"
JPEG = bytes([0xFF, 0xD8, 0xFF, 0xE0]) + b"qi photo"
RESULTS: dict[str, dict] = {}


class _Host(harness.Host):
    def env(self) -> dict[str, str]:
        return {**super().env(), "Mongo__DatabaseName": "warotrans_operations_qi_test"}


flows.Host = _Host


@pytest.fixture(scope="module")
def w():
    if not harness.TEST_DB.startswith("warotrans_qi"):
        pytest.skip("runs on its own database copy only")
    home._seed_real_workflows()
    home._copy_shelves()
    host_fixture = flows.host.__pytest_wrapped__.obj()
    host = next(host_fixture)
    try:
        yield World(host)
    finally:
        try:
            next(host_fixture)
        except StopIteration:
            pass
        print("\n=== quality inspection ===")
        for name, r in RESULTS.items():
            print(f"{name:<34} {json.dumps(r)}")


class World:
    def __init__(self, host) -> None:
        self.host = host
        self.admin = base.Api()
        self.admin.login()
        self.staff = harness.role_api(self.admin, "staff")
        self.wh, self.eps = base.warehouse(), base.endpoints()
        self.robots = (base.robot(self.admin, self.wh, "R1", self.eps["EP-PARKING-A"]),
                       base.robot(self.admin, self.wh, "R2", self.eps["EP-PARKING-B"]))
        self.shelf = {e: rows[0][0] for e in (A1, A2, B1, B2)
                      if (rows := base.psql(f"select id from warehouse.storage_locations where endpoint_id = '{self.eps[e][0]}'"))}
        assert len(self.shelf) == 4, self.shelf

    # -- goods and requests
    def boxes(self, n: int) -> list[str]:
        cat = self.admin.call("POST", "/api/warehouse/product-categories", {"code": f"QI-{uuid.uuid4().hex[:6]}", "name": "QI"})["id"]
        prod = self.admin.call("POST", "/api/warehouse/products", {"categoryId": cat, "sku": f"QI-{uuid.uuid4().hex[:8]}", "name": "QI box"})["id"]
        made = self.admin.call("POST", "/api/warehouse/containers", {
            "warehouseId": self.wh, "requestId": str(uuid.uuid4()), "containerCount": n,
            "groups": [{"groupKey": "qi", "productId": prod, "containerCount": n, "quantityPerContainer": 4}]})
        ids = [c["id"] for c in (made.get("containers") or made.get("items"))]
        self.voucher(ids, "INBOUND")
        return ids

    def voucher(self, ids: list[str], kind: str) -> None:
        self.admin.call("POST", "/api/warehouse/stock-vouchers", {
            "warehouseId": self.wh, "type": kind, "note": f"QI {base.RUN}", "containerIds": ids, "confirm": True})

    def request(self, code: str, moves: list[tuple[str, str, str]], check_quality: bool = True) -> tuple[str, list[str]]:
        wf = next(x for x in self.admin.call("GET", "/api/workflow-execution/workflows?pageSize=100")["items"]
                  if x["code"] == code and x["status"] == "PUBLISHED")["id"]
        details = [{"sequenceNo": i + 1, "containerId": c,
                    "sourceEndpointId": self.eps[s][0], "sourceStorageLocationId": self.shelf.get(s), "sourceLevelNo": 1 if s in self.shelf else None,
                    "destinationEndpointId": self.eps[d][0], "destinationStorageLocationId": self.shelf.get(d),
                    "destinationLevelNo": 1 if d in self.shelf else None} for i, (c, s, d) in enumerate(moves)]
        tr = self.admin.call("POST", TR, {"warehouseId": self.wh, "mapVersionId": base.MAP_ID, "workflowId": wf,
                                          "workflowInputs": {"checkQuality": check_quality}, "note": f"QI {base.RUN}", "details": details})["id"]
        jobs = [j["jobId"] for j in self.admin.call("POST", f"{TR}/{tr}/queue", {})["jobs"]]
        for job in jobs:
            self.admin.call("POST", f"/api/workflow-execution/jobs/{job}/enqueue", {}, ok=(200, 201, 202, 204, 409))
        return tr, jobs

    def inbound(self, targets: list[str], check_quality: bool = True) -> tuple[str, list[str], list[str]]:
        ids = self.boxes(len(targets))
        tr, jobs = self.request("INBOUND", [(c, IN, d) for c, d in zip(ids, targets)], check_quality)
        return tr, jobs, ids

    def stored(self, shelf: str) -> str:
        """A box already on that shelf (put there by a trip without inspection)."""
        tr, jobs, ids = self.inbound([shelf], check_quality=False)
        self.run(jobs)
        assert self.box(ids[0])[0] == "STORED"
        return ids[0]

    def outbound(self, box: str, shelf: str) -> tuple[str, list[str]]:
        self.voucher([box], "OUTBOUND")
        return self.request("OUTBOUND_RETRIEVAL", [(box, shelf, OUT)])

    # -- the floor
    def run(self, jobs: list[str], bad: tuple[str, ...] = (), done=None, timeout: float = 600, on_tick=None) -> dict:
        """Staff hand over at every stop and inspect every box: the ones in `bad` fail, with a photo."""
        watch = base.Watch(self.admin, list(self.robots), "qi")
        photos: dict[str, int] = {}

        def staff(_watch, job_ids) -> None:
            flows._staff_handovers(_watch, job_ids)
            for job_id in job_ids:
                job = self.admin.call("GET", f"/api/workflow-execution/jobs/{job_id}")
                step = next((s for t in job.get("tasks") or [] for s in t.get("steps") or []
                             if s.get("status") == "WAITING" and "INSPECTION" in str(s.get("stepKey")).upper()
                             and s.get("stepType") == "HUMAN_INTERACTION"), None)
                if step is None:
                    continue
                for c in job["containers"]:
                    if c["status"] != "ONBOARD":
                        continue
                    failed = c["containerId"] in bad
                    body = {"containerId": c["containerId"], "inspectionResult": "FAILED" if failed else "PASSED", "note": "qi sim"}
                    if failed:
                        body |= {"defects": ["CONTENTS_DAMAGED", "PACKAGING_DEFECT"], "removedFromRobot": True}
                    try:
                        self.staff.call("POST", f"/api/workflow-execution/job-steps/{step['id']}/confirm", body)
                    except AssertionError as refused:
                        _watch.notes.append(str(refused)[:200])
                        continue
                    if failed:  # as the app: the photo goes up right after the result
                        row = self.case(c["containerId"])
                        assert row["issueId"], "the issue must be there as soon as the result is saved"
                        self.photo(row, "BEFORE")
                        photos[c["containerId"]] = 1

        watch.staff = staff.__get__(watch)
        watch.start()
        try:
            states = watch.run_until(done or base.terminal, timeout, jobs, on_tick=on_tick)
        finally:
            watch.stop()
        watch.assert_safe()
        assert set(photos) >= {c for c in bad}, f"never inspected: {set(bad) - set(photos)}; {watch.notes[-3:]}"
        return states

    # -- cases
    def case(self, box: str) -> dict:
        return self.staff.call("GET", f"{QI}?status=ALL&containerId={box}&take=5")["items"][0]

    def photo(self, row: dict, stage: str) -> None:
        version = self.staff.call("GET", f"/api/operations/issues/{row['issueId']}")["version"]
        raw, status = self.staff._send(
            "POST", f"/api/operations/issues/{row['issueId']}/evidence/photos?photoId={uuid.uuid4()}&expectedVersion={version}&stage={stage}",
            JPEG, {"Content-Type": "image/jpeg", "Authorization": f"Bearer {self.staff.token}"})
        assert status in (200, 201), (status, raw)

    def report(self, box: str, disposition: str) -> dict:
        row = self.case(box)
        self.photo(row, "AFTER")
        return self.staff.call("POST", f"{QI}/{row['id']}/report", {
            "disposition": disposition, "note": "opened, sorted and packed again", "scannedBarcode": row["barcode"],
            "goodQuantity": 3 if disposition == "ADJUST_QUANTITY" else None})

    def carry(self, box: str, shelf: str) -> dict:
        row = self.case(box)
        return self.staff.call("POST", f"{QI}/{row['id']}/hand-carry",
                               {"storageLocationId": self.shelf[shelf], "levelNo": 1, "scannedBarcode": row["barcode"]})

    def fetch(self, boxes: list[str], shelf: str | None = None) -> str:
        body = {"caseIds": [self.case(b)["id"] for b in boxes], "destination": "SHELF" if shelf else "ORIGINAL"}
        if shelf:
            body |= {"storageLocationId": self.shelf[shelf], "levelNo": 1}
        jobs = {r["redeliveryJobId"] for r in self.staff.call("POST", f"{QI}/redeliver", body)}
        assert len(jobs) == 1 and None not in jobs, jobs
        return jobs.pop()

    def refused(self, call, code: str) -> None:
        with pytest.raises(AssertionError) as error:
            call()
        assert code in str(error.value), error.value

    # -- what is true now
    def tr(self, tr: str) -> tuple[str, list[str]]:
        r = self.admin.call("GET", f"{TR}/{tr}")
        return r["status"], [d["status"] for d in r["details"]]

    def box(self, box: str) -> tuple[str, str]:
        return tuple(base.psql("select c.status, coalesce(e.code, '') from warehouse.containers c "
                               "left join warehouse.storage_locations s on s.id = c.current_storage_location_id "
                               f"left join navigation.endpoints e on e.id = s.endpoint_id where c.id = '{box}'")[0])

    def settle(self, name: str, tr: str, box: str, want: tuple) -> None:
        """(request, its lines, box, shelf) as wanted, a moment after the last event."""
        got = None
        end = time.time() + 30
        while time.time() < end and got != want:
            got = (*self.tr(tr), *self.box(box))
            time.sleep(0.5)
        RESULTS[name] = {"ok": got == want, "request": got[0], "lines": got[1], "box": got[2], "shelf": got[3], "case": self.case(box)["outcome"]}
        assert got == want


def test_q1_by_hand(w):
    """Two boxes, one fails: the robot goes on with the good one, the request stays open until the bad one is on a shelf."""
    tr, jobs, (good, bad) = w.inbound([A1, A1])
    w.run(jobs, (bad,))
    assert w.tr(tr) == ("IN_PROGRESS", ["COMPLETED", "INSPECTION_HOLD"])
    assert w.box(bad)[0] == "HOLD"
    w.refused(lambda: w.carry(bad, A1), "inspection_case_not_cleared")
    assert w.report(bad, "ADJUST_QUANTITY")["status"] == "CLEARED"
    w.carry(bad, B1)  # another shelf than planned
    w.settle("Q1_by_hand", tr, bad, ("COMPLETED", ["COMPLETED", "COMPLETED"], "STORED", B1))


def test_q2_robot_takes_two_to_their_shelves_in_one_new_job(w):
    tr, jobs, boxes = w.inbound([A2, B2])
    w.run(jobs, tuple(boxes))
    assert w.tr(tr) == ("IN_PROGRESS", ["INSPECTION_HOLD", "INSPECTION_HOLD"])
    for b in boxes:
        w.report(b, "REPACK")
    job = w.fetch(boxes)
    assert job not in jobs
    states = w.run([job])
    assert states[job]["status"] == "COMPLETED"
    w.settle("Q2_robot_two_boxes", tr, boxes[0], ("COMPLETED", ["COMPLETED", "COMPLETED"], "STORED", A2))
    assert w.box(boxes[1]) == ("STORED", B2)


def test_q3_outbound_goes_on_to_its_gate(w):
    box = w.stored(B1)
    tr, jobs = w.outbound(box, B1)
    w.run(jobs, (box,))
    w.report(box, "REPACK")
    job = w.fetch([box])
    assert w.run([job])[job]["status"] == "COMPLETED"
    w.settle("Q3_outbound_to_gate", tr, box, ("COMPLETED", ["COMPLETED"], "ISSUED", ""))


def test_q4_outbound_back_to_a_shelf_is_not_shipped(w):
    box = w.stored(A1)
    tr, jobs = w.outbound(box, A1)
    w.run(jobs, (box,))
    w.report(box, "REPACK")
    job = w.fetch([box], shelf=B2)
    assert w.run([job])[job]["status"] == "COMPLETED"
    w.settle("Q4_outbound_back_to_shelf", tr, box, ("FAILED", ["FAILED"], "STORED", B2))


def test_q5_scrap_needs_an_admin(w):
    tr, jobs, (good, bad) = w.inbound([A1, A1])
    w.run(jobs, (bad,))
    row = w.report(bad, "SCRAP")
    assert row["status"] == "AWAITING_APPROVAL"
    w.refused(lambda: w.staff.call("POST", f"{QI}/{row['id']}/approve", {}), "403")
    w.refused(lambda: w.fetch([bad]), "inspection_case_not_cleared")
    w.admin.call("POST", f"{QI}/{row['id']}/reject", {"reason": "take a better photo"})
    w.photo(w.case(bad), "AFTER")
    w.staff.call("POST", f"{QI}/{row['id']}/report", {"disposition": "SCRAP", "note": "all wet", "scannedBarcode": row["barcode"]})
    w.admin.call("POST", f"{QI}/{row['id']}/approve", {})
    w.settle("Q5_scrap", tr, bad, ("PARTIALLY_COMPLETED", ["COMPLETED", "FAILED"], "OUT_OF_SERVICE", ""))


def test_q6_request_cancelled_while_it_waits(w):
    box = w.stored(B1)
    tr, jobs = w.outbound(box, B1)
    w.run(jobs, (box,))
    w.admin.call("POST", f"{TR}/{tr}/cancel", {"reason": "customer cancelled", "reasonCode": "CUSTOMER_CANCELLED"})
    assert w.tr(tr) == ("CANCELLING", ["INSPECTION_HOLD"])
    w.refused(lambda: w.carry(box, B1), "inspection_case_not_cleared")
    w.report(box, "REPACK")
    w.refused(lambda: w.fetch([box]), "inspection_shelf_only_after_cancel")
    job = w.fetch([box], shelf=B1)
    assert w.run([job])[job]["status"] == "COMPLETED"
    w.settle("Q6_cancelled_at_qi", tr, box, ("CANCELLED", ["CANCELLED"], "STORED", B1))


def test_q7_request_cancelled_while_the_robot_is_on_its_way(w):
    tr, jobs, (box,) = w.inbound([A2])
    w.run(jobs, (box,))
    w.report(box, "REPACK")
    job = w.fetch([box])
    w.run([job], done=lambda s: s[job]["status"] == "RUNNING")
    w.admin.call("POST", f"{TR}/{tr}/cancel", {"reason": "customer cancelled", "reasonCode": "CUSTOMER_CANCELLED"})
    w.run([job])
    end = time.time() + 40
    while time.time() < end and w.case(box)["status"] != "CLEARED":
        time.sleep(0.5)
    assert w.case(box)["status"] == "CLEARED"
    w.carry(box, A2)
    # A robot whose trip is cancelled at the pickup stays there until somebody has looked that it is empty.
    for r in w.robots:
        w.admin.call("POST", f"/api/fleet/robots/{r.robot_id}/commands/resume", {}, ok=(200, 202, 409))
    w.settle("Q7_cancelled_on_the_way", tr, box, ("CANCELLED", ["CANCELLED"], "STORED", A2))


def test_q8_request_cancelled_with_the_box_on_the_robot_again(w):
    """The trip from the inspection is an ordinary Job: after a cancel with the box loaded, a person may let it be delivered."""
    tr, jobs, (box,) = w.inbound([B2])
    w.run(jobs, (box,))
    w.report(box, "REPACK")
    job = w.fetch([box])
    w.run([job], done=lambda s: any(c["status"] == "ONBOARD" for c in s[job]["containers"]))
    w.admin.call("POST", f"{TR}/{tr}/cancel", {"reason": "customer cancelled", "reasonCode": "CUSTOMER_CANCELLED"})
    # The robot has to stand still first; then the person chooses: deliver it after all, or take it off.
    harness.wait_for(lambda: w.admin.call("GET", f"{TR}/{tr}/cancellation")["status"] == "RECOVERING", 30, what="the robot stopped")
    w.admin.call("POST", f"{TR}/{tr}/cancellation/jobs/{job}/deliver", {})
    w.run([job])
    w.settle("Q8_cancelled_onboard_delivered", tr, box, ("COMPLETED", ["COMPLETED"], "STORED", B2))
