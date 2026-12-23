"""The Pi's load as evidence: an event when it becomes overloaded and when it is normal again, nothing in between."""

from warotrans_evidence_agent.load import LoadWatch, cpu_times, process_name


class Proc:
    """A fake /proc: the CPU runs at `busy` % for each 5 s step (4 cores = 2000 jiffies)."""

    def __init__(self, tmp_path):
        self.root, self.busy, self.idle, self.node = tmp_path, 0, 0, 0
        (tmp_path / "42").mkdir()
        (tmp_path / "42" / "cmdline").write_text("/usr/bin/python3\0/opt/x/recovery_guard\0--ros-args\0")
        (tmp_path / "loadavg").write_text("9.50 8.00 7.00 5/300 999\n")
        (tmp_path / "temp").write_text("71250\n")
        self.step(0)

    def step(self, percent):
        self.busy += 20 * percent
        self.idle += 2000 - 20 * percent
        self.node += 500 if percent > 90 else 0
        (self.root / "stat").write_text(f"cpu  {self.busy} 0 0 {self.idle} 0 0 0 0 0 0\ncpu0 1 1 1 1\n")
        (self.root / "42" / "stat").write_text(f"42 (python3) R 1 1 1 0 -1 0 0 0 0 0 {self.node} 0 0 0 20 0 1 0 1 1")


def test_an_overload_is_reported_once_with_the_busiest_process_and_then_its_end(tmp_path):
    p = Proc(tmp_path)
    w = LoadWatch(root=str(tmp_path), thermal=str(tmp_path / "temp"))
    out = []
    for k, percent in enumerate([0, 60, 97, 40, 98, 99, 100, 97, 50, 40, 30]):
        p.step(percent)
        ev = w.sample(5.0 * k)
        if ev:
            out.append((k, ev))
    assert [k for k, _ in out] == [5, 9]                       # the single 97 % sample was only a burst
    assert out[0][1]["overload"] and out[0][1]["cpuPercent"] == 99.0 and out[0][1]["load1"] == 9.5
    assert out[0][1]["tempC"] == 71.2
    assert out[0][1]["top"] == [{"process": "recovery_guard", "cpuPercentOfOneCore": 100}]
    assert out[1][1] == {"overload": False, "cpuPercent": 40.0, "load1": 9.5, "tempC": 71.2,
                         "cores": out[1][1]["cores"], "peakPercent": 100.0, "lastedS": 20.0}


def test_no_proc_means_no_reading(tmp_path):
    w = LoadWatch(root=str(tmp_path / "missing"))
    assert w.sample(0.0) is None and w.sample(5.0) is None and w.reading == {}
    assert cpu_times("") is None


def test_a_python_node_is_named_by_its_script():
    assert process_name("python3", ["/usr/bin/python3", "-u", "/x/robot_gateway"]) == "robot_gateway"
    assert process_name("planner_server", ["/opt/planner_server"]) == "planner_server"
