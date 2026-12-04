import math

from warotrans_fleet.scan_fit_check import ScanFitMonitor, fit_ratio


class Box:
    """Walls of a 4 x 3 m room: x = 0, x = 4, y = 0, y = 3."""

    def distance_at(self, x, y):
        return min(abs(x), abs(4 - x), abs(y), abs(3 - y))


def _scan_from(x, y, yaw, n=180):
    """Beam ends (base frame) of a robot at (x, y, yaw) in the box."""
    pts = []
    for k in range(n):
        a = -math.pi + 2 * math.pi * k / n
        th = yaw + a
        dx, dy = math.cos(th), math.sin(th)
        ts = [t for t in (
            (0 - x) / dx if dx < 0 else math.inf, (4 - x) / dx if dx > 0 else math.inf,
            (0 - y) / dy if dy < 0 else math.inf, (3 - y) / dy if dy > 0 else math.inf) if t > 0]
        r = min(ts)
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def test_the_scan_fits_at_the_true_pose_and_not_at_a_pose_turned_round():
    pts = _scan_from(1.0, 1.0, 0.3)
    assert fit_ratio(Box(), 1.0, 1.0, 0.3, pts) > 0.95
    assert fit_ratio(Box(), 1.5, 1.2, 0.3 + math.pi, pts) < 0.3


def test_lost_only_after_several_bad_checks_and_ok_again_after_good_ones():
    m = ScanFitMonitor(min_ratio=0.35, bad_checks=3, good_checks=2, min_beams=10)
    assert m.observe(0.1, 100) is None
    assert m.observe(0.1, 100) is None
    assert m.observe(0.1, 100) == "LOST" and m.lost
    assert m.observe(0.9, 100) is None and m.lost
    assert m.observe(0.9, 100) == "OK" and not m.lost


def test_a_blocked_lidar_or_missing_scan_keeps_the_verdict():
    m = ScanFitMonitor(bad_checks=1, min_beams=40)
    assert m.observe(None, 0) is None
    assert m.observe(0.0, 12) is None and not m.lost


def test_a_new_operator_pose_is_judged_afresh():
    m = ScanFitMonitor(bad_checks=1, min_beams=1)
    assert m.observe(0.0, 5) == "LOST"
    m.reset()
    assert not m.lost
