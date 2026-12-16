import math

from types import SimpleNamespace
from fpv_course46.lidar_monitor import LidarMonitor


def make_scan(ranges, angle_min=0.0, angle_increment=0.1):

    return SimpleNamespace(
        ranges=ranges,
        range_min=0.08,
        range_max=10.0,
        angle_min=angle_min,
        angle_increment=angle_increment
    )


def test_safe_distance():

    monitor = LidarMonitor(0.7)
    monitor.update(make_scan([0.9, 1.5, 2.0]))

    assert monitor.min_distance == 0.9
    assert not monitor.obstacle_detected()


def test_obstacle():

    monitor = LidarMonitor(0.7)
    monitor.update(make_scan([0.5, 1.5, 2.0]))

    assert monitor.obstacle_detected()


def test_boundary():

    monitor = LidarMonitor(0.7)
    monitor.update(make_scan([0.7, 2.0]))

    assert monitor.obstacle_detected()


def test_invalid_measurements():

    monitor = LidarMonitor(0.7)

    monitor.update(make_scan([
        float("inf"),
        float("nan"),
        0.01,
        15.0,
        0.9
    ]))

    assert monitor.valid_count == 1
    assert monitor.min_distance == 0.9


def test_no_measurements():

    monitor = LidarMonitor(0.7)
    monitor.update(make_scan([]))

    assert monitor.obstacle_detected()


def test_segment_obstacle():

    monitor = LidarMonitor(0.7)

    scan = make_scan([1.0])

    distance = monitor.segment_clearance(
        scan, 0.5, 0.0
    )

    assert abs(distance - 0.5) < 0.000001


def test_segment_clear():

    monitor = LidarMonitor(0.7)

    scan = make_scan(
        [1.0],
        angle_min=math.pi / 2
    )

    distance = monitor.segment_clearance(
        scan, 0.5, 0.0
    )

    assert abs(distance - 1.0) < 0.000001


def test_segment_no_data():

    monitor = LidarMonitor(0.7)

    scan = make_scan([])

    assert monitor.segment_clearance(
        scan, 0.5, 0.0
    ) is None
