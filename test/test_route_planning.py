from fpv_course46.grid_map import GridMap
from fpv_course46.planner import Planner

from fpv_course46.route_planning import (
    build_targets,
    known_prefix
)


def test_route46():

    offsets = [
        [5.8, 0.8],
        [8.2, 0.2],
        [8.0, -0.8],
        [5.2, -0.1],
        [5.0, 0.8]
    ]

    assert build_targets(0, 0, offsets) == [
        (-5.8, -0.8),
        (-8.2, -0.2),
        (-8.0, 0.8),
        (-5.2, 0.1),
        (-5.0, -0.8)
    ]


def test_initial_position():

    assert build_targets(
        2.0, 3.0, [[1.0, 2.0]]
    ) == [(1.0, 1.0)]


def test_known_prefix():

    grid = GridMap(
        10, 10, 0.1, 0, 0, [0] * 100
    )

    grid.data[24] = -1

    planner = Planner(
        grid,
        grid.inflate(0)
    )

    path = [
        (1, 2),
        (2, 2),
        (3, 2),
        (4, 2),
        (5, 2)
    ]

    assert known_prefix(planner, path) == [
        (1, 2),
        (3, 2)
    ]


def test_full_known_path():

    grid = GridMap(
        10, 10, 0.1, 0, 0, [0] * 100
    )

    planner = Planner(
        grid,
        grid.inflate(0)
    )

    path = [
        (1, 2),
        (2, 2),
        (3, 2)
    ]

    assert known_prefix(planner, path) == [
        (1, 2),
        (3, 2)
    ]


def test_unknown_start():

    grid = GridMap(
        10, 10, 0.1, 0, 0, [0] * 100
    )

    grid.data[21] = -1

    planner = Planner(
        grid,
        grid.inflate(0)
    )

    assert known_prefix(
        planner,
        [(1, 2), (2, 2)]
    ) == []
