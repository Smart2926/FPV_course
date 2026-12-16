import math

from fpv_course46.grid_map import GridMap
from fpv_course46.route_planning import path_statistics


def test_path_statistics():

    grid = GridMap(
        10, 10, 0.05, 0.0, 0.0, [0] * 100
    )

    path = [
        (0, 0),
        (1, 0),
        (2, 0),
        (3, 1),
        (3, 2),
        (2, 3)
    ]

    result = path_statistics(grid, path)

    assert result["horizontal_steps"] == 2
    assert result["vertical_steps"] == 1
    assert result["straight_steps"] == 3
    assert result["diagonal_steps"] == 2
    assert result["turn_count"] == 3

    assert math.isclose(
        result["raw_path_length_m"],
        0.05 * (3 + 2 * math.sqrt(2))
    )


def test_empty_path():

    grid = GridMap(
        10, 10, 0.05, 0.0, 0.0, [0] * 100
    )

    result = path_statistics(grid, [])

    assert result["straight_steps"] == 0
    assert result["diagonal_steps"] == 0
    assert result["turn_count"] == 0
    assert result["raw_path_length_m"] == 0
