import math

from .grid_map import GridMap
from .planner import Planner


def build_targets(initial_x, initial_y, offsets):
    return [
        (initial_x - dx, initial_y - dy)
        for dx, dy in offsets
    ]


def extend_grid(grid, limit=10.5):
    r = grid.resolution

    left = max(
        0, math.ceil((grid.origin_x + limit) / r)
    )

    bottom = max(
        0, math.ceil((grid.origin_y + limit) / r)
    )

    right = max(
        0, math.ceil(
            (limit - grid.origin_x - grid.width * r) / r
        )
    )

    top = max(
        0, math.ceil(
            (limit - grid.origin_y - grid.height * r) / r
        )
    )

    width = grid.width + left + right
    height = grid.height + bottom + top

    data = [-1] * (width * height)

    for y in range(grid.height):
        old = y * grid.width
        new = (y + bottom) * width + left

        data[new:new + grid.width] = (
            grid.data[old:old + grid.width]
        )

    return GridMap(
        width,
        height,
        r,
        grid.origin_x - left * r,
        grid.origin_y - bottom * r,
        data
    )


def plan_segment(grid, start, goal, clearance, known_only=False):

    if known_only:
        grid = GridMap(
            grid.width,
            grid.height,
            grid.resolution,
            grid.origin_x,
            grid.origin_y,
            [
                100 if value == -1 else value
                for value in grid.data
            ]
        )

    blocked = grid.inflate(clearance)

    planner = Planner(grid, blocked)

    start_cell = grid.world_to_cell(*start)
    goal_cell = grid.world_to_cell(*goal)

    path = planner.find_path(
        start_cell,
        goal_cell
    )

    smooth = planner.smooth_path(path)

    return path, smooth, planner.expanded


def known_prefix(planner, path):

    if not path:
        return []

    if not planner.line_is_clear(
        path[0], path[0], known_only=True
    ):
        return []

    result = [path[0]]

    for cell in path[1:]:

        if not planner.line_is_clear(
            result[-1], cell, known_only=True
        ):
            break

        result.append(cell)

    return planner.smooth_path(result)


def path_statistics(grid, path):

    horizontal = 0
    vertical = 0
    diagonal = 0
    turns = 0
    previous = None

    for a, b in zip(path, path[1:]):

        dx = b[0] - a[0]
        dy = b[1] - a[1]

        if dx != 0 and dy == 0:
            horizontal += 1
        elif dx == 0 and dy != 0:
            vertical += 1
        elif dx != 0 and dy != 0:
            diagonal += 1

        direction = (dx, dy)

        if previous is not None and direction != previous:
            turns += 1

        previous = direction

    return {
        "horizontal_steps": horizontal,
        "vertical_steps": vertical,
        "straight_steps": horizontal + vertical,
        "diagonal_steps": diagonal,
        "turn_count": turns,
        "raw_path_points": len(path),
        "raw_path_length_m": path_length(grid, path)
    }


def smoothed_turn_count(path):

    turns = 0
    previous = None

    for a, b in zip(path, path[1:]):

        dx = b[0] - a[0]
        dy = b[1] - a[1]

        divisor = math.gcd(abs(dx), abs(dy))

        if divisor == 0:
            continue

        direction = (dx // divisor, dy // divisor)

        if previous is not None and direction != previous:
            turns += 1

        previous = direction

    return turns


def plan_step(grid, start, goal, clearance, metrics=None):

    grid = extend_grid(grid)

    blocked = grid.inflate(clearance)

    planner = Planner(grid, blocked)

    start_cell = grid.world_to_cell(*start)
    goal_cell = grid.world_to_cell(*goal)

    path = planner.find_path(
        start_cell,
        goal_cell
    )

    smooth = planner.smooth_path(path)

    known = known_prefix(
        planner,
        path
    )

    if metrics is not None:

        metrics.update(path_statistics(grid, path))

        metrics["smoothed_turn_count"] = (
            smoothed_turn_count(smooth)
        )

        metrics["known_turn_count"] = (
            smoothed_turn_count(known)
        )

    return grid, smooth, known, planner.expanded


def path_length(grid, path):

    length = 0.0

    for a, b in zip(path, path[1:]):

        ax, ay = grid.cell_to_world(a)
        bx, by = grid.cell_to_world(b)

        length += math.hypot(
            bx - ax,
            by - ay
        )

    return length
