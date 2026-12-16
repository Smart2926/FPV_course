import argparse
import json
import math
from pathlib import Path
from .grid_map import GridMap
from .planner import Planner


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config/variant46.json")
    parser.add_argument("--obstacle", action="store_true")
    args = parser.parse_args()
    config = json.loads(Path(args.config).read_text())
    width, height = 130, 80
    data = [0] * (width * height)
    grid = GridMap(width, height, 0.1, -11.05, -4.05, data)
    if args.obstacle:
        for y in range(35, 43):
            for x in range(88, 94):
                data[y * width + x] = 100
    planner = Planner(grid, grid.inflate(config["clearance_m"]))
    start = (0.0, 0.0)
    total = 0.0
    for i, (dx, dy) in enumerate(config["offsets"], 1):
        goal = (-dx, -dy)
        raw = planner.find_path(grid.world_to_cell(*start), grid.world_to_cell(*goal))
        if not raw:
            raise RuntimeError(f"P{i}: no path")
        path = planner.smooth_path(raw)
        points = [grid.cell_to_world(c) for c in path]
        length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        total += length
        print(f"P{i}: raw={len(raw)}, smooth={len(path)}, expanded={planner.expanded}, length={length:.3f} m")
        start = goal
    print(f"Total: {total:.3f} m")


if __name__ == "__main__":
    main()
