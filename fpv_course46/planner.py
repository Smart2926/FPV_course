import heapq
import math


class Planner:

    def __init__(self, grid, blocked):
        self.grid = grid
        self.blocked = blocked
        self.expanded = 0

    def free(self, cell):
        return self.grid.inside(cell) and cell not in self.blocked

    def known(self, cell):
        if not self.grid.inside(cell):
            return False

        x, y = cell
        return self.grid.data[y * self.grid.width + x] != -1

    def neighbors(self, cell):
        x, y = cell

        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):

                if dx == 0 and dy == 0:
                    continue

                nxt = (x + dx, y + dy)

                if not self.free(nxt):
                    continue

                if dx and dy:
                    if not self.free((x + dx, y)) or not self.free((x, y + dy)):
                        continue

                cost = math.hypot(dx, dy)

                if not self.known(nxt):
                    cost *= 3

                yield nxt, cost

    def find_path(self, start, goal):
        self.expanded = 0

        if not self.free(start) or not self.free(goal):
            return []

        queue = [(0.0, start)]
        costs = {start: 0.0}
        parents = {}

        while queue:
            cost, cell = heapq.heappop(queue)

            if cost > costs[cell]:
                continue

            self.expanded += 1

            if cell == goal:
                path = [goal]

                while path[-1] != start:
                    path.append(parents[path[-1]])

                return path[::-1]

            for nxt, step in self.neighbors(cell):
                new_cost = cost + step

                if new_cost < costs.get(nxt, math.inf):
                    costs[nxt] = new_cost
                    parents[nxt] = cell

                    heapq.heappush(queue, (new_cost, nxt))

        return []

    def line_is_clear(self, start, end, known_only=False):

        def valid(cell):
            if not self.free(cell):
                return False

            if known_only and not self.known(cell):
                return False

            return True

        x, y = start
        gx, gy = end

        nx = abs(gx - x)
        ny = abs(gy - y)

        sx = 1 if gx > x else -1
        sy = 1 if gy > y else -1

        ix = 0
        iy = 0

        if not valid(start) or not valid(end):
            return False

        while ix < nx or iy < ny:

            left = (1 + 2 * ix) * ny
            right = (1 + 2 * iy) * nx

            if left == right:

                if not valid((x + sx, y)) or not valid((x, y + sy)):
                    return False

                x += sx
                y += sy
                ix += 1
                iy += 1

            elif left < right:
                x += sx
                ix += 1

            else:
                y += sy
                iy += 1

            if not valid((x, y)):
                return False

        return True

    def smooth_path(self, path):
        path = list(path)
        changed = True

        while changed:
            changed = False
            i = 0

            while i + 2 < len(path):

                if self.line_is_clear(
                    path[i],
                    path[i + 2],
                    known_only=True
                ):
                    del path[i + 1]
                    changed = True

                else:
                    i += 1

        return path
