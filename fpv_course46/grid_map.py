
import math


class GridMap:

    def __init__(self, width, height, resolution,
                 origin_x, origin_y, data):

        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.data = data

        if (
            width <= 0
            or height <= 0
            or resolution <= 0
            or len(data) != width * height
        ):
            raise ValueError("Invalid map")

    def world_to_cell(self, x, y):

        return (
            math.floor(
                (x - self.origin_x) / self.resolution
            ),
            math.floor(
                (y - self.origin_y) / self.resolution
            )
        )

    def cell_to_world(self, cell):

        x, y = cell

        return (
            self.origin_x + (x + 0.5) * self.resolution,
            self.origin_y + (y + 0.5) * self.resolution
        )

    def inside(self, cell):

        x, y = cell

        return (
            0 <= x < self.width
            and 0 <= y < self.height
        )

    def inflate(self, clearance):

        if clearance < 0:
            raise ValueError("Negative clearance")

        width = self.width
        height = self.height
        resolution = self.resolution

        radius = math.ceil(clearance / resolution) + 1

        spans = []

        for dy in range(-radius, radius + 1):

            offsets = []

            for dx in range(-radius, radius + 1):

                gap_x = max(abs(dx) - 1, 0) * resolution
                gap_y = max(abs(dy) - 1, 0) * resolution

                if (
                    (dx == 0 and dy == 0)
                    or math.hypot(gap_x, gap_y) < clearance
                ):
                    offsets.append(dx)

            if offsets:
                spans.append(
                    (dy, min(offsets), max(offsets))
                )

        rows = [[] for _ in range(height)]

        for y in range(height):

            x = 0

            while x < width:

                if self.data[y * width + x] < 65:
                    x += 1
                    continue

                start = x

                while (
                    x < width
                    and self.data[y * width + x] >= 65
                ):
                    x += 1

                end = x - 1

                for dy, left, right in spans:

                    yy = y + dy

                    if 0 <= yy < height:

                        rows[yy].append((
                            max(0, start + left),
                            min(width - 1, end + right)
                        ))

        blocked = set()

        edge = 0

        while (
            edge < width
            and edge * resolution < clearance
        ):
            edge += 1

        for y, intervals in enumerate(rows):

            if min(y, height - y - 1) * resolution < clearance:

                intervals.append((0, width - 1))

            elif edge:

                intervals.extend([
                    (0, edge - 1),
                    (width - edge, width - 1)
                ])

            if not intervals:
                continue

            intervals.sort()

            start, end = intervals[0]

            for left, right in intervals[1:]:

                if left <= end + 1:

                    end = max(end, right)

                else:

                    blocked.update(
                        (x, y)
                        for x in range(start, end + 1)
                    )

                    start = left
                    end = right

            blocked.update(
                (x, y)
                for x in range(start, end + 1)
            )

        return blocked
