import math


class LidarMonitor:

    def __init__(self, clearance):
        self.clearance = clearance
        self.min_distance = None
        self.valid_count = 0

    def update(self, scan):

        distances = [
            r for r in scan.ranges
            if math.isfinite(r)
            and scan.range_min <= r <= scan.range_max
        ]

        self.valid_count = len(distances)

        if distances:
            self.min_distance = min(distances)
        else:
            self.min_distance = None

    def obstacle_detected(self):

        if self.min_distance is None:
            return True

        return self.min_distance <= self.clearance

    def segment_clearance(self, scan, dx, dy):

        minimum = math.inf

        length_squared = dx * dx + dy * dy

        for i, distance in enumerate(scan.ranges):

            if not math.isfinite(distance):
                continue

            if not scan.range_min <= distance <= scan.range_max:
                continue

            angle = scan.angle_min + i * scan.angle_increment

            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            if length_squared == 0:
                t = 0.0
            else:
                t = (x * dx + y * dy) / length_squared

                t = max(0.0, min(1.0, t))

            nearest_x = t * dx
            nearest_y = t * dy

            clearance = math.hypot(
                x - nearest_x,
                y - nearest_y
            )

            minimum = min(minimum, clearance)

        if math.isinf(minimum):
            return None

        return minimum
