import math
import rclpy

from .plan_test import PlanningTestNode


class ExtendedPlanningTestNode(PlanningTestNode):

    def map_callback(self, message):
        info = message.info

        resolution = info.resolution
        width = info.width
        height = info.height

        origin_x = info.origin.position.x
        origin_y = info.origin.position.y

        left = max(
            0, math.ceil((origin_x + 10.5) / resolution)
        )

        bottom = max(
            0, math.ceil((origin_y + 10.5) / resolution)
        )

        right = max(
            0, math.ceil(
                (10.5 - origin_x - width * resolution)
                / resolution
            )
        )

        top = max(
            0, math.ceil(
                (10.5 - origin_y - height * resolution)
                / resolution
            )
        )

        new_width = width + left + right
        new_height = height + bottom + top

        data = [-1] * (new_width * new_height)

        for y in range(height):
            old_index = y * width

            new_index = (
                (y + bottom) * new_width + left
            )

            data[new_index:new_index + width] = (
                message.data[old_index:old_index + width]
            )

        info.width = new_width
        info.height = new_height

        info.origin.position.x -= left * resolution
        info.origin.position.y -= bottom * resolution

        message.data = data

        self.map = message


def main():
    rclpy.init()

    node = ExtendedPlanningTestNode()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
