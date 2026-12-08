#!/usr/bin/env python3
from __future__ import annotations

from typing import List
import ast

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from geometry_msgs.msg import PoseArray
from rcl_interfaces.msg import ParameterDescriptor


class HomographyTransform(Node):
    """Convert pixel coordinates (u, v) to table-plane (x, y) using a homography."""

    def __init__(self) -> None:
        super().__init__("homography_transform")

        dynamic = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("image_points", [], dynamic)
        self.declare_parameter("table_points", [], dynamic)
        self.declare_parameter("table_height", 0.75)
        self.declare_parameter("object_z_offset", 0.025)
        self.declare_parameter("input_topic", "/digital_twin/pixel_poses")
        self.declare_parameter("output_topic", "/digital_twin/object_poses")
        self.declare_parameter("output_frame_id", "world")
        self.declare_parameter("queue_size", 10)

        image_points = self._parse_points(self.get_parameter("image_points").value)
        table_points = self._parse_points(self.get_parameter("table_points").value)

        if len(image_points) != 4 or len(table_points) != 4:
            raise RuntimeError(
                "image_points and table_points must each contain 4 points. "
                f"Got image_points={len(image_points)} table_points={len(table_points)}"
            )

        self._H = self._compute_homography(image_points, table_points)
        self._table_height = float(self.get_parameter("table_height").value)
        self._object_z_offset = float(self.get_parameter("object_z_offset").value)
        self._output_frame_id = str(self.get_parameter("output_frame_id").value)
        self._queue_size = int(self.get_parameter("queue_size").value)

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)

        self._publisher = self.create_publisher(PoseArray, output_topic, self._queue_size)
        self.create_subscription(PoseArray, input_topic, self._on_pixels, self._queue_size)

        self.get_logger().info(
            "Homography transform ready. "
            f"Input: {input_topic} -> Output: {output_topic}"
        )

    def _parse_points(self, value) -> List[List[float]]:
        if isinstance(value, str):
            try:
                points = ast.literal_eval(value)
            except Exception as exc:
                raise RuntimeError(f"Failed to parse points string: {value}") from exc
        else:
            points = value

        if not points:
            return []

        # Support flat list [x0,y0,x1,y1,...]
        if points and isinstance(points[0], (int, float)):
            if len(points) % 2 != 0:
                raise RuntimeError("Point list length must be even.")
            return [[float(points[i]), float(points[i + 1])] for i in range(0, len(points), 2)]

        # Support nested list [[x0,y0], [x1,y1], ...]
        parsed = []
        for entry in points:
            if not isinstance(entry, (list, tuple)) or len(entry) != 2:
                raise RuntimeError("Each point must be a list [x, y].")
            parsed.append([float(entry[0]), float(entry[1])])
        return parsed

    def _compute_homography(self, src, dst) -> np.ndarray:
        A = []
        for (u, v), (x, y) in zip(src, dst):
            A.append([-u, -v, -1, 0, 0, 0, u * x, v * x, x])
            A.append([0, 0, 0, -u, -v, -1, u * y, v * y, y])
        A = np.asarray(A, dtype=float)
        _, _, Vt = np.linalg.svd(A)
        H = Vt[-1].reshape(3, 3)
        return H / H[2, 2]

    def _apply_homography(self, u: float, v: float) -> List[float]:
        vec = np.array([u, v, 1.0], dtype=float)
        mapped = self._H @ vec
        mapped /= mapped[2]
        return [float(mapped[0]), float(mapped[1])]

    def _on_pixels(self, msg: PoseArray) -> None:
        output = PoseArray()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = self._output_frame_id

        for pose in msg.poses:
            u = pose.position.x
            v = pose.position.y
            x, y = self._apply_homography(u, v)
            pose_out = pose
            pose_out.position.x = x
            pose_out.position.y = y
            pose_out.position.z = self._table_height + self._object_z_offset
            output.poses.append(pose_out)

        self._publisher.publish(output)


def main() -> None:
    rclpy.init()
    node = HomographyTransform()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
