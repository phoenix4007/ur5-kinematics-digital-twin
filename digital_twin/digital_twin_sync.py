#!/usr/bin/env python3
from __future__ import annotations

import time
from typing import Dict, List
import ast

import rclpy
from rclpy.node import Node

from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseArray


class DigitalTwinSync(Node):
    """Apply external object poses to Gazebo entities for digital-twin sync."""

    def __init__(self) -> None:
        super().__init__("digital_twin_sync")

        self.declare_parameter("set_entity_service", "/gazebo/set_entity_state")
        self.declare_parameter("entity_state_topic", "/digital_twin/entity_state")
        self.declare_parameter("pose_array_topic", "/digital_twin/object_poses")
        self.declare_parameter("model_names", ["cube_1", "cube_2", "cube_3"])
        self.declare_parameter("reference_frame", "world")
        self.declare_parameter("use_pose_array", True)
        self.declare_parameter("queue_size", 10)
        self.declare_parameter("request_timeout_sec", 1.0)
        self.declare_parameter("min_update_period_sec", 0.02)

        self._service_name = self.get_parameter("set_entity_service").value
        self._entity_state_topic = self.get_parameter("entity_state_topic").value
        self._pose_array_topic = self.get_parameter("pose_array_topic").value
        model_names_param = self.get_parameter("model_names").value
        self._model_names = self._normalize_model_names(model_names_param)
        self._reference_frame = self.get_parameter("reference_frame").value
        self._use_pose_array = bool(self.get_parameter("use_pose_array").value)
        self._queue_size = int(self.get_parameter("queue_size").value)
        self._request_timeout_sec = float(self.get_parameter("request_timeout_sec").value)
        self._min_update_period_sec = float(self.get_parameter("min_update_period_sec").value)

        self._last_update: Dict[str, float] = {}

        self._client = self.create_client(SetEntityState, self._service_name)
        self._service_check_timer = self.create_timer(1.0, self._check_service_ready)

        self.create_subscription(
            EntityState,
            self._entity_state_topic,
            self._entity_state_callback,
            self._queue_size,
        )

        if self._use_pose_array:
            self.create_subscription(
                PoseArray,
                self._pose_array_topic,
                self._pose_array_callback,
                self._queue_size,
            )

        self.get_logger().info(
            "Digital twin sync ready. "
            f"Service: {self._service_name} | "
            f"Entity topic: {self._entity_state_topic} | "
            f"PoseArray topic: {self._pose_array_topic}"
        )

    def _normalize_model_names(self, value) -> List[str]:
        if isinstance(value, list):
            return [str(name) for name in value]
        if isinstance(value, str):
            try:
                parsed = ast.literal_eval(value)
                if isinstance(parsed, list):
                    return [str(name) for name in parsed]
            except Exception:
                pass
            return [value]
        return [str(value)]

    def _check_service_ready(self) -> None:
        if self._client.service_is_ready():
            return
        self.get_logger().warn(
            f"Waiting for service {self._service_name} to become available...",
            throttle_duration_sec=5.0,
        )

    def _entity_state_callback(self, msg: EntityState) -> None:
        reference_frame = msg.reference_frame or self._reference_frame
        self._send_state(msg.name, msg.pose, reference_frame)

    def _pose_array_callback(self, msg: PoseArray) -> None:
        if not self._model_names:
            self.get_logger().warn("model_names is empty; ignoring PoseArray messages.")
            return

        if len(msg.poses) != len(self._model_names):
            self.get_logger().warn(
                "PoseArray size does not match model_names. "
                f"poses={len(msg.poses)} models={len(self._model_names)}"
            )
            return

        reference_frame = msg.header.frame_id or self._reference_frame
        for name, pose in zip(self._model_names, msg.poses):
            self._send_state(name, pose, reference_frame)

    def _send_state(self, name, pose, reference_frame: str) -> None:
        if not name:
            self.get_logger().warn("Received an empty entity name; ignoring.")
            return

        now = time.time()
        last_time = self._last_update.get(name, 0.0)
        if now - last_time < self._min_update_period_sec:
            return

        if not self._client.service_is_ready():
            self.get_logger().warn(
                f"Service {self._service_name} not ready. Dropping update for {name}.",
                throttle_duration_sec=2.0,
            )
            return

        request = SetEntityState.Request()
        request.state = EntityState(name=name, pose=pose, reference_frame=reference_frame)

        future = self._client.call_async(request)
        future.add_done_callback(lambda _: None)

        self._last_update[name] = now


def main() -> None:
    rclpy.init()
    node = DigitalTwinSync()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
