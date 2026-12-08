#!/usr/bin/env python3
import math
import sys
from typing import List, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from trajectory_msgs.msg import JointTrajectoryPoint

# UR5 DH parameters (a, alpha, d, theta_offset) with theta measured from zero configuration
UR5_DH = [
    (0.0,        math.pi / 2, 0.089159, 0.0),
    (-0.425,     0.0,         0.0,      0.0),
    (-0.39225,   0.0,         0.0,      0.0),
    (0.0,        math.pi / 2, 0.10915,  0.0),
    (0.0,       -math.pi / 2, 0.09465,  0.0),
    (0.0,        0.0,         0.0823,   0.0),
]

DEFAULT_JOINTS = [0.0, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0]

JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


def dh_transform(a, alpha, d, theta):
    ca, sa = math.cos(alpha), math.sin(alpha)
    ct, st = math.cos(theta), math.sin(theta)
    return [
        [ct, -st * ca,  st * sa,  a * ct],
        [st,  ct * ca, -ct * sa,  a * st],
        [0,   sa,       ca,       d],
        [0,   0,        0,        1],
    ]


def matmul(a, b):
    out = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            out[i][j] = sum(a[i][k] * b[k][j] for k in range(4))
    return out


def rot_to_quat(r):
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (r[2][1] - r[1][2]) / s
        y = (r[0][2] - r[2][0]) / s
        z = (r[1][0] - r[0][1]) / s
    elif (r[0][0] > r[1][1]) and (r[0][0] > r[2][2]):
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2
        w = (r[2][1] - r[1][2]) / s
        x = 0.25 * s
        y = (r[0][1] + r[1][0]) / s
        z = (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2
        w = (r[0][2] - r[2][0]) / s
        x = (r[0][1] + r[1][0]) / s
        y = 0.25 * s
        z = (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2
        w = (r[1][0] - r[0][1]) / s
        x = (r[0][2] + r[2][0]) / s
        y = (r[1][2] + r[2][1]) / s
        z = 0.25 * s
    return (x, y, z, w)


def compute_fk(joints: List[float]):
    """Compute FK using the DH table and return (position, quaternion)."""
    t = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    for (a, alpha, d, offset), q in zip(UR5_DH, joints):
        t = matmul(t, dh_transform(a, alpha, d, q + offset))
    pos = (t[0][3], t[1][3], t[2][3])
    rot = [
        [t[0][0], t[0][1], t[0][2]],
        [t[1][0], t[1][1], t[1][2]],
        [t[2][0], t[2][1], t[2][2]],
    ]
    quat = rot_to_quat(rot)
    return pos, quat


class FKIKNode(Node):
    def __init__(self):
        super().__init__("fk_ik_demo")
        self.action_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
        )
        self.fk_client = self.create_client(GetPositionFK, "/compute_fk")
        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")

    # --------------------
    # Trajectory sending
    # --------------------
    def send_joint_goal(self, joints: List[float], duration: float = 3.0) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = joints
        pt.time_from_start.sec = int(duration)
        pt.time_from_start.nanosec = int((duration - int(duration)) * 1e9)
        goal.trajectory.points.append(pt)

        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Trajectory action server not available")
            return False

        self.get_logger().info(f"Sending joint goal: {joints}")
        future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected by FollowJointTrajectory")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result
        self.get_logger().info(f"FollowJointTrajectory result error_code: {result.error_code}")
        return True

    # --------------------
    # Optional: query MoveIt FK for a given joint vector
    # --------------------
    def query_moveit_fk(self, joints: List[float]) -> Optional[GetPositionFK.Response]:
        if not self.fk_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn("MoveIt FK service /compute_fk not available")
            return None

        req = GetPositionFK.Request()
        req.header.frame_id = "base_link"
        req.fk_link_names = ["tool0"]
        req.robot_state.joint_state.name = JOINT_NAMES
        req.robot_state.joint_state.position = joints

        future = self.fk_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        res = future.result()
        if not res or res.error_code.val != 1 or not res.pose_stamped:
            self.get_logger().warn(
                f"MoveIt FK query failed: {res.error_code.val if res else 'no response'}"
            )
            return None

        pose = res.pose_stamped[0].pose
        self.get_logger().info(
            "MoveIt FK pose: pos=(%.4f, %.4f, %.4f), quat=(%.4f, %.4f, %.4f, %.4f)"
            % (
                pose.position.x,
                pose.position.y,
                pose.position.z,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z,
                pose.orientation.w,
            )
        )
        return res

    # --------------------
    # FK demo
    # --------------------
    def run_fk(self, joints: Optional[List[float]] = None):
        """Run FK for the given joints, send them, and print FK at the end."""
        if joints is None:
            joints = DEFAULT_JOINTS

        self.get_logger().info(f"Running FK with joints: {joints}")

        # FK via DH
        pos, quat = compute_fk(joints)
        self.get_logger().info(f"FK (DH) pose: pos={pos}, quat={quat}")

        # Send trajectory
        ok = self.send_joint_goal(joints, duration=3.0)
        self.get_logger().info(f"Trajectory sent (FK): {ok}")

        # Print FK again (same math, but this is the "executed" config)
        pos2, quat2 = compute_fk(joints)
        self.get_logger().info(f"FK (DH) for executed joints: pos={pos2}, quat={quat2}")

        # Optionally also print MoveIt FK if available
        self.query_moveit_fk(joints)

    # --------------------
    # IK demo
    # --------------------
    def run_ik(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0):
        """
        Run IK to move from the default pose by offsets (dx, dy, dz) in base_link frame.
        1. Get FK pose for DEFAULT_JOINTS (via MoveIt or DH as fallback).
        2. Add (dx, dy, dz).
        3. Call MoveIt IK.
        4. Send resulting joints.
        5. Print IK solution and FK of that solution.
        """
        self.get_logger().info(
            f"Running IK with offsets: dx={dx}, dy={dy}, dz={dz} (from DEFAULT_JOINTS pose)"
        )

        # --- Step 1: base pose (default joints) ---
        target_pose = None

        # Prefer MoveIt FK for consistency with planning scene
        if self.fk_client.wait_for_service(timeout_sec=3.0):
            fk_req = GetPositionFK.Request()
            fk_req.header.frame_id = "base_link"
            fk_req.fk_link_names = ["tool0"]
            fk_req.robot_state.joint_state.name = JOINT_NAMES
            fk_req.robot_state.joint_state.position = DEFAULT_JOINTS
            fk_future = self.fk_client.call_async(fk_req)
            rclpy.spin_until_future_complete(self, fk_future, timeout_sec=3.0)
            fk_res = fk_future.result()
            if fk_res and fk_res.error_code.val == 1 and fk_res.pose_stamped:
                pose = fk_res.pose_stamped[0].pose
                target_pose = (
                    pose.position.x + dx,
                    pose.position.y + dy,
                    pose.position.z + dz,
                    pose.orientation.x,
                    pose.orientation.y,
                    pose.orientation.z,
                    pose.orientation.w,
                )

        # Fallback: use DH FK if MoveIt FK is not available
        if target_pose is None:
            self.get_logger().warn(
                "MoveIt FK unavailable or failed, using DH FK for initial pose"
            )
            fk_pos, fk_quat = compute_fk(DEFAULT_JOINTS)
            target_pose = (
                fk_pos[0] + dx,
                fk_pos[1] + dy,
                fk_pos[2] + dz,
                fk_quat[0],
                fk_quat[1],
                fk_quat[2],
                fk_quat[3],
            )

        self.get_logger().info(f"IK target pose (in base_link): {target_pose}")

        # --- Step 2: call MoveIt IK ---
        if not self.ik_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("IK service /compute_ik not available")
            return

        req = GetPositionIK.Request()
        req.ik_request.group_name = "ur5_arm"
        req.ik_request.pose_stamped.header.frame_id = "base_link"
        req.ik_request.pose_stamped.pose.position.x = target_pose[0]
        req.ik_request.pose_stamped.pose.position.y = target_pose[1]
        req.ik_request.pose_stamped.pose.position.z = target_pose[2]
        req.ik_request.pose_stamped.pose.orientation.x = target_pose[3]
        req.ik_request.pose_stamped.pose.orientation.y = target_pose[4]
        req.ik_request.pose_stamped.pose.orientation.z = target_pose[5]
        req.ik_request.pose_stamped.pose.orientation.w = target_pose[6]
        req.ik_request.timeout.sec = 1

        # Optional: you can seed IK with DEFAULT_JOINTS to bias the solution
        req.ik_request.robot_state.joint_state.name = JOINT_NAMES
        req.ik_request.robot_state.joint_state.position = DEFAULT_JOINTS

        future = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()

        if res is None:
            self.get_logger().error("IK failed: no response from service")
            return
        if res.error_code.val != 1 or not res.solution.joint_state.name:
            self.get_logger().error(f"IK failed with error_code: {res.error_code.val}")
            return

        # --- Step 3: extract joints in correct order ---
        joints = []
        for name in JOINT_NAMES:
            idx = res.solution.joint_state.name.index(name)
            joints.append(res.solution.joint_state.position[idx])

        self.get_logger().info(f"IK solution joints: {joints}")

        # --- Step 4: send trajectory ---
        ok = self.send_joint_goal(joints, duration=3.0)
        self.get_logger().info(f"Trajectory sent (IK): {ok}")

        # --- Step 5: print FK of IK solution (using DH and optionally MoveIt) ---
        fk_pos, fk_quat = compute_fk(joints)
        self.get_logger().info(
            f"FK (DH) of IK solution: pos={fk_pos}, quat={fk_quat}"
        )

        self.query_moveit_fk(joints)


def print_usage():
    print(
        "Usage:\n"
        "  FK (default joints):\n"
        "    ros2 run ros2srrc_execution fk_ik_demo.py fk\n"
        "\n"
        "  FK (custom joints, 6 values in radians):\n"
        "    ros2 run ros2srrc_execution fk_ik_demo.py fk q1 q2 q3 q4 q5 q6\n"
        "\n"
        "  IK (offsets from default pose in base_link, meters):\n"
        "    ros2 run ros2srrc_execution fk_ik_demo.py ik [dx dy dz]\n"
        "  Examples:\n"
        "    ros2 run ros2srrc_execution fk_ik_demo.py ik        # no offset\n"
        "    ros2 run ros2srrc_execution fk_ik_demo.py ik 0.1 0 0  # +10 cm in X\n"
        "    ros2 run ros2srrc_execution fk_ik_demo.py ik 0 0.1 0  # +10 cm in Y\n"
        "    ros2 run ros2srrc_execution fk_ik_demo.py ik 0 0 0.1  # +10 cm in Z\n"
    )


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ("fk", "ik"):
        print_usage()
        sys.exit(1)

    mode = sys.argv[1]

    # ---- Parse arguments for FK / IK ----
    joints_for_fk: Optional[List[float]] = None
    dx = dy = dz = 0.0

    if mode == "fk":
        # fk           -> use DEFAULT_JOINTS
        # fk q1..q6    -> use provided joints
        if len(sys.argv) == 2:
            joints_for_fk = DEFAULT_JOINTS
        elif len(sys.argv) == 8:
            try:
                joints_for_fk = [float(sys.argv[i]) for i in range(2, 8)]
            except ValueError:
                print("Error: FK joint values must be valid floats (radians).")
                print_usage()
                sys.exit(1)
        else:
            print("Error: FK expects either 0 or 6 joint values.")
            print_usage()
            sys.exit(1)

    elif mode == "ik":
        # ik           -> dx=dy=dz=0.0
        # ik dx dy dz  -> use provided offsets
        if len(sys.argv) == 2:
            dx = dy = dz = 0.0
        elif len(sys.argv) == 5:
            try:
                dx = float(sys.argv[2])
                dy = float(sys.argv[3])
                dz = float(sys.argv[4])
            except ValueError:
                print("Error: IK offsets dx, dy, dz must be valid floats (meters).")
                print_usage()
                sys.exit(1)
        else:
            print("Error: IK expects 0 or 3 offset values (dx dy dz).")
            print_usage()
            sys.exit(1)

    rclpy.init()
    node = FKIKNode()
    try:
        if mode == "fk":
            node.run_fk(joints_for_fk)
        else:
            node.run_ik(dx, dy, dz)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
