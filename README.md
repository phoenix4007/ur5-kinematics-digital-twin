# UR5 Kinematics and a Camera-Driven Digital Twin (ROS 2 + Gazebo)

Two pieces of work on a simulated UR5 arm with a Robotiq 2F-85 gripper, built with ROS 2 Humble, MoveIt 2 and Gazebo Classic. They were the groundwork for my final-year project on [vision-language-action control of a UR5](https://github.com/phoenix4007/ur5-smolvla).

1. **Forward and inverse kinematics:**
   - forward kinematics written from the UR5's Denavit–Hartenberg parameters and cross-checked against MoveIt's FK service
   - inverse kinematics through MoveIt for Cartesian targets
   - both executed as joint trajectories on the simulated arm
2. **A digital twin of a tabletop scene:**
   - an overhead camera in Gazebo
   - a homography node that maps camera pixels to table coordinates
   - a sync node that moves the Gazebo objects to match the real objects' positions

## 1. Forward and inverse kinematics

`fk_ik/fk_ik_demo.py` is a ROS 2 (rclpy) node with two modes.

| Mode | What it does |
|---|---|
| `fk [q1 … q6]` | Computes the end-effector pose from the DH table (own implementation: homogeneous transforms and rotation-to-quaternion), sends the joint goal to `/joint_trajectory_controller`, and compares the result with MoveIt's `/compute_fk` |
| `ik [dx dy dz]` | Takes the pose of the default configuration, offsets it by (dx, dy, dz) in `base_link`, solves with MoveIt's `/compute_ik`, executes the joint solution and prints the FK of the result as a check |

UR5 DH parameters used (a, α, d):

| Joint | a (m) | α (rad) | d (m) |
|---|---|---|---|
| 1 | 0 | π/2 | 0.089159 |
| 2 | −0.425 | 0 | 0 |
| 3 | −0.39225 | 0 | 0 |
| 4 | 0 | π/2 | 0.10915 |
| 5 | 0 | −π/2 | 0.09465 |
| 6 | 0 | 0 | 0.0823 |

```bash
# with a MoveIt 2 + Gazebo UR5 launch running (see Setup)
python3 fk_ik/fk_ik_demo.py fk                          # default pose
python3 fk_ik/fk_ik_demo.py fk 0 -1.57 1.57 -1.57 -1.57 0
python3 fk_ik/fk_ik_demo.py ik 0.0 0.0 0.1              # move 10 cm up
```

More detail: [`fk_ik/README.md`](fk_ik/README.md).

## 2. Digital twin

```mermaid
flowchart LR
    A["Overhead camera<br/>(real or Gazebo)"] --> B["Object detections<br/>pixel (u, v)"]
    B --> C["homography_transform<br/>4-point table homography"]
    C --> D["/digital_twin/object_poses<br/>PoseArray in metres"]
    D --> E["digital_twin_sync<br/>/gazebo/set_entity_state"]
    E --> F["Gazebo scene<br/>matches the real table"]
```

- **`worlds/ur5_simple.world`:** the UR5, a 1.2 × 0.8 m table, bins and three movable cubes, plus an overhead camera (1280 × 720, 60° field of view) 1.25 m above the table.
- **`homography_transform.py`:** converts pixel detections to table-plane (x, y) from four corner correspondences, then sets z from the table height and object size.
- **`digital_twin_sync.py`:** moves the Gazebo models to the incoming poses, so the simulation mirrors the real scene.

Calibration, topics and parameters: [`digital_twin/README.md`](digital_twin/README.md).

## Setup

These files plug into an existing ROS 2 Humble UR5 workspace. I used JdeRobot's [IndustrialRobots](https://github.com/JdeRobot/IndustrialRobots) (UR5 + Robotiq models and the `pick_place_exercise` package), which builds on IFRA-Cranfield's [ros2_SimRealRobotControl](https://github.com/IFRA-Cranfield/ros2_SimRealRobotControl).

1. Install ROS 2 Humble, MoveIt 2, Gazebo Classic and `ros2_control`. Then build the base workspace by following its README.
2. Copy `digital_twin/*.py` into `pick_place_exercise/pick_place_exercise/`, `digital_twin/launch/*` into `pick_place_exercise/launch/` and `digital_twin/worlds/ur5_simple.world` into `pick_place_exercise/worlds/`. Then register the two nodes as console scripts in `setup.py` and rebuild with `colcon build`.
3. Launch the simulation, then run the FK/IK node or the digital-twin launch files:
   ```bash
   ros2 launch pick_place_exercise homography_transform.launch.py
   ros2 launch pick_place_exercise digital_twin_sync.launch.py
   ```

Tips for driving Gazebo, RViz and MoveIt: [`docs/SIM_NAVIGATION.md`](docs/SIM_NAVIGATION.md).

## Credits

Simulation models and the base workspace come from JdeRobot's IndustrialRobots and IFRA-Cranfield's ros2_SimRealRobotControl. The kinematics node, the digital-twin nodes, the world changes and the documentation in this repository are my own work.
