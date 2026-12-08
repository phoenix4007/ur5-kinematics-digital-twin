# Digital Twin for UR5 Table Scene (Gazebo + ROS 2)

> In this repository the files live in `digital_twin/`. Paths below (`pick_place_exercise/...`) are where they go when installed into the `pick_place_exercise` package of the base workspace (see the top-level README).

This document describes the digital twin setup implemented in this repo. It covers the Gazebo world, overhead camera placement, the ROS 2 synchronization node that updates object poses, and how to mirror real-world object motion in simulation.

**Summary**
1. The simulated environment is `pick_place_exercise/worlds/ur5_simple.world`, which includes the UR5, table, bins, and three cubes.
2. An overhead camera model was added above the table and publishes ROS image topics.
3. A ROS 2 homography node maps pixel detections to table (x, y) coordinates.
4. A ROS 2 sync node (`digital_twin_sync`) updates Gazebo models via `/gazebo/set_entity_state`.

## Environment Overview
**World file**
- `pick_place_exercise/worlds/ur5_simple.world`
- Table top size: `1.2 x 0.8 x 0.05` meters.
- Table pose: `x=1.1, y=0.0, z=0.0, yaw=1.5708`.
- Table top center: `x=1.1, y=0.0, z=0.75`.
- Objects on the table: `cube_1`, `cube_2`, `cube_3` (now non-static so their pose can be updated).

**Overhead camera model (Gazebo)**
- Added as model `overhead_camera` in `pick_place_exercise/worlds/ur5_simple.world`.
- Pose: `x=1.1, y=0.0, z=2.0, roll=0, pitch=-1.5708, yaw=0`.
- This places the camera `1.25 m` above the table surface (table top at `z=0.75`).
- Horizontal FOV: `1.047 rad` (60°).
- Resolution: `1280 x 720`.
- Topics:
  - ` /overhead_camera/image_raw`
  - ` /overhead_camera/camera_info`
- Frame: `overhead_camera_link`.

## Digital Twin Sync Node
**Node**
- Package: `pick_place_exercise`
- Executable: `digital_twin_sync`
- Source: `pick_place_exercise/pick_place_exercise/digital_twin_sync.py`

**Purpose**
- Receives object poses computed from the real camera.
- Updates Gazebo object models using `/gazebo/set_entity_state`.

**Topics**
- ` /digital_twin/object_poses` (`geometry_msgs/PoseArray`)
  - Used for batch updates in a fixed order.
  - Order is controlled by parameter `model_names`.
- ` /digital_twin/entity_state` (`gazebo_msgs/EntityState`)
  - Used for per-object updates by name.

**Launch file**
- `pick_place_exercise/launch/digital_twin_sync.launch.py`

**Parameters**
- `model_names`: list of model names, default `['cube_1','cube_2','cube_3']`
- `reference_frame`: default `world`
- `use_pose_array`: default `true`
- `pose_array_topic`: default `/digital_twin/object_poses`
- `entity_state_topic`: default `/digital_twin/entity_state`

## Real Camera Setup (Physical World)
**Goal**
- Mount a real camera above the table, aligned so that the optical axis is perpendicular to the table plane and centered on the table.
- Use the known camera-to-table distance and known object size to compute object poses in table/world coordinates.

**Recommended physical placement**
1. Align the camera so that its optical axis points straight down.
2. Center the camera on the table top center.
3. Match the Gazebo camera height:
   - Table top is at `z=0.75` in simulation.
   - Gazebo camera is at `z=2.0`.
   - Physical camera should be `1.25 m` above the real table surface.
4. Make sure the camera sees all four corners of the table.

**Calibration steps**
1. Calibrate intrinsic parameters (`fx`, `fy`, `cx`, `cy`) using a checkerboard.
2. Define a table frame:
   - X axis along the long edge of the table.
   - Y axis along the short edge.
   - Z axis pointing upward from the table surface.
3. Place 4 reference points on the table (corners).
4. Detect those 4 reference points in the camera image.
5. Compute a planar homography from image pixels → table plane (x, y).

**Planar Homography (2D on table)**
- Use the four table corners to compute the homography.
- This gives stable 2D positions on the table plane.
- Then set `z = table_height + object_offset` to place the object in 3D.

## Homography Transform Node
**Node**
- Package: `pick_place_exercise`
- Executable: `homography_transform`
- Source: `pick_place_exercise/pick_place_exercise/homography_transform.py`

**Purpose**
- Converts pixel detections to table-plane coordinates using a 4‑point homography.
- Publishes the result as `PoseArray` for `digital_twin_sync`.

**Input/Output**
- Input: `geometry_msgs/PoseArray` on `/digital_twin/pixel_poses`
  - `position.x = u`, `position.y = v` (pixel coordinates).
- Output: `geometry_msgs/PoseArray` on `/digital_twin/object_poses`
  - `position.x/y` are in meters on the table plane.
  - `position.z = table_height + object_z_offset`.

**Launch file**
- `pick_place_exercise/launch/homography_transform.launch.py`

**Parameters**
- `image_points`: 4 pixel corner points `[u0,v0,u1,v1,u2,v2,u3,v3]`
- `table_points`: 4 table-plane points in meters `[x0,y0,x1,y1,x2,y2,x3,y3]`
- `table_height`: table top height in world frame
- `object_z_offset`: object center offset above table

**Default table geometry (this world)**
- Table top size: `1.2 x 0.8 m`
- Table center: `(1.1, 0.0, 0.75)`
- Table yaw: `1.5708 rad` (90° about Z)
- Local corners (relative to table center, before yaw):
  - `( +0.6, +0.4 )`
  - `( +0.6, -0.4 )`
  - `( -0.6, -0.4 )`
  - `( -0.6, +0.4 )`
- World corners after yaw = 90°:
  - `(1.1 - 0.4, 0.0 + 0.6)`
  - `(1.1 + 0.4, 0.0 + 0.6)`
  - `(1.1 + 0.4, 0.0 - 0.6)`
  - `(1.1 - 0.4, 0.0 - 0.6)`

Adjust these if your physical table differs.

## Step-by-Step Usage
1. Build the workspace (inside the Docker container or on host):
   - `colcon build --merge-install --symlink-install --packages-select pick_place_exercise`
2. Launch the Gazebo simulation with the table and overhead camera:
   - `ros2 launch pick_place_exercise ur_sim_warehouse.launch.py`
3. Start the homography node (use your measured corner pixels):
   - `ros2 launch pick_place_exercise homography_transform.launch.py image_points:=[u0,v0,u1,v1,u2,v2,u3,v3] table_points:=[x0,y0,x1,y1,x2,y2,x3,y3]`
4. Start the digital twin sync node:
   - `ros2 launch pick_place_exercise digital_twin_sync.launch.py`
5. Publish pixel detections from your vision pipeline:
   - Publish `PoseArray` to `/digital_twin/pixel_poses`

**Example pixel input**
```bash
ros2 topic pub /digital_twin/pixel_poses geometry_msgs/PoseArray \\
"{header: {frame_id: 'overhead_camera_link'}, poses: [
  {position: {x: 640, y: 360, z: 0.0}, orientation: {w: 1.0}},
  {position: {x: 700, y: 400, z: 0.0}, orientation: {w: 1.0}},
  {position: {x: 600, y: 300, z: 0.0}, orientation: {w: 1.0}}
]}"
```

## Cautions and Notes
1. Coordinate frames must match between real-world computation and simulation.
2. The homography relies on accurate corner detection. Recompute if the camera moves.
3. The objects are non-static in Gazebo so pose updates will be accepted. If you set them back to static, `/gazebo/set_entity_state` may not visually move them.
4. If the objects fall due to gravity when updated, ensure you publish valid table-height Z values (`z=0.80` is centered for `0.05 m` cubes on a `0.75 m` table).
5. The ROS 2 service `/gazebo/set_entity_state` must be available. The sync node logs warnings if it is not ready.

## What You Need to Implement on the Real Camera Side
1. Detect objects and output their image coordinates.
2. Detect the 4 table corners in pixel coordinates.
3. Compute a homography `H` mapping image pixels to the table plane.
4. Apply `H` to each object’s pixel center to get table `(x, y)` in meters.
5. Publish pixel detections to `/digital_twin/pixel_poses` for `homography_transform`.

## Files Changed/Added
- `pick_place_exercise/worlds/ur5_simple.world` (overhead camera, cubes made non-static)
- `pick_place_exercise/pick_place_exercise/digital_twin_sync.py` (new sync node)
- `pick_place_exercise/pick_place_exercise/homography_transform.py` (new homography node)
- `pick_place_exercise/launch/digital_twin_sync.launch.py` (new launch)
- `pick_place_exercise/launch/homography_transform.launch.py` (new launch)
- `pick_place_exercise/setup.py` (entry point)
- `pick_place_exercise/package.xml` (dependencies)

## Verification Log
Date: 2026-02-03
1. Container start: `ur5sim` was already running.
2. Build: `colcon build --merge-install --symlink-install --packages-select pick_place_exercise` completed.
3. Launch (headless): `ros2 launch pick_place_exercise ur_sim_warehouse.launch.py gazebo_gui:=false`
   - `gzserver` failed with `Address already in use` (another Gazebo instance likely bound to the default port).
4. Homography node: `ros2 run pick_place_exercise homography_transform --ros-args -p image_points:=[...] -p table_points:=[...]`
   - Node started successfully and logged readiness.

Notes:
- GUI verification depends on X11 forwarding and host display configuration.
- If Gazebo GUI fails, run `gzserver` only for headless verification.
- If `Address already in use` appears, stop any existing Gazebo instances before launching.
