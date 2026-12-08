# Playing with the simulation

## Before you start
- Use a sourced shell (`docker exec -it industrial_gui bash -lc "exec bash"`).
- Recommended launch (headless GUI off): `ros2 launch ros2srrc_launch moveit2_robot.launch.py gui:=false`
- For full GUI, run with X11 as described in `DOCKER_USAGE.md` and drop `gui:=false` so Gazebo+RViz open.

## Gazebo tips
- Camera: left-drag to orbit, right-drag to pan, scroll to zoom. Middle-drag to translate.
- Pause/step: space toggles pause; `.` steps one iteration.
- Reset: `Ctrl+R` resets world; `Ctrl+Shift+R` resets time + models.
- Models: the UR5 + Robotiq 2f85 spawn at the origin; joint controllers auto-load.

## MoveIt + RViz tips
- Motion Planning panel: choose the `ur5_arm` group, set a goal pose via the interactive marker, click `Plan` then `Execute`.
- Gripper: switch to the `robotiq_2f85` group, move the slider or set joint targets, then `Plan + Execute`.
- FK/IK demo motions (with the launch running):  
  - `ros2 run ros2srrc_execution fk_ik_demo.py fk` sends the default DH joint pose to the UR5.  
  - `ros2 run ros2srrc_execution fk_ik_demo.py ik` asks MoveIt for a solution to the default target pose and executes it.
- Displays pane: enable `PlanningScene` to see obstacles; enable `TF` to verify frames are broadcasting.
- If RViz fails to connect to a display (Qt xcb error), rerun the container with X11 flags or keep using headless mode; controllers and MoveIt nodes still run.

## Alternate scenarios
- UR5 on linear axis: `ros2 launch ros2srrc_launch moveit2_yamaha_all.launch.py gui:=false`
- Example object detection stack: `ros2 launch objectpose_gazebo objectpose.launch.py` (headless friendly).

## Stopping and cleanup
- Stop any launch with `Ctrl+C`.
- To remove logs inside the container: `rm -rf /root/.ros/log/*`
