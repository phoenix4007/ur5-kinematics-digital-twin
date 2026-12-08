# UR5 forward & inverse kinematics (tested in MoveIt2)

Default values (for a “block at A” to “block at B” style move):
- FK joints (radians): `[0.0, -1.57, 1.57, -1.57, -1.57, 0.0]`
- IK target pose (base_link frame): position `(0.40, 0.20, 0.30)` m, orientation quaternion `(x=0, y=0, z=0, w=1)`
- DH parameters are embedded in `fk_ik_demo.py` and are used to compute FK before sending the robot.

## Run FK/IK from the packaged demo (moves the real UR5 in Gazebo)
1) In a sourced shell: `ros2 launch ros2srrc_launch moveit2_robot.launch.py gui:=true` (or `gui:=false` for headless).  
2) In another sourced shell:  
   - FK to the default “block A” pose (DH-based computation + trajectory execution):  
     `ros2 run ros2srrc_execution fk_ik_demo.py fk` 
     ros2 run ros2srrc_execution fk_ik_demo.py fk 0 -1.57 1.57 -1.57 -1.57 0 
     ros2 run ros2srrc_execution fk_ik_demo.py fk q1 q2 q3 q4 q5 q6
   - IK to the default “block B” pose (MoveIt IK + execution):  
     `ros2 run ros2srrc_execution fk_ik_demo.py ik`  
     ros2 run ros2srrc_execution fk_ik_demo.py ik 0.0 0.0 0.1
     ros2 run ros2srrc_execution fk_ik_demo.py ik dx dy dz
   You should see the UR5 move in Gazebo/RViz to the configured poses, with logs printing the DH FK result or the IK joint solution.

## Troubleshooting
- If `Plan` fails in RViz, ensure the planning pipeline is OMPL (MoveIt2 defaults) and the `ur5_arm` group is selected.
- Make sure the joint trajectory controller is running: the FK/IK demo uses `/joint_trajectory_controller/follow_joint_trajectory`.
- If Gazebo is not visible, run with `gui:=true` and the X11 flags from `DOCKER_USAGE.md`.
