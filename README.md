# VR Teleoperation and Demonstration Replay for a UR7e Arm

UC Berkeley EECS/ME 206A final project (Fall 2025). Team: Aaron Zheng, Akshaj Gupta, Samuel Mankoff.
Project site with videos and write-up: https://zhenga1.github.io/vr-teleop-robotics/

A ROS 2 system that lets an operator drive a Universal Robots UR7e arm with a Meta Quest 3 controller, record the demonstrations, and replay them autonomously. An Intel RealSense camera detects which colored object is in the workspace and picks the matching recorded trajectory.

## How it works

**VR teleoperation (`planning/quest_teleop.py`)**
- Reads the right Quest controller pose through OpenVR (SteamVR).
- Calibration: move the arm to a home pose, hold the controller in a neutral pose and press GRIP. The node reads `base_link → wrist_3_link` from TF and the controller pose from OpenVR, and computes the fixed VR-to-robot transform `T_base_vr = T_base_ee_home · inv(T_vr_ctrl_home)`.
- Every 100 ms (10 Hz) it maps the controller pose into the robot base frame, solves inverse kinematics through MoveIt's `/compute_ik` service, and sends the joint target to the UR `scaled_joint_trajectory_controller`.
- TRIGGER toggles the gripper through the `/toggle_gripper` service.

**Demonstration recording (`planning/teleo_recorder.py`)**
- Logs timestamped joint positions and gripper state while teleoperating.
- Start and stop with ROS services:
  ```
  ros2 service call /start_recording std_srvs/srv/Trigger "{}"
  ros2 service call /stop_recording std_srvs/srv/Trigger "{}"
  ```
- Saves `.npz` and `.txt` files to `teleop_data/` (sample recordings included).

**Perception (`planning/camera_detection.py`, `perception/`)**
- Color detection on the RealSense color and depth streams (pyrealsense2 + OpenCV, with a depth window to ignore the background) publishes the detected object color on `/detected_color`. `camera_detection_new.py` is a variant that reads the RealSense ROS topics instead.
- Point-cloud processing with a table-plane filter (`perception/process_pointcloud.py`).

**Autonomous replay (`planning/full_execute.py`)**
- Waits for a detected color, loads the recorded trajectory for that color (blue or green), and executes it through the `FollowJointTrajectory` action, including gripper toggles.

Other nodes: `keyboard_teleop_only.py` / `keyboard_controller.py` (keyboard jogging used during development), `ik.py` (MoveIt IK and motion-planning client), `static_tf_transform.py` and `transform_cube_pose.py` (camera-to-robot transforms).

## Layout

```
src/
  planning/     ROS 2 package: teleop, IK, recording, replay, color detection
  perception/   ROS 2 package: point-cloud processing
teleop_data/    sample recorded demonstrations (.npz / .txt)
```

## Running

Requires ROS 2, MoveIt with the UR7e configuration, the UR ROS 2 driver, `realsense2_camera`, SteamVR with a Quest 3 (via Link), and the Python packages `openvr`, `numpy`, `scipy`, `opencv-python` and `cv_bridge`.

```
colcon build && source install/setup.bash
ros2 run planning quest_teleop      # VR teleoperation (press GRIP to calibrate)
ros2 run planning teleo_recorder    # record demonstrations
ros2 run planning camera_detection  # color detection
ros2 run planning full_execute --ros-args -p blue_path:=<blue.txt> -p green_path:=<green.txt>
```
