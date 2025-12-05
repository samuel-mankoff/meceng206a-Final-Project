#!/usr/bin/env python3
import math
import numpy as np

import rclpy
from rclpy.node import Node

import openvr
import tf2_ros
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_srvs.srv import Trigger
from moveit_msgs.srv import GetPositionIK
from builtin_interfaces.msg import Duration
from scipy.spatial.transform import Rotation as R
from planning.ik import IKPlanner


# =========================
# From openvr_extract.py
# =========================

def quaternion_to_euler(w, x, y, z):
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)

    return roll, pitch, yaw


def matrix_to_quaternion(m):
    r00, r01, r02 = m[0][0], m[0][1], m[0][2]
    r10, r11, r12 = m[1][0], m[1][1], m[1][2]
    r20, r21, r22 = m[2][0], m[2][1], m[2][2]

    tr = r00 + r11 + r22

    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        w = 0.25 * S
        x = (r21 - r12) / S
        y = (r02 - r20) / S
        z = (r10 - r01) / S
    elif (r00 > r11) and (r00 > r22):
        S = math.sqrt(1.0 + r00 - r11 - r22) * 2
        w = (r21 - r12) / S
        x = 0.25 * S
        y = (r01 + r10) / S
        z = (r02 + r20) / S
    elif r11 > r22:
        S = math.sqrt(1.0 + r11 - r00 - r22) * 2
        w = (r02 - r20) / S
        x = (r01 + r10) / S
        y = 0.25 * S
        z = (r12 + r21) / S
    else:
        S = math.sqrt(1.0 + r22 - r00 - r11) * 2
        w = (r10 - r01) / S
        x = (r02 + r20) / S
        y = (r12 + r21) / S
        z = 0.25 * S

    return w, x, y, z


def find_right_controller_index(vr):
    """Return the tracked device index for the right-hand controller, or None."""
    for i in range(openvr.k_unMaxTrackedDeviceCount):
        device_class = vr.getTrackedDeviceClass(i)
        if device_class != openvr.TrackedDeviceClass_Controller:
            continue
        role = vr.getControllerRoleForTrackedDeviceIndex(i)
        if role == openvr.TrackedControllerRole_RightHand:
            return i
    return None


# =========================
# Extra helpers for transforms & IK
# =========================

def openvr_matrix_to_tf(m):
    """Convert OpenVR 3x4 matrix -> 4x4 homogeneous transform (vr_world -> controller)."""
    R_vr = np.array([[m[0][0], m[0][1], m[0][2]],
                     [m[1][0], m[1][1], m[1][2]],
                     [m[2][0], m[2][1], m[2][2]]])
    t_vr = np.array([m[0][3], m[1][3], m[2][3]])

    T = np.eye(4)
    T[:3, :3] = R_vr
    T[:3, 3]  = t_vr
    return T


def tf_msg_to_matrix(transform):
    """geometry_msgs/TransformStamped -> 4x4 numpy matrix."""
    t = transform.transform.translation
    q = transform.transform.rotation
    quat = [q.x, q.y, q.z, q.w]

    R_base = R.from_quat(quat).as_matrix()
    T = np.eye(4)
    T[:3, :3] = R_base
    T[0, 3]   = t.x
    T[1, 3]   = t.y
    T[2, 3]   = t.z
    return T


def matrix_to_pose(T, frame_id, stamp):
    """4x4 numpy matrix -> PoseStamped in frame_id."""
    rot = R.from_matrix(T[:3, :3])
    quat = rot.as_quat()  # [x, y, z, w]

    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp    = stamp
    pose.pose.position.x = float(T[0, 3])
    pose.pose.position.y = float(T[1, 3])
    pose.pose.position.z = float(T[2, 3])
    pose.pose.orientation.x = float(quat[0])
    pose.pose.orientation.y = float(quat[1])
    pose.pose.orientation.z = float(quat[2])
    pose.pose.orientation.w = float(quat[3])
    return pose


def invert_tf(T):
    """Inverse of 4x4 homogeneous transform."""
    R_mat = T[:3, :3]
    t = T[:3, 3]
    R_inv = R_mat.T
    t_inv = -R_inv @ t
    T_inv = np.eye(4)
    T_inv[:3, :3] = R_inv
    T_inv[:3, 3]  = t_inv
    return T_inv


class VRTeleopIK(Node):
    """
    VR → UR7e Teleoperation using Transform + IK (Method B: Logical Home Pairing)

    Calibration:
      1) Move UR7e to a chosen HOME pose (via MoveIt/RViz).
      2) Stand where you'll teleop; hold RIGHT controller in neutral pose.
      3) Press GRIP once.
         - We read:
             T_base_ee_home  (base_link -> wrist_3_link) from TF
             T_vr_ctrl_home  (vr_world -> right_controller) from OpenVR
         - Compute:
             T_base_vr = T_base_ee_home * inv(T_vr_ctrl_home)

    Teleop:
      - Each timer tick:
          T_vr_ctrl(t)  from OpenVR
          T_base_ctrl(t) = T_base_vr @ T_vr_ctrl(t)
          PoseStamped(base_link) from T_base_ctrl(t)
          IK via /compute_ik -> joint state
          JointTrajectory -> UR controller

      - TRIGGER rising edge: toggle gripper via /toggle_gripper
      - GRIP rising edge (before calibration): perform calibration
    """

    def __init__(self):
        super().__init__('vr_ur7e_teleop_ik')

        # TF for base_link -> wrist_3_link
        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # IK service
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        while not self.ik_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /compute_ik service...')

        # Gripper service
        self.gripper_cli = self.create_client(Trigger, '/toggle_gripper')

        # Current joint state
        self.current_joint_state = None
        self.create_subscription(JointState, '/joint_states',
                                 self.joint_state_callback, 10)

        # Joint trajectory publisher
        self.traj_pub = self.create_publisher(
            JointTrajectory,
            '/scaled_joint_trajectory_controller/joint_trajectory',
            10
        )

        # OpenVR init
        try:
            openvr.init(openvr.VRApplication_Background)
            self.vr = openvr.VRSystem()
            self.get_logger().info("OpenVR initialized.")
        except Exception as e:
            self.get_logger().error(f"Failed to initialize OpenVR: {e}")
            self.vr = None

        # Find right-hand controller index
        self.right_index = find_right_controller_index(self.vr) if self.vr else None
        if self.right_index is None:
            self.get_logger().warn(
                "Right-hand controller not found yet; will retry in timer."
            )

        # Calibration state (Method B)
        self.T_base_vr = None
        self.calibrated = False

        # Button edge tracking
        self.prev_trigger_pressed = False
        self.prev_grip_pressed    = False

        # Timer: poll OpenVR and run teleop ~30–50 Hz
        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info(
            "\nVR UR7e Teleop (Transform + IK, Method B: Logical Home Pairing)\n"
            "Setup:\n"
            "  1) Move UR7e to your chosen HOME pose.\n"
            "  2) Stand where you'll teleop; hold RIGHT controller in a neutral pose.\n"
            "  3) Press GRIP once to calibrate (pair these two poses).\n"
            "During teleop:\n"
            "  - Controller pose drives EE pose via T_base_vr + IK.\n"
            "  - TRIGGER rising edge toggles gripper.\n"
        )

    # ------------- Joint state callback -------------
    def joint_state_callback(self, msg: JointState):
        self.current_joint_state = msg

    # ------------- IK helper -------------
    def compute_ik(self, target_pose: PoseStamped):
        if self.current_joint_state is None:
            self.get_logger().warn("No current joint state; cannot compute IK.")
            return None

        req = GetPositionIK.Request()
        req.ik_request.group_name = 'ur_manipulator'
        req.ik_request.ik_link_name = 'wrist_3_link'
        req.ik_request.pose_stamped = target_pose
        req.ik_request.robot_state.joint_state = self.current_joint_state
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout = Duration(sec=2)#0, nanosec=int(0.1 * 1e9))

        future = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, future) #, timeout_sec=0.2)

        result = future.result()
        if result is None:
            self.get_logger().error("IK call failed (no result).")
            return None
        
        result = future.result()
        if result.error_code.val != result.error_code.SUCCESS:
            self.get_logger().error(f'IK failed, code: {result.error_code.val}')
            return None


        self.get_logger().info('IK solution found.')
        return result.solution.joint_state


    # ------------- Gripper toggle -------------
    def toggle_gripper(self):
        if not self.gripper_cli.wait_for_service(timeout_sec=0.1):
            self.get_logger().warn("Gripper service /toggle_gripper not available.")
            return
        req = Trigger.Request()
        self.gripper_cli.call_async(req)  # fire-and-forget

    # ------------- Main timer callback -------------
    def timer_callback(self):
        if self.vr is None or self.current_joint_state is None:
            return

        # Ensure we know the right controller index
        if self.right_index is None:
            self.right_index = find_right_controller_index(self.vr)
            if self.right_index is None:
                return
        i = self.right_index

        # ---- Pose from OpenVR ----
        poses = self.vr.getDeviceToAbsoluteTrackingPose(
            openvr.TrackingUniverseStanding,
            0,
            openvr.k_unMaxTrackedDeviceCount
        )
        pose = poses[i]
        if not pose.bPoseIsValid:
            return

        m = pose.mDeviceToAbsoluteTracking
        T_vr_ctrl = openvr_matrix_to_tf(m)

        # ---- Buttons / axes (from your openvr_extract logic) ----
        result, state = self.vr.getControllerState(i)
        trigger_pressed = False
        grip_pressed    = False

        if result:
            num_axes = len(state.rAxis)
            trigger_val = state.rAxis[1].x if num_axes > 1 else 0.0
            grip_val    = state.rAxis[2].x if num_axes > 2 else 0.0

            trigger_pressed = trigger_val > 0.5
            grip_pressed    = grip_val > 0.5

        # ---- Calibration on GRIP rising edge (Method B) ----
        if grip_pressed and not self.prev_grip_pressed and not self.calibrated:
            self.calibrate_logical_home(T_vr_ctrl)
        self.prev_grip_pressed = grip_pressed

        # ---- Gripper toggle on TRIGGER rising edge ----
        if trigger_pressed and not self.prev_trigger_pressed and self.calibrated:
            self.toggle_gripper()
        self.prev_trigger_pressed = trigger_pressed

        if not self.calibrated or self.T_base_vr is None:
            return

        # ---- Transform controller pose into base_link frame ----
        T_base_ctrl = self.T_base_vr @ T_vr_ctrl
        target_pose = matrix_to_pose(
            T_base_ctrl,
            frame_id='base_link',
            stamp=self.get_clock().now().to_msg()
        )

        # ---- IK ----
        ik_joint_state = self.compute_ik(target_pose)
        if ik_joint_state is None:
            return

        # ---- Publish joint trajectory ----
        traj = JointTrajectory()
        traj.joint_names = ik_joint_state.name

        point = JointTrajectoryPoint()
        point.positions = list(ik_joint_state.position)
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = int(0.1 * 1e9)

        traj.points.append(point)
        self.traj_pub.publish(traj)

    # ------------- Calibration (Method B) -------------
    def calibrate_logical_home(self, T_vr_ctrl_home):
        """
        Method B: logical home pairing.

        Called once when user presses GRIP in their chosen neutral hand pose,
        while the robot is in its chosen HOME pose.

        We read:
          - T_base_ee_home (base_link -> wrist_3_link) from TF
          - T_vr_ctrl_home  (vr_world -> controller) from OpenVR (argument)
        and compute:
          T_base_vr = T_base_ee_home * inv(T_vr_ctrl_home)
        """
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link',
                'wrist_3_link',
                rclpy.time.Time()
            )
        except Exception as e:
            self.get_logger().error(
                f"TF lookup base_link->wrist_3_link failed during calibration: {e}"
            )
            return

        T_base_ee_home = tf_msg_to_matrix(t)
        T_vr_ctrl_home_inv = invert_tf(T_vr_ctrl_home)
        self.T_base_vr = T_base_ee_home @ T_vr_ctrl_home_inv
        self.calibrated = True
        print(self.T_base_vr)

        self.get_logger().info(
            "Calibration complete (Method B: logical home pairing):\n"
            "  - Current robot EE pose (HOME) paired with current controller pose (NEUTRAL).\n"
            "  - Controller motion will now drive EE pose via T_base_vr + IK."
        )


def main(args=None):
    rclpy.init(args=args)
    node = VRTeleopIK()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down VR teleop node...")
    finally:
        node.destroy_node()
        try:
            openvr.shutdown()
        except Exception:
            pass
        rclpy.shutdown()


if __name__ == '__main__':
    main()
