#!/usr/bin/env python3


# to start and stop recording run the following commands in terminal
# ros2 service call /start_recording std_srvs/srv/Trigger "{}"
# ros2 service call /stop_recording std_srvs/srv/Trigger "{}"
from std_srvs.srv import Trigger

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

import numpy as np
from datetime import datetime
import os


class TeleopRecorder(Node):
    def __init__(self):
        super().__init__('ur7e_teleop_recorder')

        # Joint ordering for logging (same as keyboard node)
        self.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint',
        ]

        # Logging buffersc105-9 [501] ~ # 

        self.t_log = []          # absolute times (sec)
        self.q_log = []          # joint positions [N x 6]
        self.gripper_log = []    # int 0/1

        self.recording = False
        self.got_joint_states = False
        self.last_log_time = None

        # Current gripper state (updated from teleop node)
        self.current_gripper_state = 0

        # Output directory
        self.output_dir = '/home/cc/ee106a/fa25/class/ee106a-aed/final_proj/final/teleop_data'
        if self.output_dir and not os.path.exists(self.output_dir):
            os.makedirs(self.output_dir, exist_ok=True)

        # ROS I/O
        self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.create_subscription(
            Bool,
            '/teleop/gripper_state',
            self.gripper_state_callback,
            10
        )

        # Services
        self.start_srv = self.create_service(Trigger, 'start_recording', self.start_recording_cb)
        self.stop_srv = self.create_service(Trigger, 'stop_recording', self.stop_recording_cb)

        self.get_logger().info(
            "TeleopRecorder started.\n"
            "  Call /start_recording and /stop_recording (e.g. via keyboard node).\n"
            f"  Output directory: {self.output_dir}"
        )

    # ----------------- Service callbacks -----------------

    def start_recording_cb(self, request, response):
        if self.recording:
            response.success = False
            response.message = "Already recording."
            return response

        self.recording = True
        self.t_log.clear()
        self.q_log.clear()
        self.gripper_log.clear()
        self.got_joint_states = False  # Reset so we accept the first sample of this segment
        self.last_log_time = None

        self.get_logger().info("Started teleop recording.")
        response.success = True
        response.message = "Recording started."
        return response

    def stop_recording_cb(self, request, response):
        if not self.recording:
            response.success = False
            response.message = "Not currently recording."
            return response

        self.recording = False
        self.get_logger().info("Stopping recording; saving trajectory...")
        self.save_trajectory()

        response.success = True
        response.message = "Recording stopped and trajectory saved."
        return response

    # ----------------- Subscribers -----------------

    def gripper_state_callback(self, msg: Bool):
        self.current_gripper_state = int(msg.data)

    def joint_state_callback(self, msg: JointState):
        if not self.recording:
            return  # ignore if not recording

        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # First sample: accept immediately
        if not self.got_joint_states:
            self.last_log_time = now
            self.got_joint_states = True
            self.get_logger().info("Received first /joint_states while recording. Logging started.")
        else:
            # Only log once every second (as in your original code)
            if now - self.last_log_time < 1.0:
                return
            self.last_log_time = now

        # Build joint positions vector in fixed order
        joint_positions = [0.0] * len(self.joint_names)
        for i, name in enumerate(self.joint_names):
            if name in msg.name:
                idx = msg.name.index(name)
                joint_positions[i] = msg.position[idx]

        # Append logs
        self.t_log.append(now)
        self.q_log.append(joint_positions)
        self.gripper_log.append(self.current_gripper_state)

    # ----------------- Saving -----------------

    def save_trajectory(self):
        if len(self.t_log) < 2:
            self.get_logger().warn(
                f"Not enough samples recorded ({len(self.t_log)}). Skipping save."
            )
            return

        # Raw arrays
        t_raw = np.array(self.t_log, dtype=float)
        q = np.array(self.q_log, dtype=float)

        # Make time relative (start at 0)
        t0 = t_raw[0]
        t = t_raw - t0

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        base_dir = self.output_dir
        npz_fname = f"ur7e_teleop_{timestamp}.npz"
        txt_fname = f"ur7e_teleop_{timestamp}.txt"

        npz_path = os.path.join(base_dir, npz_fname)
        txt_path = os.path.join(base_dir, txt_fname)

        # -------- Save NPZ for replay --------
        np.savez_compressed(
            npz_path,
            t=t,
            q=q,
            gripper_state=np.array(self.gripper_log, dtype=int),
            joint_names=np.array(self.joint_names, dtype=object)
        )

        # -------- Save TXT for easy viewing --------
        with open(txt_path, "w") as f:
            # Header
            f.write("time " + " ".join(self.joint_names) + " gripper_state\n")
            # Rows
            for i in range(len(t)):
                row = [f"{t[i]:.6f}"] + \
                      [f"{x:.6f}" for x in q[i]] + \
                      [str(self.gripper_log[i])]
                f.write(" ".join(row) + "\n")

        self.get_logger().info(
            f"Saved teleop trajectory:\n"
            f"  NPZ: {os.path.abspath(npz_path)}\n"
            f"  TXT: {os.path.abspath(txt_path)}\n"
            f"  t.shape={t.shape}, q.shape={q.shape}, joint_names={self.joint_names}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = TeleopRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nTeleopRecorder interrupted.")
        # Optional: auto-save if currently recording
        if node.recording:
            node.get_logger().info("Interrupted while recording; saving trajectory before shutdown.")
            node.save_trajectory()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
