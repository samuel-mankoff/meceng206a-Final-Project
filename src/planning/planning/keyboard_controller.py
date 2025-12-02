#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

import sys
import tty
import termios
import threading
import select
import numpy as np
from datetime import datetime
import os

# Key mappings
INCREMENT_KEYS = ['1','2','3','4','5','6']
DECREMENT_KEYS = ['q','w','e','r','t','y']
JOINT_STEP = 0.5  # radians per key press


class KeyboardController(Node):
    def __init__(self):
        super().__init__('ur7e_keyboard_controller')

        # Joint ordering used for both control and logging
        self.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint',
        ]
        self.joint_positions = [0.0] * 6
        self.got_joint_states = False  # Failsafe: don't publish until joint states received

        # Logging buffers
        self.t_log = []  # absolute times (sec)
        self.q_log = []  # joint positions [N x 6]

        # Optional: output directory parameter

        self.output_dir = '/home/cc/ee106a/fa25/class/ee106a-ace/ros_workspaces/final/teleop_data'
        if self.output_dir and not os.path.exists(self.output_dir):
            os.makedirs(self.output_dir, exist_ok=True)

        # ROS I/O
        self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )

        self.pub = self.create_publisher(
            JointTrajectory,
            '/scaled_joint_trajectory_controller/joint_trajectory',
            10
        )

        # Start keyboard loop in a background thread
        self.running = True
        threading.Thread(target=self.keyboard_loop, daemon=True).start()

        self.get_logger().info(
            "Keyboard controller + logger started.\n"
            "  Increment: 1 2 3 4 5 6\n"
            "  Decrement: q w e r t y\n"
            "  Ctrl+C to exit (will save .npz).\n"
            f"Output directory: {self.output_dir or os.getcwd()}"
        )

    # ----------------------------------------------------
    # Joint state callback: updates pose AND logs data
    # ----------------------------------------------------
    def joint_state_callback(self, msg: JointState):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # First sample: accept immediately
        if not self.got_joint_states:
            self.last_log_time = now
            self.got_joint_states = True
            self.get_logger().info("Received first /joint_states. Starting logging.")
        else:
            # Only log once every second
            if now - self.last_log_time < 1.0:
                return
            self.last_log_time = now

        # Update joint positions
        for i, name in enumerate(self.joint_names):
            if name in msg.name:
                idx = msg.name.index(name)
                self.joint_positions[i] = msg.position[idx]

        # Append logs
        self.t_log.append(now)
        self.q_log.append(self.joint_positions.copy())

    # ----------------------------------------------------
    # Keyboard loop (runs in background thread)
    # ----------------------------------------------------
    def keyboard_loop(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(sys.stdin.fileno())
            print("Keyboard controller running. Increment: 123456 | Decrement: qwerty | Ctrl+C to exit")
            while self.running:
                try:
                    if sys.stdin in select.select([sys.stdin], [], [], 0.1)[0]:
                        key = sys.stdin.read(1)
                        if key == '\x03':  # Ctrl+C
                            return
                        self.handle_key(key)
                except KeyboardInterrupt:
                    self.running = False
                    break
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    # ----------------------------------------------------
    # Handle key press: send JointTrajectory command
    # ----------------------------------------------------
    def handle_key(self, key):
        if not self.got_joint_states:
            print("Waiting for joint states...")
            return

        new_positions = self.joint_positions.copy()

        if key in INCREMENT_KEYS:
            idx = INCREMENT_KEYS.index(key)
            new_positions[idx] += JOINT_STEP
        elif key in DECREMENT_KEYS:
            idx = DECREMENT_KEYS.index(key)
            new_positions[idx] -= JOINT_STEP
        elif key == '\x03':  # Ctrl+C
            return
        else:
            # Ignore other keys
            return

        traj = JointTrajectory()
        traj.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = new_positions
        # velocities left unset; controller will time-parameterize
        point.time_from_start.sec = 1  # this is mostly ignored for single-point trajs

        traj.points.append(point)
        self.pub.publish(traj)

        self.joint_positions = new_positions

    # ----------------------------------------------------
    # Save logged data to .npz for UR7eReplay
    # ----------------------------------------------------
    # def save_trajectory(self):
    #     if len(self.t_log) < 2:
    #         self.get_logger().warn(
    #             f"Not enough samples recorded ({len(self.t_log)}). "
    #             "Skipping save."
    #         )
    #         return

    #     t_raw = np.array(self.t_log, dtype=float)
    #     q = np.array(self.q_log, dtype=float)

    #     # Make time relative to first sample (t[0] = 0)
    #     t0 = t_raw[0]
    #     t = t_raw - t0

    #     timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    #     base_dir = self.output_dir
    #     fname = f"ur7e_teleop_{timestamp}.npz"
    #     save_path = os.path.join(base_dir, fname)

    #     np.savez_compressed(
    #         save_path,
    #         t=t,
    #         q=q,
    #         joint_names=np.array(self.joint_names, dtype=object)
    #     )

    #     self.get_logger().info(
    #         f"Saved teleop trajectory to {os.path.abspath(save_path)}\n"
    #         f"  t.shape={t.shape}, q.shape={q.shape}, joint_names={self.joint_names}"
    #     )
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
            joint_names=np.array(self.joint_names, dtype=object)
        )

        # -------- Save TXT for easy viewing --------
        with open(txt_path, "w") as f:
            # Header
            f.write("time " + " ".join(self.joint_names) + "\n")

            # Rows
            for i in range(len(t)):
                row = [f"{t[i]:.6f}"] + [f"{x:.6f}" for x in q[i]]
                f.write(" ".join(row) + "\n")

        self.get_logger().info(
            f"Saved teleop trajectory:\n"
            f"  NPZ: {os.path.abspath(npz_path)}\n"
            f"  TXT: {os.path.abspath(txt_path)}\n"
            f"  t.shape={t.shape}, q.shape={q.shape}, joint_names={self.joint_names}"
        )



def main(args=None):
    rclpy.init(args=args)
    node = KeyboardController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.running = False
        print("\nExiting keyboard controller...")
        print("running c")

    finally:
        # Save trajectory on shutdown
        print("saving trajectory")
        node.save_trajectory()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()



