#!/usr/bin/env python3
from std_srvs.srv import Trigger

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Bool

import sys
import tty
import termios
import threading
import select

# Key mappings
INCREMENT_KEYS = ['1','2','3','4','5','6']
DECREMENT_KEYS = ['q','w','e','r','t','y']
JOINT_STEP = 0.5  # radians per key press


class KeyboardController(Node):
    def __init__(self):
        super().__init__('ur7e_keyboard_controller')

        # Joint ordering used for control
        self.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint',
        ]
        self.joint_positions = [0.0] * 6
        self.got_joint_states = False  # Don't publish until joint states received

        # Gripper
        self.gripper_cli = self.create_client(Trigger, '/toggle_gripper')
        self.gripper_state = False
        self.gripper_state_pub = self.create_publisher(Bool, '/teleop/gripper_state', 10)

        # Recorder service clients
        self.start_client = self.create_client(Trigger, 'start_recording')
        self.stop_client = self.create_client(Trigger, 'stop_recording')

        self.get_logger().info("Waiting briefly for recorder services (if running)...")
        # Don't hard-crash if recorder isn't up; just warn later on call
        self.start_client.wait_for_service(timeout_sec=1.0)
        self.stop_client.wait_for_service(timeout_sec=1.0)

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
            "Keyboard controller started.\n"
            "  Increment joints: 1 2 3 4 5 6\n"
            "  Decrement joints: q w e r t y\n"
            "  Gripper toggle:   g\n"
            "  Start recording:  z\n"
            "  Stop recording:   x\n"
            "  Ctrl+C to exit.\n"
        )

    # ----------------------------------------------------
    # Joint state callback: updates pose (no logging here)
    # ----------------------------------------------------
    def joint_state_callback(self, msg: JointState):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if not self.got_joint_states:
            self.got_joint_states = True
            self.get_logger().info(f"Received first /joint_states at t={now:.3f}. Teleop enabled.")

        # Update joint positions using known joint order
        for i, name in enumerate(self.joint_names):
            if name in msg.name:
                idx = msg.name.index(name)
                self.joint_positions[i] = msg.position[idx]

    # ----------------------------------------------------
    # Keyboard loop (runs in background thread)
    # ----------------------------------------------------
    def keyboard_loop(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(sys.stdin.fileno())
            print("Keyboard controller running.")
            print("  Increment: 1 2 3 4 5 6")
            print("  Decrement: q w e r t y")
            print("  Gripper:   g")
            print("  Start rec: z   Stop rec: x")
            print("  Ctrl+C to exit")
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
    # Helper: call Trigger service
    # ----------------------------------------------------
    def send_trigger(self, client, name: str):
        if not client.service_is_ready():
            self.get_logger().warn(f"Service '{name}' not available (recorder node not running?).")
            return

        req = Trigger.Request()
        future = client.call_async(req)

        def _callback(fut):
            try:
                resp = fut.result()
                self.get_logger().info(f"{name}: success={resp.success}, msg='{resp.message}'")
            except Exception as e:
                self.get_logger().error(f"Service call to {name} failed: {e}")

        future.add_done_callback(_callback)

    def start_recording(self):
        self.send_trigger(self.start_client, 'start_recording')

    def stop_recording(self):
        self.send_trigger(self.stop_client, 'stop_recording')

    # ----------------------------------------------------
    # Handle key press: send JointTrajectory or services
    # ----------------------------------------------------
    def handle_key(self, key):
        if not self.got_joint_states:
            print("Waiting for joint states...")
            return

        new_positions = self.joint_positions.copy()
        sent_command = False

        if key in INCREMENT_KEYS:
            idx = INCREMENT_KEYS.index(key)
            new_positions[idx] += JOINT_STEP
            sent_command = True
        elif key in DECREMENT_KEYS:
            idx = DECREMENT_KEYS.index(key)
            new_positions[idx] -= JOINT_STEP
            sent_command = True
        elif key == "g":
            self._toggle_gripper()
            self.gripper_state = not self.gripper_state
            # Publish gripper state for recorder
            msg = Bool()
            msg.data = self.gripper_state
            self.gripper_state_pub.publish(msg)
        elif key == 'z':   # start recording
            self.get_logger().info("Key 'z' pressed → start recording.")
            self.start_recording()
        elif key == 'x':   # stop recording
            self.get_logger().info("Key 'x' pressed → stop recording.")
            self.stop_recording()
        elif key == '\x03':  # Ctrl+C
            return
        else:
            # Ignore other keys
            return

        if sent_command:
            traj = JointTrajectory()
            traj.joint_names = self.joint_names

            point = JointTrajectoryPoint()
            point.positions = new_positions
            point.time_from_start.sec = 1  # controller time-parameterizes anyway

            traj.points.append(point)
            self.pub.publish(traj)
            self.joint_positions = new_positions

    def _toggle_gripper(self):
        if not self.gripper_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Gripper service /toggle_gripper not available')
            return

        req = Trigger.Request()
        future = self.gripper_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        self.get_logger().info('Gripper toggled.')


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.running = False
        print("\nExiting keyboard controller...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
