"""
ros2 run planning full_execute \
    --ros-args \
    -p blue_path:=/home/cc/ee106a/fa25/class/ee106a-aed/final_proj/final/teleop_data/ur7e_teleop_20251203_151702.txt \
    -p green_path:=/home/cc/ee106a/fa25/class/ee106a-aed/final_proj/final/teleop_data/ur7e_teleop_20251208_115509.txt
"""


import os
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from std_msgs.msg import String

class UR7eExecutor(Node):
    def __init__(self):
        super().__init__('ur7e_executor')

        # -------------------------------------------
        # NEW: Parameters for blue & green trajectories
        # -------------------------------------------
        self.declare_parameter("blue_path", "")
        self.declare_parameter("green_path", "")

        self.blue_path = self.get_parameter("blue_path").value
        self.green_path = self.get_parameter("green_path").value

        # -------------------------------------------
        # Everything below stays EXACTLY the same
        # -------------------------------------------
        self.exec_ac = ActionClient(
            self,
            FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )

        self.gripper_cli = self.create_client(Trigger, '/toggle_gripper')

        self.job_queue = []

        self.green = False
        self.blue = False
        self.executing = False

        self.color_detected = None
        self.color_sub = self.create_subscription(
            String,
            "/detected_color",
            self.on_color_detected,
            10
        )

    def on_color_detected(self, msg):
        if self.executing:
            return

        self.color_detected = msg.data

        if self.blue and self.green:
            return

        if self.color_detected == "blue" and not self.blue:
            self.blue = True
            self.load_trajectory_based_on_color()
            return

        if self.color_detected == "green" and not self.green:
            self.green = True
            self.load_trajectory_based_on_color()
            return

    def load_trajectory_based_on_color(self):
        self.executing = True

        # -------------------------------------------
        # NEW: Replace hardcoded paths with parameters
        # -------------------------------------------
        if self.color_detected == "blue":
            trajectory_file = self.blue_path
        elif self.color_detected == "green":
            trajectory_file = self.green_path
        else:
            self.get_logger().warn(f"Color {self.color_detected} not recognized. No trajectory loaded.")
            return
        # -------------------------------------------

        if not os.path.exists(trajectory_file):
            self.get_logger().error(f"Trajectory file not found: {trajectory_file}")
            return

        self.get_logger().info(f"Loading trajectory from: {trajectory_file}")
        with open(trajectory_file, "r") as f:
            lines = f.readlines()

        lines = lines[1:]  # skip header

        joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]

        prev_close = None
        for line in lines:
            parts = line.strip().split()
            if len(parts) < 7:
                continue

            js = JointState()
            js.name = joint_names
            js.position = [float(x) for x in parts[1:7]]
            self.job_queue.append(js)

            if prev_close != parts[7] and prev_close is not None:
                self.job_queue.append('toggle_grip')

            prev_close = parts[7]

        self.get_logger().info(f"Loaded {len(self.job_queue)} joint states from {trajectory_file}")
        self.execute_jobs()

    def execute_jobs(self):
        if not self.job_queue:
            self.get_logger().info("Finished trajectory.")
            self.executing = False
            self.color_detected = None

            if hasattr(self, "last_positions"):
                del self.last_positions

            self.get_logger().info("Ready for next object.")
            return

        self.get_logger().info(f"Executing job queue, {len(self.job_queue)} jobs remaining.")
        next_job = self.job_queue.pop(0)

        if isinstance(next_job, JointState):
            jt = JointTrajectory()
            jt.joint_names = next_job.name

            point = JointTrajectoryPoint()
            point.positions = next_job.position

            move_duration = 0.50

            if hasattr(self, "last_positions"):
                velocities = [(p - l) / move_duration for p, l in zip(next_job.position, self.last_positions)]
            else:
                velocities = [0.0] * len(next_job.position)
            point.velocities = velocities

            point.time_from_start.sec = int(move_duration)
            point.time_from_start.nanosec = int((move_duration % 1.0) * 1e9)

            jt.points.clear()

            if not hasattr(self, 'last_positions'):
                jt.points.append(point)
                self.last_positions = list(next_job.position)
            else:
                start_point = JointTrajectoryPoint()
                start_point.positions = self.last_positions
                start_point.time_from_start.sec = 0

                end_point = JointTrajectoryPoint()
                end_point.positions = next_job.position
                end_point.time_from_start.sec = int(move_duration)
                end_point.time_from_start.nanosec = int((move_duration % 1.0) * 1e9)

                jt.points.append(start_point)
                jt.points.append(end_point)

                self.last_positions = list(next_job.position)

            self._execute_joint_trajectory(jt)
        else:
            self._toggle_gripper()

    def _toggle_gripper(self):
        if not self.gripper_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Gripper service not available')
            return

        req = Trigger.Request()
        future = self.gripper_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=0.5)
        self.get_logger().info('Gripper toggled.')
        self.execute_jobs()

    def _execute_joint_trajectory(self, joint_traj: JointTrajectory):
        self.get_logger().info('Waiting for controller action server...')
        self.exec_ac.wait_for_server()

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj

        self.get_logger().info('Sending trajectory to controller...')
        send_future = self.exec_ac.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_sent)

    def _on_goal_sent(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Trajectory rejected')
            return

        self.get_logger().info('Executing...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_exec_done)

    def _on_exec_done(self, future):
        try:
            result = future.result().result
            self.get_logger().info('Execution complete.')
            self.execute_jobs()
        except Exception as e:
            self.get_logger().error(f'Execution failed: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = UR7eExecutor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
