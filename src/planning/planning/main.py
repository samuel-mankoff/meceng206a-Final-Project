import os
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory

class UR7eExecutor(Node):
    def __init__(self, trajectory_file: str):
        super().__init__('ur7e_executor')

        self.exec_ac = ActionClient(
            self,
            FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )

        self.gripper_cli = self.create_client(Trigger, '/toggle_gripper')

        self.job_queue = []

        # --- Load trajectories from TXT ---
        if not os.path.exists(trajectory_file):
            self.get_logger().error(f"Trajectory file not found: {trajectory_file}")
            rclpy.shutdown()
            return

        with open(trajectory_file, "r") as f:
            lines = f.readlines()

        # skip header
        lines = lines[1:]

        joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]

        for line in lines:
            parts = line.strip().split()
            if len(parts) < 7:
                continue

            # Create a JointState object for this line
            js = JointState()
            js.name = joint_names
            js.position = [float(x) for x in parts[1:7]]

            # Append to job queue
            self.job_queue.append(js)

        self.get_logger().info(f"Loaded {len(self.job_queue)} joint states from {trajectory_file}")

        # Start executing the queue
        self.execute_jobs()


    def execute_jobs(self):
        if not self.job_queue:
            self.get_logger().info("All jobs completed.")
            rclpy.shutdown()
            return

        self.get_logger().info(f"Executing job queue, {len(self.job_queue)} jobs remaining.")
        next_job = self.job_queue.pop(0)

        # if isinstance(next_job, JointState):
        #     # Convert JointState to JointTrajectory
        #     jt = JointTrajectory()
        #     jt.joint_names = next_job.name
        #     point = JointTrajectoryPoint()
        #     point.positions = next_job.position
        #     point.velocities = [0.0] * len(next_job.position)
        #     # Give controller 1 second to reach each joint state
        #     point.time_from_start.sec = 1
        #     point.time_from_start.nanosec = 0
        #     jt.points.append(point)

        #     self._execute_joint_trajectory(jt)
        # elif next_job == 'toggle_grip':
        #     self._toggle_gripper()
        # else:
        #     self.get_logger().error("Unknown job type.")
        #     self.execute_jobs()  # Proceed to next job
        if isinstance(next_job, JointState):
            jt = JointTrajectory()
            jt.joint_names = next_job.name

            point = JointTrajectoryPoint()
            point.positions = next_job.position

            move_duration = 0.5  # seconds, smaller = faster

            # Compute velocities based on previous point
            if hasattr(self, "last_positions"):
                velocities = [(p - l) / move_duration for p, l in zip(next_job.position, self.last_positions)]
            else:
                velocities = [0.0] * len(next_job.position)
            point.velocities = velocities

            # Set time_from_start
            point.time_from_start.sec = int(move_duration)
            point.time_from_start.nanosec = int((move_duration % 1.0) * 1e9)

            jt.points.append(point)

            # Save last positions as a list
            self.last_positions = list(next_job.position)

            self._execute_joint_trajectory(jt)



            


    def _toggle_gripper(self):
        if not self.gripper_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Gripper service not available')
            rclpy.shutdown()
            return

        req = Trigger.Request()
        future = self.gripper_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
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
            rclpy.shutdown()
            return

        self.get_logger().info('Executing...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_exec_done)


    def _on_exec_done(self, future):
        try:
            result = future.result().result
            self.get_logger().info('Execution complete.')
            self.execute_jobs()  # Proceed to next job
        except Exception as e:
            self.get_logger().error(f'Execution failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    # Replace with your TXT trajectory path
    node = UR7eExecutor("/home/cc/ee106a/fa25/class/ee106a-ace/ros_workspaces/final/teleop_data/ur7e_teleop_20251201_164758.txt")
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
