# executor.py

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory

from .trajectory_loader import TrajectoryLoader
from .trajectory_struct import Trajectory
from planning.ik import IKPlanner


class UR7eExecutor(Node):
    def __init__(self, trajectory_file: str):
        super().__init__('ur7e_executor')

        loader = TrajectoryLoader(trajectory_file)
        self.trajectories = loader.load()

        self.exec_ac = ActionClient(
            self,
            FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )

        self.gripper_cli = self.create_client(Trigger, '/toggle_gripper')

        self.ik_planner = IKPlanner()

        self.job_queue = []

        for traj in self.trajectories:
            self.job_queue.append(traj)

        self.get_logger().info(f"Loaded {len(self.job_queue)} trajectory items")
        self.execute_jobs()


    def execute_jobs(self):
        if not self.job_queue:
            self.get_logger().info("All trajectories completed.")
            rclpy.shutdown()
            return

        next_job: Trajectory = self.job_queue.pop(0)

        if next_job.pose:
            js_goal = self.ik_planner.compute_ik(
                None,
                next_job.pose.position.x,
                next_job.pose.position.y,
                next_job.pose.position.z
            )

            if js_goal:
                traj = self.ik_planner.plan_to_joints(js_goal)
                if traj is None:
                    self.get_logger().error("IK/Planning failed")
                    return

                self._execute_joint_trajectory(traj.joint_trajectory)
                return

        if next_job.gripper_state is not None:
            self._toggle_gripper()
            return


    def _toggle_gripper(self):
        if not self.gripper_cli.wait_for_service(2.0):
            self.get_logger().error("Gripper service unavailable")
            rclpy.shutdown()
            return

        req = Trigger.Request()
        future = self.gripper_cli.call_async(req)

        rclpy.spin_until_future_complete(self, future)

        self.get_logger().info("Gripper toggled.")
        self.execute_jobs()


    def _execute_joint_trajectory(self, joint_traj: JointTrajectory):
        self.exec_ac.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj

        send_future = self.exec_ac.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_sent)

    def _on_goal_sent(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Trajectory rejected")
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_exec_done)

    def _on_exec_done(self, future):
        self.get_logger().info("Trajectory complete")
        self.execute_jobs()


def main(args=None):
    rclpy.init(args=args)
    node = UR7eExecutor("/path/to/your/trajectories.json")
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
