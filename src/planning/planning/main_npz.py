import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory

import numpy as np


class UR7eReplay(Node):
    def __init__(self, npz_path: str, speed_scale: float = 1.0):
        super().__init__('ur7e_replay')

        # self.get_logger().info(f"Loading teleop trajectory from {npz_path}")
        # data = np.load(npz_path, allow_pickle=True)

        self.declare_parameter('trajectory_path', '')
        self.declare_parameter('speed_scale', 1.0)
        
        traj_path = self.get_parameter('trajectory_path').get_parameter_value().string_value
        speed_scale = self.get_parameter('speed_scale').get_parameter_value().double_value

        if not traj_path or not os.path.exists(traj_path):
            self.get_logger().error(f"Invalid trajectory_path: '{traj_path}'")
            rclpy.shutdown()
            return

        self.get_logger().info(f"Loading teleop trajectory from {traj_path}")
        data = np.load(traj_path, allow_pickle=True)

        self.t = data['t'].astype(float)
        self.q = data['q']
        self.joint_names = data['joint_names'].tolist()

        self.speed_scale = speed_scale

        # Build the JointTrajectory message once
        self.traj_msg = self._build_joint_trajectory()

        # ROS ActionClient (UR driver)
        self.exec_ac = ActionClient(
            self,
            FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )

        self.get_logger().info("Trajectory ready. Executing once...")
        self.execute_once()


    def _build_joint_trajectory(self):
        traj = JointTrajectory()
        traj.joint_names = self.joint_names

        t0 = self.t[0]
        N = len(self.t)

        for i in range(N):
            pt = JointTrajectoryPoint()
            pt.positions = self.q[i].tolist()

            # Optional: compute velocities
            if i > 0:
                dt = self.t[i] - self.t[i - 1]
                if dt > 1e-6:
                    vel = (self.q[i] - self.q[i - 1]) / dt
                    pt.velocities = vel.tolist()

            # time_from_start must be strictly increasing
            time_from_start = (self.t[i] - t0) * self.speed_scale
            pt.time_from_start = Duration(
                sec=int(time_from_start),
                nanosec=int((time_from_start % 1.0) * 1e9)
            )

            traj.points.append(pt)

        return traj


    def execute_once(self):
        self.exec_ac.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = self.traj_msg

        send_future = self.exec_ac.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_sent)


    def _on_goal_sent(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected by controller")
            rclpy.shutdown()
            return

        self.get_logger().info("Executing trajectory...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_done)


    def _on_done(self, future):
        self.get_logger().info("Replay complete!")
        rclpy.shutdown()


def main(args=None):
    # node = UR7eReplay("/path/to/teleop_data.npz", speed_scale=1.0)
    rclpy.init(args=args)
    node = UR7eReplay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
