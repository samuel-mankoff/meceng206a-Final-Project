# import rclpy
# from rclpy.node import Node
# from rclpy.action import ActionClient
# from builtin_interfaces.msg import Duration

# from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
# from control_msgs.action import FollowJointTrajectory

# import numpy as np
# import os


# class UR7eReplay(Node):
#     def __init__(self):
#         super().__init__('ur7e_replay')

#         # self.get_logger().info(f"Loading teleop trajectory from {npz_path}")
#         # data = np.load(npz_path, allow_pickle=True)

#         self.declare_parameter('trajectory_path', '')
#         self.declare_parameter('speed_scale', 1.0)
        
#         traj_path = self.get_parameter('trajectory_path').get_parameter_value().string_value
#         speed_scale = self.get_parameter('speed_scale').get_parameter_value().double_value

#         if not traj_path or not os.path.exists(traj_path):
#             self.get_logger().error(f"Invalid trajectory_path: '{traj_path}'")
#             self.destroy_node()
#             return

#         self.get_logger().info(f"Loading teleop trajectory from {traj_path}")
#         data = np.load(traj_path, allow_pickle=True)

#         self.t = data['t'].astype(float)
#         self.q = data['q']
#         self.joint_names = data['joint_names'].tolist()

#         self.speed_scale = speed_scale

#         # Build the JointTrajectory message once
#         self.traj_msg = self._build_joint_trajectory()

#         # ROS ActionClient (UR driver)
#         self.exec_ac = ActionClient(
#             self,
#             FollowJointTrajectory,
#             '/scaled_joint_trajectory_controller/follow_joint_trajectory'
#         )

#         self.get_logger().info("Trajectory ready. Executing once...")
#         self.execute_once()


#     def _build_joint_trajectory(self):
#         traj = JointTrajectory()
#         traj.joint_names = self.joint_names

#         t0 = self.t[0]
#         N = len(self.t)

#         for i in range(N):
#             pt = JointTrajectoryPoint()
#             pt.positions = self.q[i].tolist()

#             # Optional: compute velocities
#             if i > 0:
#                 dt = self.t[i] - self.t[i - 1]
#                 if dt > 1e-6:
#                     vel = (self.q[i] - self.q[i - 1]) / dt
#                     pt.velocities = vel.tolist()

#             # time_from_start must be strictly increasing
#             time_from_start = (self.t[i] - t0) * self.speed_scale
#             pt.time_from_start = Duration(
#                 sec=int(time_from_start),
#                 nanosec=int((time_from_start % 1.0) * 1e9)
#             )

#             traj.points.append(pt)

#         return traj


#     def execute_once(self):
#         self.exec_ac.wait_for_server()
#         goal = FollowJointTrajectory.Goal()
#         goal.trajectory = self.traj_msg

#         send_future = self.exec_ac.send_goal_async(goal)
#         send_future.add_done_callback(self._on_goal_sent)


#     def _on_goal_sent(self, future):
#         goal_handle = future.result()
#         if not goal_handle.accepted:
#             self.get_logger().error("Goal rejected by controller")
#             self.destroy_node()
#             return

#         self.get_logger().info("Executing trajectory...")
#         result_future = goal_handle.get_result_async()
#         result_future.add_done_callback(self._on_done)


#     def _on_done(self, future):
#         self.get_logger().info("Replay complete!")
#         self.destroy_node()


# def main(args=None):
#     # node = UR7eReplay("/path/to/teleop_data.npz", speed_scale=1.0)
#     rclpy.init(args=args)
#     node = UR7eReplay()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()




#!/usr/bin/env python3
import os

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory

import numpy as np


class UR7eReplay(Node):
    def __init__(self):
        super().__init__('ur7e_replay')

        # Internal state flag so main() knows when to exit
        self._replay_finished = False

        # Parameters
        self.declare_parameter('trajectory_path', '')
        self.declare_parameter('speed_scale', 1.0)

        traj_path = self.get_parameter('trajectory_path').value
        speed_scale_param = self.get_parameter('speed_scale').value
        self.speed_scale = float(speed_scale_param)

        if not traj_path or not os.path.exists(traj_path):
            self.get_logger().error(f"Invalid trajectory_path: '{traj_path}'")
            self._replay_finished = True
            return

        self.get_logger().info(f"Loading teleop trajectory from {traj_path}")
        try:
            data = np.load(traj_path, allow_pickle=True)
        except Exception as e:
            self.get_logger().error(f"Failed to load npz file: {e}")
            self._replay_finished = True
            return

        # Required keys: t (N,), q (N, n_joints), joint_names (n_joints,)
        try:
            self.t = data['t'].astype(float)
            self.q = data['q'].astype(float)
            self.joint_names = data['joint_names'].tolist()
        except KeyError as e:
            self.get_logger().error(f"Missing key in npz file: {e}")
            self._replay_finished = True
            return

        # Sanity logs
        self.get_logger().info(
            f"Loaded trajectory: t.shape={self.t.shape}, q.shape={self.q.shape}"
        )
        if len(self.t) > 0:
            self.get_logger().info(
                f"t[0]={self.t[0]:.4f}, t[-1]={self.t[-1]:.4f}"
            )
            self.get_logger().info(
                f"q[0]={self.q[0]}, q[-1]={self.q[-1]}"
            )
        self.get_logger().info(
            f"joint_names from file: {self.joint_names}"
        )

        # Expected joint names as configured on the controller
        CONTROLLER_JOINT_NAMES = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint',
        ]

        # If they differ, override to be safe
        if self.joint_names != CONTROLLER_JOINT_NAMES:
            self.get_logger().warn(
                "joint_names from file do not match controller joints. "
                f"Overriding with controller joint list: {CONTROLLER_JOINT_NAMES}"
            )
            self.joint_names = CONTROLLER_JOINT_NAMES

        # Basic consistency checks
        if len(self.t) != len(self.q):
            self.get_logger().error(
                f"Length mismatch: t has {len(self.t)} entries, "
                f"q has {len(self.q)} rows"
            )
            self._replay_finished = True
            return

        if len(self.joint_names) != self.q.shape[1]:
            self.get_logger().error(
                f"Joint dimension mismatch: len(joint_names)={len(self.joint_names)}, "
                f"q.shape[1]={self.q.shape[1]}"
            )
            self._replay_finished = True
            return

        if len(self.t) < 2:
            self.get_logger().error("Not enough trajectory points to replay.")
            self._replay_finished = True
            return

        if self.t[-1] <= self.t[0]:
            self.get_logger().warn(
                "Time vector is not strictly increasing. "
                "This can cause the controller to finish immediately."
            )

        # Build the JointTrajectory message
        self.traj_msg = self._build_joint_trajectory()

        if len(self.traj_msg.points) == 0:
            self.get_logger().error("Built trajectory has 0 points. Nothing to execute.")
            self._replay_finished = True
            return

        # ROS ActionClient (UR driver)
        self.exec_ac = ActionClient(
            self,
            FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )

        self.get_logger().info("Waiting for FollowJointTrajectory action server...")
        self.exec_ac.wait_for_server()
        self.get_logger().info("Action server ready. Executing trajectory once...")
        self.execute_once()

    @property
    def replay_finished(self) -> bool:
        return self._replay_finished

    def _build_joint_trajectory(self) -> JointTrajectory:
        traj = JointTrajectory()
        traj.joint_names = self.joint_names

        t0 = float(self.t[0])
        N = len(self.t)

        for i in range(N):
            pt = JointTrajectoryPoint()
            pt.positions = self.q[i].tolist()

            # Optional velocities
            if i > 0:
                dt = self.t[i] - self.t[i - 1]
                if dt > 1e-6:
                    vel = (self.q[i] - self.q[i - 1]) / dt
                    pt.velocities = vel.tolist()
            else:
                pt.velocities = [0.0] * len(self.joint_names)

            # Correctly compute time_from_start with speed scaling
            time_from_start = (self.t[i] - t0) / self.speed_scale  # divide by speed_scale → faster execution

            # Ensure strictly increasing times
            pt.time_from_start.sec = int(time_from_start)
            pt.time_from_start.nanosec = int((time_from_start - int(time_from_start)) * 1e9)

            traj.points.append(pt)

        self.get_logger().info(f"Built JointTrajectory with {len(traj.points)} points.")
        return traj


    def execute_once(self):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = self.traj_msg

        self.get_logger().info("Sending goal to controller...")
        send_future = self.exec_ac.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_sent)

    def _on_goal_sent(self, future):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f"Failed to send goal: {e}")
            self._replay_finished = True
            return

        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected by controller.")
            self._replay_finished = True
            return

        self.get_logger().info("Goal accepted, executing trajectory...")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_done)

    def _on_done(self, future):
        try:
            result = future.result()
            # FollowJointTrajectory_Result has error_code field in ROS1; in ROS2,
            # result type may vary by controller implementation. Log generically:
            self.get_logger().info("Replay complete. Controller returned result.")
        except Exception as e:
            self.get_logger().error(f"Replay failed: {e}")

        self._replay_finished = True


def main(args=None):
    rclpy.init(args=args)
    node = UR7eReplay()

    # If initialization failed (e.g. invalid path), exit quickly
    if node.replay_finished:
        node.destroy_node()
        rclpy.shutdown()
        return

    # Spin until replay is finished
    try:
        while rclpy.ok() and not node.replay_finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt during replay.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()



