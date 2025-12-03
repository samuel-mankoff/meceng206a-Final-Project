#!/usr/bin/env python3
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from std_srvs.srv import Trigger


class UR7eExecutor(Node):
    def __init__(self, trajectory_file: str, speed_scale: float = 1.0):
        super().__init__('ur7e_executor')

        if speed_scale <= 0.0:
            raise ValueError("speed_scale must be > 0")

        self.speed_scale = speed_scale

        self.exec_ac = ActionClient(
            self,
            FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory'
        )

        self.gripper_cli = self.create_client(Trigger, '/toggle_gripper')

        # Parsed trajectory data
        self.joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]
        self.times = []          # t[i]
        self.positions = []      # q[i] -> list of 6 floats
        self.gripper_state = []  # g[i] -> 0/1 or similar

        # Segment structure: list of (start_idx, end_idx) index ranges into times/positions
        self.segments = []
        self.segment_index = 0   # which segment we’re executing
        self.toggle_after_segment = []  # same length as segments; bool

        self._load_from_txt(trajectory_file)
        self._build_segments()

        if not self.segments:
            self.get_logger().error("No segments built from trajectory; aborting.")
            rclpy.shutdown()
            return

        self.get_logger().info(
            f"Loaded {len(self.positions)} samples, "
            f"{len(self.segments)} segments, speed_scale={self.speed_scale}."
        )

        # Start executing the first segment
        self.execute_next_segment()

    # --------------------------------------------------
    # Loading + segmentation
    # --------------------------------------------------
    def _load_from_txt(self, trajectory_file: str):
        if not os.path.exists(trajectory_file):
            self.get_logger().error(f"Trajectory file not found: {trajectory_file}")
            rclpy.shutdown()
            return

        self.get_logger().info(f"Loading trajectory from TXT: {trajectory_file}")

        with open(trajectory_file, "r") as f:
            lines = f.readlines()

        if not lines:
            self.get_logger().error("Trajectory file is empty.")
            rclpy.shutdown()
            return

        # skip header
        data_lines = lines[1:]

        for line in data_lines:
            parts = line.strip().split()
            # Expect: time q1 q2 q3 q4 q5 q6 gripper_state
            if len(parts) < 8:
                continue

            try:
                t = float(parts[0])
                q = [float(x) for x in parts[1:7]]
                g = parts[7]
                # Try to interpret gripper state as int, fallback to string
                try:
                    g_val = int(g)
                except ValueError:
                    g_val = 1 if g.lower() in ['1', 'true', 'closed'] else 0
            except Exception as e:
                self.get_logger().warn(f"Failed to parse line: '{line.strip()}': {e}")
                continue

            self.times.append(t)
            self.positions.append(q)
            self.gripper_state.append(g_val)

        if len(self.times) < 2:
            self.get_logger().warn(
                f"Only {len(self.times)} valid samples parsed from file."
            )

    def _build_segments(self):
        """Split trajectory into segments where gripper state is constant."""
        n = len(self.times)
        if n == 0:
            return

        start_idx = 0
        prev_g = self.gripper_state[0]
        segments = []
        toggles = []

        for i in range(1, n):
            g = self.gripper_state[i]
            if g != prev_g:
                # End current segment at i-1
                segments.append((start_idx, i))
                toggles.append(True)  # toggle after this segment
                start_idx = i
                prev_g = g

        # Last segment to end
        segments.append((start_idx, n))
        toggles.append(False)  # no toggle after the very last segment by default

        self.segments = segments
        self.toggle_after_segment = toggles

        self.get_logger().info(
            f"Built segments: {self.segments}, toggles after: {self.toggle_after_segment}"
        )

    # --------------------------------------------------
    # Execution logic
    # --------------------------------------------------
    def execute_next_segment(self):
        if self.segment_index >= len(self.segments):
            self.get_logger().info("All segments completed.")
            rclpy.shutdown()
            return

        seg = self.segments[self.segment_index]
        self.get_logger().info(
            f"Executing segment {self.segment_index + 1}/{len(self.segments)}: indices {seg}"
        )
        self._execute_segment(seg)

    def _execute_segment(self, seg):
        start_idx, end_idx = seg
        if end_idx <= start_idx:
            self.get_logger().warn(f"Empty segment {seg}, skipping.")
            self._after_segment_done(success=True)
            return

        jt = JointTrajectory()
        jt.joint_names = self.joint_names

        # Use recorded times, but make them relative to the start of the segment,
        # and apply speed_scale (t_rel / speed_scale).
        t0 = self.times[start_idx]

        for i in range(start_idx, end_idx):
            point = JointTrajectoryPoint()
            point.positions = self.positions[i]

            t_rel = (self.times[i] - t0) / self.speed_scale
            if t_rel < 0.0:
                t_rel = 0.0

            sec = int(t_rel)
            nsec = int((t_rel - sec) * 1e9)

            point.time_from_start.sec = sec
            point.time_from_start.nanosec = nsec

            # You can optionally fill velocities here by finite differencing,
            # but most controllers will smooth this internally.
            jt.points.append(point)

        self._execute_joint_trajectory(jt)

    def _execute_joint_trajectory(self, joint_traj: JointTrajectory):
        self.get_logger().info('Waiting for controller action server...')
        self.exec_ac.wait_for_server()

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj

        self.get_logger().info(
            f"Sending trajectory with {len(joint_traj.points)} points to controller..."
        )
        send_future = self.exec_ac.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_sent)

    def _on_goal_sent(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Trajectory goal rejected')
            rclpy.shutdown()
            return

        self.get_logger().info('Trajectory accepted, executing...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_exec_done)

    def _on_exec_done(self, future):
        try:
            _ = future.result().result
            self.get_logger().info('Segment execution complete.')
            self._after_segment_done(success=True)
        except Exception as e:
            self.get_logger().error(f'Segment execution failed: {e}')
            self._after_segment_done(success=False)

    def _after_segment_done(self, success: bool):
        # Toggle gripper if requested for this segment
        if success and self.toggle_after_segment[self.segment_index]:
            self.get_logger().info("Toggling gripper after segment.")
            self._toggle_gripper()

        # Move to next segment
        self.segment_index += 1
        self.execute_next_segment()

    def _toggle_gripper(self):
        if not self.gripper_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('Gripper service not available')
            return

        req = Trigger.Request()
        future = self.gripper_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=0.5)
        self.get_logger().info('Gripper toggled.')


def main(args=None):
    rclpy.init(args=args)

    if len(sys.argv) < 2:
        print("Usage: ur7e_executor.py <trajectory_txt_file> [speed_scale]")
        rclpy.shutdown()
        return

    trajectory_file = sys.argv[1]
    if len(sys.argv) >= 3:
        speed_scale = float(sys.argv[2])
    else:
        speed_scale = 1.0  # 1.0 = real-time based on recorded times

    node = UR7eExecutor(trajectory_file, speed_scale=speed_scale)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
