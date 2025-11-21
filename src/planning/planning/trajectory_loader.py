# trajectory_loader.py

import json
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from .trajectory_struct import Trajectory

class TrajectoryLoader:
    def __init__(self, json_path: str):
        self.json_path = json_path

    def load(self):
        """
        Returns: list[Trajectory]
        """
        with open(self.json_path, 'r') as f:
            data = json.load(f)

        trajectories = []
        for entry in data:
            pose = Pose()
            pose.position.x = entry["pose"]["x"]
            pose.position.y = entry["pose"]["y"]
            pose.position.z = entry["pose"]["z"]
            # fill orientation if available

            js = JointState()
            js.name = entry["joint_angles"]["names"]
            js.position = entry["joint_angles"]["positions"]

            traj = Trajectory(
                timestamp=entry["timestamp"],
                pose=pose,
                joint_angles=js,
                gripper_state=entry["gripper"]
            )

            trajectories.append(traj)

        return trajectories
