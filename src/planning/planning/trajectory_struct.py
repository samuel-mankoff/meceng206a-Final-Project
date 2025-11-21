# trajectory_struct.py

from dataclasses import dataclass
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState

@dataclass
class Trajectory:
    timestamp: float
    pose: Pose
    joint_angles: JointState
    gripper_state: bool   # or int, string, whatever you prefer
