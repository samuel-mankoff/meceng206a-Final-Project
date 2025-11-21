import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PointStamped 
import time
import numpy as np
import tf2_ros

from scipy.spatial.transform import Rotation 


class TransformCubePose(Node):
    def __init__(self):
        super().__init__('transform_cube_pose')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cube_pose_sub = self.create_subscription(
            PointStamped,
            '/cube_pose',
            self.cube_pose_callback,
            10
        )


        rclpy.spin_once(self, timeout_sec=2)
        self.cube_pose = None

        self.cube_pose_pub = self.create_publisher(PointStamped, '/cube_pose_base_link', 10) # Please ensure this is filled


    # def cube_pose_callback(self, msg: PointStamped):
    #     time.sleep(10)
    #     if self.cube_pose is None:
    #         self.cube_pose = self.transform_cube_pose(msg)

    #     self.get_logger().info('Received cube pose')

    # def transform_cube_pose(self, msg: PointStamped):
    #     """ 
    #     Transform point into base_link frame
    #     Args: 
    #         - msg: PointStamped - The message from /cube_pose, of the position of the cube in camera_depth_optical_frame
    #     Returns:
    #         Point: point in base_link_frame in form [x, y, z]
    #     """
    #     try:

    #         t1 = self.tf_buffer.lookup_transform('base_link', 'camera_depth_optical_frame', rclpy.time.Time())
    #         print("L12345")
    #     except:
    #         # raise ValueError 
    #         print("P12345")
    #         t1 = None

    #     print("T1: ", t1)
    #     translation = t1.transform.translation
    #     rotation = t1.transform.rotation

    #     quat = [rotation.x, rotation.y, rotation.z, rotation.w]

    #     rotation_matrix = Rotation.from_quat(quat).as_matrix()

    #     homo_matrix = np.identity(4)
    #     homo_matrix[:3, :3] = rotation_matrix
    #     homo_matrix[0,3] = translation.x
    #     homo_matrix[1,3] = translation.y
    #     homo_matrix[2, 3] = translation.z

    #     point = np.array([[msg.point.x], [msg.point.y], [msg.point.z], [1]])

    #     result = homo_matrix @ point

    #     cube_pose = PointStamped()
    #     # Fill in message
    #     cube_pose.header.frame_id = 'base_link'
    #     cube_pose.header.stamp = self.get_clock().now().to_msg()
    #     cube_pose.point.x = float(result[0][0])
    #     cube_pose.point.y = float(result[1][0])
    #     cube_pose.point.z = float(result[2][0])


    #     if self.cube_pose is not None:
    #         self.cube_pose_pub.publish(self.cube_pose)

    def cube_pose_callback(self, msg: PointStamped):
        # Use a non-blocking sleep or better handling of timeouts instead of time.sleep(10)
        # You can check if the transform is available instead of sleeping unnecessarily.
        
        if self.cube_pose is None:
            self.cube_pose = self.transform_cube_pose(msg)

        if self.cube_pose is not None:
            self.get_logger().info('Received and transformed cube pose')
            self.cube_pose_pub.publish(self.cube_pose)
        else:
            self.get_logger().warn('Transform failed, cube pose not updated.')

    def transform_cube_pose(self, msg: PointStamped):
        """ 
        Transform point into base_link frame
        Args: 
            - msg: PointStamped - The message from /cube_pose, of the position of the cube in camera_depth_optical_frame
        Returns:
            Point: point in base_link_frame in form [x, y, z]
        """
        try:
            # Try to get the transform
            t1 = self.tf_buffer.lookup_transform('base_link', 'camera_depth_optical_frame', rclpy.time.Time())
            self.get_logger().info("Transform found!")
        except Exception as e:
            self.get_logger().error(f"Transform lookup failed: {e}")
            return None  # Return None if transform lookup fails

        # If we got the transform, continue processing
        translation = t1.transform.translation
        rotation = t1.transform.rotation

        quat = [rotation.x, rotation.y, rotation.z, rotation.w]

        # Convert quaternion to rotation matrix
        rotation_matrix = Rotation.from_quat(quat).as_matrix()

        # Create homogeneous transformation matrix
        homo_matrix = np.identity(4)
        homo_matrix[:3, :3] = rotation_matrix
        homo_matrix[0, 3] = translation.x
        homo_matrix[1, 3] = translation.y
        homo_matrix[2, 3] = translation.z

        # Create a 4x1 matrix for the point
        point = np.array([[msg.point.x], [msg.point.y], [msg.point.z], [1]])

        # Apply the transformation
        result = homo_matrix @ point

        # Create a new PointStamped message for the transformed cube pose
        cube_pose = PointStamped()
        cube_pose.header.frame_id = 'base_link'
        cube_pose.header.stamp = self.get_clock().now().to_msg()
        cube_pose.point.x = float(result[0][0])
        cube_pose.point.y = float(result[1][0])
        cube_pose.point.z = float(result[2][0])

        return cube_pose  # Return the transformed pose




def main(args=None):
    rclpy.init(args=args)
    node = TransformCubePose()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()