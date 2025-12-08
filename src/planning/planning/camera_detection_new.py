import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image
# from msg import StringList

from cv_bridge import CvBridge
import numpy as np
import cv2


class ColorDetector(Node):
    def __init__(self):
        super().__init__("color_detector")

        # Publisher: detected color
        self.pub = self.create_publisher(String, "/detected_color", 10)

        # cv_bridge to convert ROS Image -> OpenCV image
        self.bridge = CvBridge()

        # Latest images
        self.color_image = None
        self.depth_image = None

        # RealSense depth scale (meters per unit)
        # For many RealSense configs, depth image is 16UC1 in millimeters, so scale = 0.001
        # Adjust if your depth image is already in meters (32FC1) or uses a different scale.
        self.depth_scale = 0.001

        # Detection thresholds
        self.depth_threshold = 1.75   # meters (~8 ft)
        self.min_area = 1000
        self.max_area = 5000

        # Subscriptions to RealSense topics
        self.color_sub = self.create_subscription(
            Image,
            "/camera/camera/color/image_raw",      # adjust if different
            self.color_callback,
            10,
        )

        self.depth_sub = self.create_subscription(
            Image,
            "/camera/camera/depth/image_rect_raw",  # or "/camera/depth/image_raw"
            self.depth_callback,
            10,
        )

        # Timer -> run detection loop ~30 Hz
        self.timer = self.create_timer(0.03, self.detect)

        self.get_logger().info("Color detector node started (using ROS image topics).")

    # ------------------------------------------------------------------
    # Callbacks: store the latest images
    # ------------------------------------------------------------------
    def color_callback(self, msg: Image):
        try:
            # Convert ROS Image to BGR OpenCV image
            self.color_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"Failed to convert color image: {e}")

    def depth_callback(self, msg: Image):
        try:
            # Keep depth as raw (16UC1 or 32FC1 depending on config)
            self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
            self.depth_encoding = msg.encoding  # optional, if you want to branch on encoding
        except Exception as e:
            self.get_logger().error(f"Failed to convert depth image: {e}")

    # ------------------------------------------------------------------
    # Main detection loop
    # ------------------------------------------------------------------
    def detect(self):
        # Wait until we have at least one frame of each
        if self.color_image is None or self.depth_image is None:
            return

        color_image = self.color_image.copy()
        depth_image = self.depth_image.copy()

        # Convert BGR -> HSV
        hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)

        # BLACK MASK
        lower_black = np.array([0, 0, 0])
        upper_black = np.array([180, 20, 20])
        mask_black = cv2.inRange(hsv, lower_black, upper_black)

        # Green / Turquoise MASK
        lower_green = np.array([150, 30, 30])
        upper_green = np.array([180, 255, 255])
        mask_green = cv2.inRange(hsv, lower_green, upper_green)

        kernel = np.ones((5,5), np.uint8)
        mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_OPEN, kernel)
        mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_CLOSE, kernel)

        # Find contours
        contours_black, _ = cv2.findContours(mask_black, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours_green, _ = cv2.findContours(mask_green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detected_color = "none"
        # msg = StringList()

        # ---- Check for black ----
        for cnt in contours_black:
            x, y, w, h = cv2.boundingRect(cnt)
            area = w * h
            if area < self.min_area or area > self.max_area:
                continue

            cx = x + w // 2
            cy = y + h // 2

            if cy < 0 or cy >= depth_image.shape[0] or cx < 0 or cx >= depth_image.shape[1]:
                continue

            depth_raw = depth_image[cy, cx]
            depth = float(depth_raw) * self.depth_scale

            if 0 < depth < self.depth_threshold:
                detected_color = "black"
                # msg.append("black")
                break

        # ---- Check for orange ----
        if detected_color == "none":
            for cnt in contours_green:
                x, y, w, h = cv2.boundingRect(cnt)
                area = w * h
                if area < self.min_area or area > self.max_area:
                    continue

                cx = x + w // 2
                cy = y + h // 2

                if cy < 0 or cy >= depth_image.shape[0] or cx < 0 or cx >= depth_image.shape[1]:
                    continue

                depth_raw = depth_image[cy, cx]
                depth = float(depth_raw) * self.depth_scale

                if 0 < depth < self.depth_threshold:
                    detected_color = "green"
                    # msg.append("green")
                    break

        # Publish detected color
        msg = String()
        msg.data = detected_color
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
