import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import pyrealsense2 as rs
import numpy as np
import cv2


class ColorDetector(Node):
    def __init__(self):
        super().__init__("color_detector")

        self.pub = self.create_publisher(String, "/detected_color", 10)

        # RealSense setup
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

        profile = self.pipeline.start(self.config)
        depth_sensor = profile.get_device().first_depth_sensor()
        self.depth_scale = depth_sensor.get_depth_scale()

        # <<< MATCH THE GOOD CODE >>>
        self.min_depth = 0.75
        self.max_depth = 1.1
        self.min_area = 500
        self.max_area = 1000

        self.kernel = np.ones((5, 5), np.uint8)

        self.timer = self.create_timer(0.03, self.detect)
        self.get_logger().info("Color detector node started (green + blue).")

    def detect(self):
        frames = self.pipeline.wait_for_frames()
        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()

        if not depth_frame or not color_frame:
            return

        color_image = np.asanyarray(color_frame.get_data())
        depth_image = np.asanyarray(depth_frame.get_data())

        hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)

        # ---------------------------------------------------
        # BLUE MASK (same as good script)
        # ---------------------------------------------------
        lower_blue = np.array([95, 80, 40])
        upper_blue = np.array([130, 255, 255])
        mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)

        # ---------------------------------------------------
        # GREEN MASK (same as good script)
        # ---------------------------------------------------
        lower_green = np.array([60, 60, 40])
        upper_green = np.array([100, 255, 255])
        mask_green = cv2.inRange(hsv, lower_green, upper_green)

        # Clean masks
        mask_blue = cv2.morphologyEx(mask_blue, cv2.MORPH_OPEN, self.kernel)
        mask_blue = cv2.morphologyEx(mask_blue, cv2.MORPH_CLOSE, self.kernel)

        mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_OPEN, self.kernel)
        mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_CLOSE, self.kernel)

        # Find contours
        contours_blue, _ = cv2.findContours(mask_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours_green, _ = cv2.findContours(mask_green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detected_color = "none"

        # ---------------------------------------------------
        # BLUE DETECTION  (matches good script)
        # ---------------------------------------------------
        for cnt in contours_blue:
            x, y, w, h = cv2.boundingRect(cnt)
            area = w * h

            if area < self.min_area or area > self.max_area:
                continue

            cx = x + w // 2
            cy = y + h // 2

            depth_m = depth_image[cy, cx] * self.depth_scale

            if self.min_depth < depth_m < self.max_depth:
                detected_color = "blue"
                break

        # ---------------------------------------------------
        # GREEN DETECTION  (matches good script)
        # ---------------------------------------------------
        if detected_color == "none":
            for cnt in contours_green:
                x, y, w, h = cv2.boundingRect(cnt)
                area = w * h

                if area < self.min_area or area > self.max_area:
                    continue

                cx = x + w // 2
                cy = y + h // 2

                depth_m = depth_image[cy, cx] * self.depth_scale

                if self.min_depth < depth_m < self.max_depth:
                    detected_color = "green"
                    break

        # Publish result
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
