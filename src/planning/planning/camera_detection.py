import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image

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

        self.depth_threshold = 1.75
        self.min_area = 1000
        self.max_area = 5000

        self.timer = self.create_timer(0.03, self.detect)
        self.get_logger().info("Color detector node started (green + orange).")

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
        # GREEN MASK
        # ---------------------------------------------------
        lower_green = np.array([165, 200, 170])
        upper_green = np.array([185, 255, 255])
        mask_green = cv2.inRange(hsv, lower_green, upper_green)

        # ---------------------------------------------------
        # ORANGE MASK
        # ---------------------------------------------------
        lower_orange = np.array([10, 120, 150])
        upper_orange = np.array([25, 255, 255])
        mask_orange = cv2.inRange(hsv, lower_orange, upper_orange)

        kernel = np.ones((5, 5), np.uint8)
        mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_OPEN, kernel)
        mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_CLOSE, kernel)

        mask_orange = cv2.morphologyEx(mask_orange, cv2.MORPH_OPEN, kernel)
        mask_orange = cv2.morphologyEx(mask_orange, cv2.MORPH_CLOSE, kernel)

        # Find contours
        contours_green, _ = cv2.findContours(mask_green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours_orange, _ = cv2.findContours(mask_orange, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detected_color = "none"

        # ---------------------------------------------------
        # GREEN CHECK
        # ---------------------------------------------------
        for cnt in contours_green:
            x, y, w, h = cv2.boundingRect(cnt)
            area = w * h
            if area < self.min_area or area > self.max_area:
                continue

            cx = x + w // 2
            cy = y + h // 2
            depth = depth_image[cy, cx] * self.depth_scale

            if depth < self.depth_threshold:
                detected_color = "green"
                break

        # ---------------------------------------------------
        # ORANGE CHECK
        # ---------------------------------------------------
        if detected_color == "none":
            for cnt in contours_orange:
                x, y, w, h = cv2.boundingRect(cnt)
                area = w * h
                if area < self.min_area or area > self.max_area:
                    continue

                cx = x + w // 2
                cy = y + h // 2
                depth = depth_image[cy, cx] * self.depth_scale

                if depth < self.depth_threshold:
                    detected_color = "orange"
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
