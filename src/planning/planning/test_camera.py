import cv2
import numpy as np
import pyrealsense2 as rs
import time

# Initialize RealSense pipeline
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

profile = pipeline.start(config)

print("Warming up camera...")
time.sleep(3)
print("Starting detection.")

depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()

print("Depth scale:", depth_scale)

# Depth range in meters
min_depth = 0.75
max_depth = 1.1

# Area thresholds
min_area = 100
max_area = 5000

kernel = np.ones((5,5), np.uint8)

try:
    while True:
        # Wait for frames
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()

        if not color_frame or not depth_frame:
            continue

        # Convert images
        color_image = np.asanyarray(color_frame.get_data())
        depth_image = np.asanyarray(depth_frame.get_data())

        H, W = depth_image.shape

        # ------------------------------------------
        # CENTER DEPTH (more stable)
        # ------------------------------------------
        center_x = W // 2
        center_y = H // 2
        center_depth = depth_image[center_y, center_x] * depth_scale

        cv2.circle(color_image, (center_x, center_y), 4, (255, 255, 255), -1)
        cv2.putText(color_image, f"Center depth: {center_depth:.2f} m",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)

        # Convert to HSV
        hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)

        # ---------------------------
        # BLACK MASK
        # ---------------------------
        lower_black = np.array([0, 0, 0])
        upper_black = np.array([180, 255, 60])
        mask_black = cv2.inRange(hsv, lower_black, upper_black)

        # ---------------------------
        # ORANGE MASK
        # ---------------------------
        lower_orange = np.array([10, 120, 150])
        upper_orange = np.array([25, 255, 255])
        mask_orange = cv2.inRange(hsv, lower_orange, upper_orange)

        # Clean masks
        mask_black = cv2.morphologyEx(mask_black, cv2.MORPH_OPEN, kernel)
        mask_black = cv2.morphologyEx(mask_black, cv2.MORPH_CLOSE, kernel)

        mask_orange = cv2.morphologyEx(mask_orange, cv2.MORPH_OPEN, kernel)
        mask_orange = cv2.morphologyEx(mask_orange, cv2.MORPH_CLOSE, kernel)

        # Find contours
        contours_black, _ = cv2.findContours(mask_black, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours_orange, _ = cv2.findContours(mask_orange, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # ---------------------------
        # BLACK DETECTION
        # ---------------------------
        for cnt in contours_black:
            x, y, w, h = cv2.boundingRect(cnt)
            area = w * h
            if area < min_area or area > max_area:
                continue

            # Use OBJECT DEPTH if possible
            cx = x + w // 2
            cy = y + h // 2
            depth_m = depth_image[cy, cx] * depth_scale

            # Fall back to center depth if object depth is invalid/zero
            if depth_m <= 0:
                depth_m = center_depth

            # Filter using center depth reference
            if min_depth < depth_m < max_depth:
                cv2.rectangle(color_image, (x, y), (x + w, y + h), (0, 0, 255), 2)
                cv2.putText(color_image, f"BLACK {depth_m:.2f}m", (x, y-5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # ---------------------------
        # ORANGE DETECTION
        # ---------------------------
        for cnt in contours_orange:
            x, y, w, h = cv2.boundingRect(cnt)
            area = w * h
            if area < min_area or area > max_area:
                continue

            # Use OBJECT DEPTH if possible
            cx = x + w // 2
            cy = y + h // 2
            depth_m = depth_image[cy, cx] * depth_scale

            # Fall back to center depth
            if depth_m <= 0:
                depth_m = center_depth

            if min_depth < depth_m < max_depth:
                cv2.rectangle(color_image, (x, y), (x + w, y + h), (0, 165, 255), 2)
                cv2.putText(color_image, f"ORANGE {depth_m:.2f}m", (x, y - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 165, 255), 2)

        # Display
        cv2.imshow("Color Detection", color_image)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
