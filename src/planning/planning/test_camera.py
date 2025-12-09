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
min_area = 500
max_area = 1000

kernel = np.ones((5,5), np.uint8)

try:
    while True:
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        depth_frame = pipeline.wait_for_frames().get_depth_frame()

        if not color_frame or not depth_frame:
            continue

        color_image = np.asanyarray(color_frame.get_data())
        depth_image = np.asanyarray(depth_frame.get_data())

        H, W = depth_image.shape
        center_x = W // 2
        center_y = H // 2
        center_depth = depth_image[center_y, center_x] * depth_scale

        cv2.circle(color_image, (center_x, center_y), 4, (255,255,255), -1)
        cv2.putText(color_image, f"Center depth: {center_depth:.2f} m",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)

        hsv = cv2.cvtColor(color_image, cv2.COLOR_BGR2HSV)

        # --- BLUE MASK ---
        lower_blue = np.array([95, 80, 40])
        upper_blue = np.array([130, 255, 255])
        mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)

        # --- GREEN MASK ---
        lower_green = np.array([60, 60, 40])
        upper_green = np.array([100, 255, 255])
        mask_green = cv2.inRange(hsv, lower_green, upper_green)

        # Clean masks
        mask_blue = cv2.morphologyEx(mask_blue, cv2.MORPH_OPEN, kernel)
        mask_blue = cv2.morphologyEx(mask_blue, cv2.MORPH_CLOSE, kernel)

        mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_OPEN, kernel)
        mask_green = cv2.morphologyEx(mask_green, cv2.MORPH_CLOSE, kernel)

        # Find contours
        contours_blue, _ = cv2.findContours(mask_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours_green, _ = cv2.findContours(mask_green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detections = []

        # --- BLUE DETECTION ---
        for cnt in contours_blue:
            x, y, w, h = cv2.boundingRect(cnt)
            area = w*h
            if area < min_area or area > max_area:
                continue

            cx = x + w//2
            cy = y + h//2
            depth_m = depth_image[cy, cx] * depth_scale
            if depth_m <= 0:
                depth_m = center_depth

            if min_depth < depth_m < max_depth:
                detections.append({
                    "color": "blue",
                    "depth": depth_m,
                    "bbox": (x, y, w, h)
                })

        # --- GREEN DETECTION ---
        for cnt in contours_green:
            x, y, w, h = cv2.boundingRect(cnt)
            area = w*h
            if area < min_area or area > max_area:
                continue

            cx = x + w//2
            cy = y + h//2
            depth_m = depth_image[cy, cx] * depth_scale
            if depth_m <= 0:
                depth_m = center_depth

            if min_depth < depth_m < max_depth:
                detections.append({
                    "color": "green",
                    "depth": depth_m,
                    "bbox": (x, y, w, h)
                })

        # Sort by depth
        detections.sort(key=lambda d: d["depth"])

        # Draw results
        for det in detections:
            x, y, w, h = det["bbox"]
            depth_m = det["depth"]

            if det["color"] == "blue":
                box_color = (255,0,0)
            else:  # green
                box_color = (0,255,0)

            cv2.rectangle(color_image, (x,y), (x+w, y+h), box_color, 2)
            cv2.putText(color_image, f"{det['color']} {depth_m:.2f}m",
                        (x, y-5), cv2.FONT_HERSHEY_SIMPLEX, 0.7, box_color, 2)

        if len(detections) > 0:
            print("Closest object:", detections[0])

        cv2.imshow("Color Detection", color_image)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
