import cv2
import pyrealsense2
from realsense_depth import *
from ultralytics import YOLO
import numpy as np

# Initialize the RealSense pipeline
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

# Start the pipeline
profile = pipeline.start(config)

device = profile.get_device()
depth_sensor = device.first_depth_sensor()
device.hardware_reset()

depth_scale=depth_sensor.get_depth_scale()

model = YOLO('model.pt')

try:
    while True:
        # Wait for a new frame
        frames = pipeline.wait_for_frames()

        # Get the color frame
        color_frame = frames.get_color_frame()
        # Convert the color frame to a numpy array
        color_image = np.asanyarray(color_frame.get_data())

        results = model(color_image)

        results = results[0]

        print(results)

        bboxes = np.array(results.boxes.xyxy.cpu(), dtype="int")

        for bbox in bboxes:
            (x, y, x2, y2) = bbox
            print("x", x, "y", x)
            cv2.rectangle(color_image, (x, y), (x2, y2), (0, 0, 225), 2)

        cv2.imshow("Img", color_image)

        # Check for key press
        if cv2.waitKey(1) == ord('q'):
            break

finally:
    # Stop the pipeline
    pipeline.stop()

# Close all OpenCV windows
cv2.destroyAllWindows()
