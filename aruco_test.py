import os
import cv2
import numpy as np
import pyrealsense2 as rs

os.environ.setdefault("DISPLAY", ":0.0")

# ArUco detector (OpenCV 4.7+ API)
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_7X7_250)
parameters = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)

# RealSense color stream
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
pipeline.start(config)

last_ids = None

try:
    while True:
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        if not color_frame:
            continue

        image = np.asanyarray(color_frame.get_data())
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        corners, ids, rejected = detector.detectMarkers(gray)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(image, corners, ids)

        # Only print when the set of visible markers changes
        current = None if ids is None else sorted(ids.flatten().tolist())
        if current != last_ids:
            print("Detected markers:", current)
            last_ids = current

        cv2.imshow("ArUco Test", image)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
