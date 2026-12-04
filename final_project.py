import pyrealsense2 as rs
import numpy as np
import cv2
import os
import time
import serial                          # Pico encoder link (see pico_reader.py)
import robot_controller as controller  # Maestro: wheels, head, waist, arms
os.environ["DISPLAY"] = ':0.0'

pipeline = rs.pipeline()
config = rs.config()

config.enable_stream(
    rs.stream.color,
    640, 480,
    rs.format.bgr8,
    30
    )

pipeline.start(config)

try:
    while True:
            frames = pipeline.wait_for_frames()
            
            color_frame = frames.get_color_frame()
            
            if not color_frame:
                continue

            image = np.asanyarray(color_frame.get_data())

            cv2.imshow("RealSense Color", image)
            
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
