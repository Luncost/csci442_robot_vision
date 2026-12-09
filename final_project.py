import pyrealsense2 as rs
import numpy as np
import cv2
import os
import math
import time
import serial                          # Pico encoder link (see pico_reader.py)
import robot_controller as controller  # Maestro: wheels, head, waist, arms
from config import PICO_PORT
from pico_reader import get_counts
os.environ["DISPLAY"] = ':0.0'

x_goal_markers = [0, -42, -42, -42, 38, 38, 38, 0]
y_goal_markers = [0, 10, 76, 168, 168, 106, 10, 0]

pipeline = rs.pipeline()
config = rs.config()

aruco_dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_7X7_250) 


L_COUNTS_PER_REV = 2325                 # encoder counts per wheel rotation
R_COUNTS_PER_REV = 3300 
WHEEL_CIRCUMFERENCE = 6 * math.pi            # inches
WHEEL_BASE = 16 + 5 / 16              # inches, wheel center to wheel center
L_COUNTS_PER_INCH = L_COUNTS_PER_REV / WHEEL_CIRCUMFERENCE
R_COUNTS_PER_INCH = R_COUNTS_PER_REV / WHEEL_CIRCUMFERENCE


def coords_to_encoder_values(x0, y0, heading, x1, y1):
    """
    Convert a move from (x0, y0) facing `heading` (radians, 0 = +x axis,
    counter-clockwise positive) to (x1, y1), all in inches, into encoder counts.

    Returns (turn, drive, new_heading):
      turn  = (left_counts, right_counts) to rotate in place toward the goal
      drive = (left_counts, right_counts) to drive straight to the goal
    """
    dx = x1 - x0
    dy = y1 - y0

    # Already at the goal: don't move, keep the current heading
    if math.hypot(dx, dy) < 0.01:
        return (0, 0), (0, 0), heading

    # Angle to turn, wrapped to [-pi, pi] so the robot takes the short way
    target_heading = math.atan2(dy, dx)
    turn_angle = math.atan2(math.sin(target_heading - heading),
                            math.cos(target_heading - heading))

    # Turn in place: each wheel travels an arc of radius WHEEL_BASE / 2
    turn_inches = (WHEEL_BASE / 2) * turn_angle
    turn = (-round(turn_inches * L_COUNTS_PER_INCH),   # CCW turn: left back,
            round(turn_inches * R_COUNTS_PER_INCH))    # right forward

    # Straight drive
    drive_inches = math.hypot(dx, dy)
    drive = (round(drive_inches * L_COUNTS_PER_INCH),
             round(drive_inches * R_COUNTS_PER_INCH))
    return turn, drive, target_heading


# --------------------------------------------------
# DRIVING TO ENCODER TARGETS
# --------------------------------------------------

DRIVE_SPEED = 0.4       # -1.0 to 1.0, speed for straight moves
TURN_SPEED = 0.3        # speed for turning in place
MOVE_TIMEOUT = 30       # seconds before a single move gives up


def reset_encoders(pico):
    pico.reset_input_buffer()
    pico.write(b"RESET\n")
    pico.readline()     # "OK"


SETTLE_TIME = 0.2      # seconds to pause between moves
START_HEADING = math.pi / 2   # robot starts at (0, 0) facing +y


class PathFollower:
    """
    Non-blocking path follower. Call step() once per camera frame; each call
    reads the encoders, updates the wheels, and returns right away.

    pause() stops the wheels and freezes the path; resume() picks the current
    move back up where it left off (the encoders keep their counts).
    """

    def __init__(self, robot, pico, xs, ys, on_waypoint=None):
        """
        on_waypoint: optional function called (with the robot stopped) each
        time a waypoint is reached, as on_waypoint(goal_x, goal_y).
        """
        self.robot = robot
        self.pico = pico
        self.on_waypoint = on_waypoint
        self.paused = False
        self.move = None              # the move in progress, or None
        self.settle_until = 0.0

        # Plan every move up front:
        #   ("move", label, left_target, right_target, speed)
        #   ("waypoint", goal_x, goal_y)  -> call on_waypoint here
        self.moves = []
        x, y, heading = 0.0, 0.0, START_HEADING
        for goal_x, goal_y in zip(xs, ys):
            turn, drive, heading = coords_to_encoder_values(x, y, heading, goal_x, goal_y)
            label = "({}, {})".format(goal_x, goal_y)
            if turn != (0, 0):
                self.moves.append(("move", "turn toward " + label, turn[0], turn[1], TURN_SPEED))
            if drive != (0, 0):
                self.moves.append(("move", "drive to " + label, drive[0], drive[1], DRIVE_SPEED))
            self.moves.append(("waypoint", goal_x, goal_y))
            x, y = goal_x, goal_y

    @property
    def done(self):
        return self.move is None and not self.moves

    def pause(self):
        if not self.paused:
            self.paused = True
            self.robot.stop_wheels()

    def resume(self):
        if self.paused and self.move is not None:
            # Don't count paused time against the move's timeout
            self.move["start"] = time.time() - self.move["elapsed"]
        self.paused = False

    def _start_next_move(self):
        _, label, left_target, right_target, speed = self.moves.pop(0)
        print("Starting:", label, (left_target, right_target))
        reset_encoders(self.pico)
        self.move = {
            "left_target": left_target,
            "right_target": right_target,
            "left_dir": (left_target > 0) - (left_target < 0),     # +1, -1 or 0
            "right_dir": (right_target > 0) - (right_target < 0),
            "speed": speed,
            "start": time.time(),
            "elapsed": 0.0,
        }

    def _finish_move(self):
        self.robot.stop_wheels()
        self.move = None
        self.settle_until = time.time() + SETTLE_TIME

    def step(self):
        """Advance the path by one tick. Safe to call when paused or done."""
        if self.paused or self.done or time.time() < self.settle_until:
            return

        if self.move is None:
            if self.moves[0][0] == "waypoint":
                _, goal_x, goal_y = self.moves.pop(0)
                print("Reached waypoint ({}, {})".format(goal_x, goal_y))
                if self.on_waypoint:
                    self.on_waypoint(goal_x, goal_y)    # robot is stopped here
                self.settle_until = time.time() + SETTLE_TIME
                return
            self._start_next_move()

        m = self.move
        m["elapsed"] = time.time() - m["start"]
        if m["elapsed"] > MOVE_TIMEOUT:
            print("Move timed out")
            self._finish_move()
            return

        counts = get_counts(self.pico)
        if counts is None:
            return
        left, right = counts

        left_done = m["left_dir"] == 0 or abs(left) >= abs(m["left_target"])
        right_done = m["right_dir"] == 0 or abs(right) >= abs(m["right_target"])

        if left_done and right_done:
            self._finish_move()
        else:
            self.robot.drive(0 if left_done else m["left_dir"] * m["speed"],
                             0 if right_done else m["right_dir"] * m["speed"])


# --------------------------------------------------
# ARUCO SCAN AT EACH WAYPOINT
# --------------------------------------------------

SCAN_PAN_POSITIONS = [0.0, 0.4, 0.8, 1.0]   # head pan, 0 = left, 1 = right
SCAN_SETTLE_TIME = 0.4     # seconds to let the head stop moving before looking
SCAN_LOOK_FRAMES = 5       # frames to check for tags at each pan position
POINT_HOLD_TIME = 1.0      # seconds to hold the head on the chosen tag
HEAD_PAN_CENTER = 0.5

aruco_detector = cv2.aruco.ArucoDetector(aruco_dictionary, cv2.aruco.DetectorParameters())
seen_tags = []             # one (tag ID, special) per waypoint, in visit order (duplicates allowed)

# Special tags have red/orange paper directly beneath them. Look in a strip
# just below the tag for those colors.
SPECIAL_GAP = 0.1          # skip this much (fraction of tag height) below the tag's bottom edge
SPECIAL_STRIP = 0.5        # strip height as a fraction of the tag's height
SPECIAL_MIN_FRACTION = 0.4 # fraction of strip pixels that must be red/orange
# HSV ranges (OpenCV hue is 0-179); red wraps around 0
RED_ORANGE_RANGES = [((0, 120, 80), (25, 255, 255)),
                     ((165, 120, 80), (179, 255, 255))]


def is_special(image, tag_corners):
    """True if the area just below the tag is mostly red/orange paper."""
    x, y, w, h = cv2.boundingRect(tag_corners[0].astype(np.int32))
    y0 = y + h + int(h * SPECIAL_GAP)
    y1 = min(y0 + max(int(h * SPECIAL_STRIP), 1), image.shape[0])
    x0, x1 = max(x, 0), min(x + w, image.shape[1])
    if y0 >= y1 or x0 >= x1:
        return False       # tag is at the bottom of the frame, nothing below to check

    roi = cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    color = np.zeros(roi.shape[:2], np.uint8)
    for lo, hi in RED_ORANGE_RANGES:
        color |= cv2.inRange(roi, lo, hi)
    return cv2.countNonZero(color) / color.size >= SPECIAL_MIN_FRACTION


def format_tags(tags):
    return ["{}*".format(i) if special else str(i) for i, special in tags]


# --------------------------------------------------
# OBSTACLE CHECK (depth camera)
# --------------------------------------------------

METERS_TO_INCHES = 39.3701
OBSTACLE_STOP_DIST = 18.0    # inches: pause the path if something is closer than this
OBSTACLE_CLEAR_DIST = 22.0   # inches: resume once it's farther than this (avoids flicker)
# Region of the depth image treated as "directly in front", as fractions of width/height
OBSTACLE_ROI_X = (0.35, 0.65)
OBSTACLE_ROI_Y = (0.30, 0.70)

depth_to_inches = None       # set after pipeline.start(); raw depth units -> inches
latest_depth = None          # most recent depth image in inches (float array)


def grab_frame():
    """Get one color frame from the RealSense, or None. Also updates latest_depth."""
    global latest_depth
    frames = pipeline.wait_for_frames()

    depth_frame = frames.get_depth_frame()
    if depth_frame:
        latest_depth = np.asanyarray(depth_frame.get_data()) * depth_to_inches

    color_frame = frames.get_color_frame()
    if not color_frame:
        return None
    return np.asanyarray(color_frame.get_data())


def front_distance(depth_in):
    """Distance in inches to the nearest thing in the center of the view, or None."""
    if depth_in is None:
        return None
    h, w = depth_in.shape
    roi = depth_in[int(h * OBSTACLE_ROI_Y[0]):int(h * OBSTACLE_ROI_Y[1]),
                   int(w * OBSTACLE_ROI_X[0]):int(w * OBSTACLE_ROI_X[1])]
    valid = roi[roi > 0]           # 0 = no depth reading
    if valid.size < 50:
        return None
    # 5th percentile instead of min so a few noisy pixels don't trigger a stop
    return float(np.percentile(valid, 5))


def show(image):
    cv2.imshow("RealSense Color", image)
    cv2.waitKey(1)


def point_camera_to_target(goal_x=None, goal_y=None):
    """
    Sweep the head across SCAN_PAN_POSITIONS looking for ArUco tags, then point
    the head at the closest one and record its ID in seen_tags.

    "Closest" = the tag that looks biggest in the image, which assumes every
    tag is printed the same size.

    Returns the closest tag's ID, or None if no tag was seen.
    """
    # Don't scan at the origin
    if (goal_x, goal_y) == (0, 0):
        return None

    best_id, best_area, best_pan, best_special = None, 0.0, HEAD_PAN_CENTER, False

    for pan in SCAN_PAN_POSITIONS:
        robot.set_head_pan(pan)

        # Keep reading frames while the head moves so the view stays live
        # and stale frames are flushed
        settle_end = time.time() + SCAN_SETTLE_TIME
        while time.time() < settle_end:
            image = grab_frame()
            if image is not None:
                show(image)

        for _ in range(SCAN_LOOK_FRAMES):
            image = grab_frame()
            if image is None:
                continue
            grey = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = aruco_detector.detectMarkers(grey)
            if ids is not None:
                for tag_id, tag_corners in zip(ids.flatten().tolist(), corners):
                    area = cv2.contourArea(tag_corners[0])
                    if area > best_area:
                        best_id, best_area, best_pan = tag_id, area, pan
                        best_special = is_special(image, tag_corners)
                # Draw after the color check so the overlay doesn't count as red
                cv2.aruco.drawDetectedMarkers(image, corners, ids)
            show(image)

    if best_id is None:
        print("  No tag found at waypoint ({}, {})".format(goal_x, goal_y))
    else:
        print("  Closest tag at waypoint ({}, {}): {}{}".format(
            goal_x, goal_y, best_id, " (special)" if best_special else ""))
        seen_tags.append((best_id, best_special))

        # Point at it for a moment
        robot.set_head_pan(best_pan)
        hold_end = time.time() + POINT_HOLD_TIME
        while time.time() < hold_end:
            image = grab_frame()
            if image is not None:
                show(image)

    robot.set_head_pan(HEAD_PAN_CENTER)
    return best_id


robot = controller.RobotController(simulation_mode=False)
pico = serial.Serial(PICO_PORT, 115200, timeout=1)
time.sleep(0.1)

path = PathFollower(robot, pico, x_goal_markers, y_goal_markers,
                    on_waypoint=point_camera_to_target)


config.enable_stream(
    rs.stream.color,
    640, 480,
    rs.format.bgr8,
    30
    )

config.enable_stream(
    rs.stream.depth,
    640, 480,
    rs.format.z16,
    30
    )

profile = pipeline.start(config)
depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()  # meters per unit
depth_to_inches = depth_scale * METERS_TO_INCHES
robot.set_head_pan(HEAD_PAN_CENTER)
robot.set_head_tilt(0.3)

tags_reported = False
blocked = False


try:
    while True:
            image = grab_frame()
            if image is None:
                continue

            # ---- Pause the path while something is directly in front ----
            dist = front_distance(latest_depth)
            if not blocked and dist is not None and dist < OBSTACLE_STOP_DIST:
                blocked = True
                path.pause()
                print("Obstacle at {:.1f} in, pausing".format(dist))
            elif blocked and dist is not None and dist > OBSTACLE_CLEAR_DIST:
                blocked = False
                path.resume()
                print("Path clear, resuming")

            path.step()     # advance the path one tick (does nothing while paused)

            if path.done and not tags_reported:
                if seen_tags:
                    print("Path complete. ArUco tags seen:", format_tags(seen_tags))
                else:
                    print("Path complete. No ArUco tags seen.")
                tags_reported = True

            cv2.imshow("RealSense Color", image)

            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

finally:
    robot.stop_wheels()
    pipeline.stop()
    cv2.destroyAllWindows()
    robot.close()
    pico.close()
