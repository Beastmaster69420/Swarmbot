
import cv2
import math
import threading
import time

from config import (
    BOT_IDS,
    OBSTACLE_IDS,
    GOAL_IDS,
    OBJECT_IDS,
)
from core.state import state, GOAL_MEMORY_SECONDS
from vision.aruco import ArucoDetector
from vision.calibration import ArenaCalibration


class VisionTracker:
    def __init__(self):
        self.detector = ArucoDetector()
        self.calibration = ArenaCalibration()

        self.running = False
        self.thread = None
        self.last_frame_id = -1

    def process_frame(self, frame):
        frame = frame.copy()

        markers = self.detector.detect(frame)

        # TEMPORARY DIAGNOSTIC
        print(
            "[DETECTED MARKER IDS]",
            sorted(markers.keys())
        )

        self.detector.draw(frame, markers)

        self.calibration.update(markers)

        if not self.calibration.ready:
            with state.lock:
                state.camera_status = "Waiting for corner markers"
            return frame

        now = time.time()

        new_obstacles = {}
        new_goals = {}
        new_objects = {}

        with state.lock:
            state.homography = self.calibration.homography
            state.calibration_last_seen = self.calibration.last_update

            for marker_id, corners in markers.items():

                # ==========================================
                # ROBOT TRACKING
                # ==========================================
                if marker_id in BOT_IDS:
                    pose = self.calibration.marker_pose(corners)

                    if pose is None:
                        continue

                    bot = state.bots.get(marker_id)

                    if bot is None:
                        continue

                    x, y, theta = pose

                    if not bot.visible:
                        bot.x = x
                        bot.y = y
                        bot.theta = theta
                    else:
                        bot.x = 0.55 * bot.x + 0.45 * x
                        bot.y = 0.55 * bot.y + 0.45 * y

                        angle_difference = (
                            theta - bot.theta + math.pi
                        ) % (2 * math.pi) - math.pi

                        bot.theta = (
                            bot.theta
                            + 0.40 * angle_difference
                            + math.pi
                        ) % (2 * math.pi) - math.pi

                    bot.visible = True
                    bot.last_seen = now

                # ==========================================
                # OBSTACLE TRACKING
                # ==========================================
                elif marker_id in OBSTACLE_IDS:
                    pose = self.calibration.marker_pose(corners)

                    if pose is not None:
                        new_obstacles[marker_id] = pose[:2]

                # ==========================================
                # GOAL TRACKING
                # ==========================================
                elif marker_id in GOAL_IDS:
                    pose = self.calibration.marker_pose(corners)

                    print(
                        f"[GOAL DEBUG] ID={marker_id}, "
                        f"Pose={pose}, "
                        f"Calibration ready={self.calibration.ready}"
                    )

                    if pose is not None:
                        new_goals[marker_id] = pose[:2]

                # ==========================================
                # MOVABLE OBJECT TRACKING
                # ==========================================
                elif marker_id in OBJECT_IDS:
                    pose = self.calibration.marker_pose(corners)

                    if pose is None:
                        continue

                    obj = state.objects.get(marker_id)

                    if obj is None:
                        continue

                    x, y, theta = pose

                    obj.previous_x = obj.x if obj.visible else None
                    obj.previous_y = obj.y if obj.visible else None

                    if not obj.visible:
                        obj.x = x
                        obj.y = y
                        obj.theta = theta
                    else:
                        obj.x = 0.55 * obj.x + 0.45 * x
                        obj.y = 0.55 * obj.y + 0.45 * y

                        angle_difference = (
                            theta - obj.theta + math.pi
                        ) % (2 * math.pi) - math.pi

                        obj.theta = (
                            obj.theta
                            + 0.40 * angle_difference
                            + math.pi
                        ) % (2 * math.pi) - math.pi

                    obj.visible = True
                    obj.last_seen = now

                    new_objects[marker_id] = (obj.x, obj.y)

            # ==========================================
            # UPDATE OBSTACLES
            # ==========================================
            state.obstacles = new_obstacles
            state.obstacles_last_seen = now
            state.obstacles_frame_id = state.frame_id

            # ==========================================
            # UPDATE PERSISTENT GOAL MEMORY
            # ==========================================
            for goal_id, coordinates in new_goals.items():
                state.physical_goals[goal_id] = coordinates
                state.physical_goal_last_seen[goal_id] = now

            for goal_id, last_seen in list(
                state.physical_goal_last_seen.items()
            ):
                if now - last_seen > GOAL_MEMORY_SECONDS:
                    state.physical_goal_last_seen.pop(
                        goal_id, None
                    )
                    state.physical_goals.pop(
                        goal_id, None
                    )

            if new_goals:
                state.goals_last_seen = now
                state.goals_frame_id = state.frame_id

            # ==========================================
            # UPDATE OBJECTS
            # ==========================================
            state.objects_last_seen = now
            state.objects_frame_id = state.frame_id

            # ==========================================
            # UPDATE ROBOT VISIBILITY
            # ==========================================
            for bot in state.bots.values():
                if now - bot.last_seen > 0.4:
                    bot.visible = False

            # ==========================================
            # UPDATE OBJECT VISIBILITY
            # ==========================================
            for obj in state.objects.values():
                if now - obj.last_seen > 0.4:
                    obj.visible = False

            state.camera_status = "Tracking"

        return frame

    def start(self, camera=None):
        if self.running:
            return

        self.running = True

        self.thread = threading.Thread(
            target=self._tracking_loop,
            daemon=True
        )

        self.thread.start()

    def _tracking_loop(self):
        while self.running:

            with state.lock:
                frame = (
                    state.latest_frame.copy()
                    if state.latest_frame is not None
                    else None
                )
                current_frame_id = state.frame_id

            if frame is None or current_frame_id == self.last_frame_id:
                time.sleep(0.005)
                continue

            self.last_frame_id = current_frame_id

            processed_frame = self.process_frame(frame)

            success, encoded = cv2.imencode(
                ".jpg",
                processed_frame,
                [cv2.IMWRITE_JPEG_QUALITY, 70]
            )

            if success:
                with state.lock:
                    state.latest_frame_jpg = encoded.tobytes()

    def stop(self):
        self.running = False

        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2)


tracker = VisionTracker()
