
import time

import cv2
import numpy as np

from config import (
    ARENA_WIDTH_MM,
    ARENA_HEIGHT_MM,
    CORNER_IDS,
)


class ArenaCalibration:
    def __init__(self):
        self.homography = None
        self.last_update = 0.0

        # Physical arena dimensions:
        # Width  = 600 mm
        # Height = 900 mm
        #
        # IMPORTANT:
        # CORNER_IDS must correspond to these positions in order:
        # ID 0 -> Top-left
        # ID 1 -> Top-right
        # ID 2 -> Bottom-right
        # ID 3 -> Bottom-left

        self.destination_points = np.array([
            [0.0, 0.0],
            [ARENA_WIDTH_MM, 0.0],
            [ARENA_WIDTH_MM, ARENA_HEIGHT_MM],
            [0.0, ARENA_HEIGHT_MM]
        ], dtype=np.float32)

    def update(self, markers):
        # Require all four arena corner markers.
        if not all(marker_id in markers for marker_id in CORNER_IDS):
            return False

        # Calculate the center of each corner marker.
        # The order follows CORNER_IDS.
        source_points = np.array([
            markers[marker_id].mean(axis=0)
            for marker_id in CORNER_IDS
        ], dtype=np.float32)

        # Reject invalid coordinates.
        if not np.all(np.isfinite(source_points)):
            return False

        # Reject degenerate or incorrectly arranged corner points.
        if abs(cv2.contourArea(source_points)) < 1000.0:
            return False

        # Calculate pixel-to-world perspective transformation.
        homography, _ = cv2.findHomography(
            source_points,
            self.destination_points,
            method=0
        )

        if homography is None:
            return False

        if not np.all(np.isfinite(homography)):
            return False

        if abs(np.linalg.det(homography)) < 1e-12:
            return False

        # Verify that the transformation maps the four
        # detected corner centers to the expected arena corners.
        projected = cv2.perspectiveTransform(
            source_points.reshape(1, -1, 2),
            homography
        )[0]

        errors = np.linalg.norm(
            projected - self.destination_points,
            axis=1
        )

        if not np.all(np.isfinite(errors)):
            return False

        if np.max(errors) > 2.0:
            return False

        # Accept the new calibration.
        self.homography = homography
        self.last_update = time.time()

        return True

    @property
    def ready(self):
        return (
            self.homography is not None
            and self.last_update > 0.0
        )

    def is_fresh(self, max_age=0.5):
        return (
            self.ready
            and time.time() - self.last_update <= max_age
        )

    def pixel_to_world(self, point):
        if not self.ready:
            return None

        pixel_point = np.array(
            [[point]],
            dtype=np.float32
        )

        if not np.all(np.isfinite(pixel_point)):
            return None

        world_point = cv2.perspectiveTransform(
            pixel_point,
            self.homography
        )[0][0]

        if not np.all(np.isfinite(world_point)):
            return None

        return (
            float(world_point[0]),
            float(world_point[1])
        )

    def marker_pose(self, corners):
        if not self.ready:
            return None

        # Marker center in camera coordinates.
        center_px = corners.mean(axis=0)

        # Marker front edge in camera coordinates.
        front_px = (corners[0] + corners[1]) / 2.0

        # Convert both points into arena coordinates.
        center = self.pixel_to_world(center_px)
        front = self.pixel_to_world(front_px)

        if center is None or front is None:
            return None

        # Calculate heading in arena coordinates.
        theta = np.arctan2(
            front[1] - center[1],
            front[0] - center[0]
        )

        return (
            center[0],
            center[1],
            float(theta)
        )
