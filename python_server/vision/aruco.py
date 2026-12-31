
import cv2
import numpy as np

from config import ARUCO_DICT

class ArucoDetector:
    def __init__(self):
        dictionary_id = getattr(cv2.aruco, ARUCO_DICT)

        self.dictionary = cv2.aruco.getPredefinedDictionary(
            dictionary_id
        )

        parameters = cv2.aruco.DetectorParameters()

        self.detector = cv2.aruco.ArucoDetector(
            self.dictionary,
            parameters
        )

    def detect(self, frame):
        corners, ids, rejected = self.detector.detectMarkers(frame)

        markers = {}

        if ids is None or len(corners) == 0:
            return markers

        ids = np.asarray(ids).reshape(-1)

        for marker_id, marker_corners in zip(ids, corners):
            markers[int(marker_id)] = np.asarray(
                marker_corners,
                dtype=np.float32
            ).reshape(4, 2)

        return markers

    @staticmethod
    def draw(frame, markers):
        if not markers:
            return frame

        corners = [
            markers[marker_id].reshape(1, 4, 2)
            for marker_id in markers
        ]

        ids = np.array(
            list(markers.keys()),
            dtype=np.int32
        ).reshape(-1, 1)

        cv2.aruco.drawDetectedMarkers(frame, corners, ids)

        for marker_id, points in markers.items():
            for index, point in enumerate(points):
                x, y = np.round(point).astype(int)

                cv2.circle(frame, (x, y), 5, (0, 0, 255), -1)

                cv2.putText(
                    frame,
                    str(index),
                    (x + 7, y - 7),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 0, 255),
                    2
                )

        return frame