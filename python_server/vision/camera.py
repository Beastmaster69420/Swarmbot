
import cv2
import threading
import time

from config import CAMERA_INDEX, CAMERA_WIDTH, CAMERA_HEIGHT
from core.state import state


class Camera:
    def __init__(self):
        self.cap = None
        self.running = False
        self.thread = None
        self.frame_id = 0

    def open(self):
        self.close()

        self.cap = cv2.VideoCapture(CAMERA_INDEX)

        if not self.cap.isOpened():
            self.close()
            return False

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)

        return True

    def start(self):
        if self.running:
            return

        self.running = True

        self.thread = threading.Thread(
            target=self._capture_loop,
            daemon=True
        )
        self.thread.start()

    def _capture_loop(self):
        while self.running:
            if self.cap is None or not self.cap.isOpened():
                with state.lock:
                    state.camera_status = "Connecting..."

                if not self.open():
                    with state.lock:
                        state.camera_running = False
                        state.camera_status = "Camera unavailable"

                    time.sleep(2)
                    continue

            success, frame = self.cap.read()

            if not success:
                with state.lock:
                    state.camera_running = False
                    state.camera_status = "Camera disconnected"

                self.close()
                time.sleep(1)
                continue

            captured_at = time.time()
            self.frame_id += 1

            with state.lock:
                state.latest_frame = frame
                state.frame_id = self.frame_id
                state.camera_frame_time = captured_at
                state.camera_running = True
                state.camera_status = "Connected"

    def close(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def stop(self):
        self.running = False

        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2)

        self.close()

        with state.lock:
            state.camera_running = False
            state.camera_status = "Stopped"


camera = Camera()
