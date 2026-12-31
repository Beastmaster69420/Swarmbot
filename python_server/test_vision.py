
import cv2
import time

from vision.camera import camera
from vision.tracking import tracker
from core.state import state


def main():
    print("Starting camera...")
    camera.start()

    print("Starting vision tracker...")
    tracker.start(camera)

    print("Vision test running. Press ESC to exit.")

    last_print = 0

    try:
        while True:
            with state.lock:
                frame_jpg = state.latest_frame_jpg
                status = state.camera_status

                bots = {
                    bot_id: (
                        bot.x,
                        bot.y,
                        bot.theta,
                        bot.visible
                    )
                    for bot_id, bot in state.bots.items()
                }

            if frame_jpg is not None:
                frame = cv2.imdecode(
                    __import__("numpy").frombuffer(
                        frame_jpg,
                        dtype="uint8"
                    ),
                    cv2.IMREAD_COLOR
                )

                if frame is not None:
                    cv2.imshow("SwarmBot Vision Test", frame)

            now = time.time()

            if now - last_print >= 1:
                print("\nCamera:", status)

                for bot_id, pose in bots.items():
                    x, y, theta, visible = pose

                    if visible:
                        print(
                            f"Bot {bot_id}: "
                            f"x={x:.1f} mm, "
                            f"y={y:.1f} mm, "
                            f"theta={theta:.2f} rad"
                        )
                    else:
                        print(f"Bot {bot_id}: Not visible")

                last_print = now

            if cv2.waitKey(1) & 0xFF == 27:
                break

    finally:
        tracker.stop()
        camera.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
