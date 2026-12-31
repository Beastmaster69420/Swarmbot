import time

from config import (
    MAX_CAMERA_AGE,
    MAX_CALIBRATION_AGE,
    MAX_BOT_POSE_AGE,
    MAX_SAFETY_TELEMETRY_AGE,
    MIN_SAFE_VOLTAGE,
)


def check_navigation_safety(state, bot_id, goal_id=None):
    """
    Check the robot and system safety conditions during navigation.

    The selected goal's coordinates are locked when the route is prepared.
    Therefore, live goal-marker visibility is deliberately NOT required here.
    """

    now = time.time()

    with state.lock:
        bot = state.bots.get(bot_id)

        if bot is None:
            return False, "Robot does not exist."

        if not bot.visible:
            return False, "Robot is not visible."

        if (
            bot.last_seen <= 0
            or now - bot.last_seen > MAX_BOT_POSE_AGE
        ):
            return False, "Robot position is stale."

        if state.camera_frame_time <= 0:
            return False, "No camera frame timestamp."

        if now - state.camera_frame_time > MAX_CAMERA_AGE:
            return False, "Camera feed is stale."

        if state.homography is None:
            return False, "Arena calibration is unavailable."

        if state.calibration_last_seen <= 0:
            return False, "Calibration timestamp unavailable."

        if now - state.calibration_last_seen > MAX_CALIBRATION_AGE:
            return False, "Arena calibration is stale."

        if bot.last_safety_telem <= 0:
            return False, "No safety telemetry received."

        if (
            now - bot.last_safety_telem
            > MAX_SAFETY_TELEMETRY_AGE
        ):
            return False, "Safety telemetry is stale."

        if bot.armed is not True:
            return False, "Robot is not armed."

        if bot.low_voltage_cutoff is True:
            return False, "Robot voltage cutoff is active."

        if bot.v_batt is None:
            return False, "Battery voltage is unavailable."

        if bot.v_batt < MIN_SAFE_VOLTAGE:
            return False, (
                f"Battery voltage is below the configured minimum "
                f"of {MIN_SAFE_VOLTAGE:.2f} V."
            )

    return True, "OK"