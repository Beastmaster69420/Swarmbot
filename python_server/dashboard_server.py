
import asyncio
import math
import time
from pathlib import Path

from fastapi import (
    FastAPI,
    WebSocket,
    WebSocketDisconnect,
    HTTPException,
)
from fastapi.responses import HTMLResponse, StreamingResponse
from pydantic import BaseModel, Field

from config import (
    MIN_SAFE_VOLTAGE,
    MAX_CAMERA_AGE,
    MAX_CALIBRATION_AGE,
    MAX_BOT_POSE_AGE,
    MAX_SAFETY_TELEMETRY_AGE,
    MAX_OBSTACLE_AGE,
    MAX_PATH_LENGTH_MM,
)

from core.state import state, GOAL_MEMORY_SECONDS
from vision.camera import camera
from vision.tracking import tracker
from communication.telemetry import TelemetryReceiver
from communication.udp import BotDiscovery, BotCommandSender
from communication.motor_test import MotorTestManager
from movement.controller import NavigationController
from movement.algorithms import astar_path


app = FastAPI(title="SwarmBot Dashboard")

DASHBOARD_FILE = Path(__file__).parent / "dashboard" / "index.html"

telemetry = TelemetryReceiver()
discovery = BotDiscovery(state)
command_sender = BotCommandSender(state)
motor_test = MotorTestManager(state, command_sender)
navigation = NavigationController(state, command_sender)

BOT_CONNECTION_TIMEOUT = 3.0
SAFETY_TELEMETRY_TIMEOUT = 1.0
DISARM_CONFIRMATION_TIMEOUT = 3.0
DISARM_POLL_INTERVAL = 0.1


# =========================================================
# REQUEST MODELS
# =========================================================

class MotorTestRequest(BaseModel):
    bot_id: int
    pwm_left: int = Field(ge=-80, le=80)
    pwm_right: int = Field(ge=-80, le=80)
    duration_ms: int = Field(ge=100, le=2000)
    constant_speed_mode: bool = False


class NavigationStartRequest(BaseModel):
    bot_id: int = 10
    goal_id: int = Field(ge=30, le=39)


class NavigationArmRequest(BaseModel):
    bot_id: int = 10


# =========================================================
# DASHBOARD
# =========================================================

@app.get("/")
async def dashboard():
    with open(DASHBOARD_FILE, "r", encoding="utf-8") as file:
        return HTMLResponse(file.read())


# =========================================================
# ROBOT STATE SNAPSHOT
# =========================================================

def get_bot_snapshot():
    with state.lock:
        now = time.time()

        return {
            int(bot_id): {
                "bot_id": bot.bot_id,
                "ip": bot.ip,
                "armed": bot.armed,
                "last_telem": bot.last_telem,
                "last_safety_telem": bot.last_safety_telem,
                "voltage": bot.v_batt,
                "low_voltage_cutoff": bot.low_voltage_cutoff,
                "connected": (
                    bot.last_telem > 0
                    and now - bot.last_telem <= BOT_CONNECTION_TIMEOUT
                ),
            }
            for bot_id, bot in state.bots.items()
        }


# =========================================================
# PRE-ARM SAFETY CHECK
# =========================================================

def check_pre_arm_safety(bot_id):
    """
    Check robot, camera, calibration, telemetry and battery safety
    before ARM.

    Goal-marker freshness is checked separately by navigation.prepare().
    The selected goal coordinate is locked before ARM, so this function
    must not reject a mission because the marker becomes occluded later.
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
            return False, "Camera has no valid frame timestamp."

        if now - state.camera_frame_time > MAX_CAMERA_AGE:
            return False, "Camera feed is stale."

        if state.homography is None:
            return False, "Arena calibration is unavailable."

        if state.calibration_last_seen <= 0:
            return False, "Calibration timestamp unavailable."

        if now - state.calibration_last_seen > MAX_CALIBRATION_AGE:
            return False, "Arena calibration is stale."

        if (
            bot.last_telem <= 0
            or now - bot.last_telem > BOT_CONNECTION_TIMEOUT
        ):
            return False, "Robot telemetry is disconnected or stale."

        if (
            bot.last_safety_telem <= 0
            or now - bot.last_safety_telem > MAX_SAFETY_TELEMETRY_AGE
        ):
            return False, "Safety telemetry is stale."

        if bot.low_voltage_cutoff is True:
            return False, "Low-voltage cutoff is active."

        if bot.v_batt is None or bot.v_batt < MIN_SAFE_VOLTAGE:
            return False, (
                f"Battery voltage is below the configured minimum "
                f"of {MIN_SAFE_VOLTAGE:.2f} V."
            )

        if bot.armed is True:
            return False, "Robot is already armed."

    return True, "OK"


# =========================================================
# READ-ONLY A* NAVIGATION PREVIEW
# =========================================================

@app.get("/api/navigation/preview")
async def preview_navigation(
    bot_id: int = 10,
    goal_id: int = 32,
):
    if bot_id != 10:
        raise HTTPException(
            status_code=400,
            detail="Preview is currently restricted to Bot 10.",
        )

    if not 30 <= goal_id <= 39:
        raise HTTPException(
            status_code=400,
            detail="Goal ID must be between 30 and 39.",
        )

    now = time.time()

    # Read a consistent snapshot of live vision and robot state.
    with state.lock:
        bot = state.bots.get(bot_id)

        if bot is None:
            raise HTTPException(
                status_code=404,
                detail="Bot 10 does not exist.",
            )

        # Retrieve the selected goal and its individual timestamp.
        goal = state.physical_goals.get(goal_id)

        goal_last_seen = state.physical_goal_last_seen.get(
            goal_id,
            0.0,
        )

        if goal is None or goal_last_seen <= 0:
            raise HTTPException(
                status_code=404,
                detail=f"Physical goal {goal_id} has not been detected.",
            )

        goal_age = now - goal_last_seen

        if goal_age > GOAL_MEMORY_SECONDS:
            raise HTTPException(
                status_code=404,
                detail=(
                    f"Physical goal {goal_id} has been missing for more "
                    f"than {GOAL_MEMORY_SECONDS:.1f} seconds. "
                    "Wait for the marker to be detected again."
                ),
            )

        if not bot.visible:
            raise HTTPException(
                status_code=400,
                detail="Bot 10 is not visible to the camera.",
            )

        if (
            bot.last_seen <= 0
            or now - bot.last_seen > MAX_BOT_POSE_AGE
        ):
            raise HTTPException(
                status_code=400,
                detail="Bot 10 position is stale.",
            )

        if (
            state.camera_frame_time <= 0
            or now - state.camera_frame_time > MAX_CAMERA_AGE
        ):
            raise HTTPException(
                status_code=400,
                detail="Camera feed is stale.",
            )

        if state.homography is None:
            raise HTTPException(
                status_code=400,
                detail="Arena calibration is unavailable.",
            )

        if (
            state.calibration_last_seen <= 0
            or now - state.calibration_last_seen > MAX_CALIBRATION_AGE
        ):
            raise HTTPException(
                status_code=400,
                detail="Arena calibration is stale.",
            )

        start = (
            float(bot.x),
            float(bot.y),
        )

        target = (
            float(goal[0]),
            float(goal[1]),
        )

        heading = float(bot.theta)

        voltage = bot.v_batt
        armed = bot.armed
        cutoff = bot.low_voltage_cutoff

        safety_timestamp = bot.last_safety_telem
        telemetry_timestamp = bot.last_telem

        obstacles = [
            (
                int(marker_id),
                float(position[0]),
                float(position[1]),
            )
            for marker_id, position in state.obstacles.items()
        ]

        obstacle_timestamp = getattr(
            state,
            "obstacles_last_seen",
            0.0,
        )

    # Validate numerical inputs.
    numeric_values = (
        start[0],
        start[1],
        target[0],
        target[1],
        heading,
    )

    if not all(math.isfinite(value) for value in numeric_values):
        raise HTTPException(
            status_code=400,
            detail="Invalid robot or goal coordinates.",
        )

    # Do not plan around obstacle positions that are no longer fresh.
    if obstacles and (
        obstacle_timestamp <= 0
        or now - obstacle_timestamp > MAX_OBSTACLE_AGE
    ):
        raise HTTPException(
            status_code=400,
            detail="Obstacle data is stale. Cannot safely preview route.",
        )

    obstacle_positions = [
        (x, y)
        for _, x, y in obstacles
    ]

    # Run A* without sending any motor commands.
    try:
        path = astar_path(
            start,
            target,
            obstacle_positions,
        )
    except Exception as error:
        raise HTTPException(
            status_code=500,
            detail=f"A* planning error: {error}",
        )

    if not path:
        return {
            "status": "no_path",
            "bot_id": bot_id,
            "goal_id": goal_id,
            "start": {
                "x": start[0],
                "y": start[1],
            },
            "target": {
                "x": target[0],
                "y": target[1],
            },
            "waypoints": [],
            "waypoint_count": 0,
            "obstacle_count": len(obstacles),
            "motor_commands_sent": False,
            "message": "A* could not find a valid route.",
        }

    path_length = sum(
        math.dist(path[index], path[index + 1])
        for index in range(len(path) - 1)
    )

    safety_fresh = (
        safety_timestamp > 0
        and now - safety_timestamp <= MAX_SAFETY_TELEMETRY_AGE
    )

    telemetry_fresh = (
        telemetry_timestamp > 0
        and now - telemetry_timestamp <= BOT_CONNECTION_TIMEOUT
    )

    battery_safe = (
        voltage is not None
        and voltage >= MIN_SAFE_VOLTAGE
    )

    return {
        "status": "preview_ready",

        "bot_id": bot_id,
        "goal_id": goal_id,

        "start": {
            "x": round(start[0], 2),
            "y": round(start[1], 2),
        },

        "target": {
            "x": round(target[0], 2),
            "y": round(target[1], 2),
        },

        "goal_age_seconds": round(goal_age, 3),

        "heading_rad": round(heading, 5),
        "heading_deg": round(math.degrees(heading), 2),

        "waypoints": [
            {
                "x": round(float(x), 2),
                "y": round(float(y), 2),
            }
            for x, y in path
        ],

        "waypoint_count": len(path),
        "path_length_mm": round(path_length, 2),
        "within_max_path_length": (
            path_length <= MAX_PATH_LENGTH_MM
        ),

        "obstacle_count": len(obstacles),
        "obstacle_ids": [
            marker_id
            for marker_id, _, _ in obstacles
        ],

        "safety": {
            "armed": armed,
            "cutoff": cutoff,
            "battery_voltage": voltage,
            "battery_above_minimum": battery_safe,
            "telemetry_fresh": telemetry_fresh,
            "safety_telemetry_fresh": safety_fresh,
        },

        "motor_commands_sent": False,
        "message": (
            "A* route calculated. "
            "Robot was not armed or moved."
        ),
    }


# =========================================================
# MANUAL NAVIGATION ARM
# =========================================================

@app.post("/api/navigation/arm")
async def arm_navigation_robot(request: NavigationArmRequest):
    if request.bot_id != 10:
        raise HTTPException(
            status_code=400,
            detail="The first navigation test is restricted to Bot 10.",
        )

    safe, reason = check_pre_arm_safety(request.bot_id)

    if not safe:
        raise HTTPException(
            status_code=400,
            detail=reason,
        )

    before = get_bot_snapshot()
    baseline = before[request.bot_id]["last_safety_telem"]

    try:
        sent = command_sender.send_arm(request.bot_id)
    except Exception as error:
        raise HTTPException(
            status_code=503,
            detail=f"ARM transmission failed: {error}",
        )

    if not sent:
        raise HTTPException(
            status_code=503,
            detail="ARM command could not be transmitted.",
        )

    deadline = time.monotonic() + DISARM_CONFIRMATION_TIMEOUT

    while time.monotonic() < deadline:
        current = get_bot_snapshot().get(request.bot_id)

        if current is not None:
            fresh = (
                current["last_safety_telem"] > baseline
                and time.time() - current["last_safety_telem"]
                    <= MAX_SAFETY_TELEMETRY_AGE
            )

            if fresh and current["armed"] is True:
                return {
                    "status": "armed_confirmed",
                    "bot_id": request.bot_id,
                    "voltage": current["voltage"],
                }

            if fresh and current["low_voltage_cutoff"] is True:
                break

        await asyncio.sleep(DISARM_POLL_INTERVAL)

    try:
        command_sender.send_stop(request.bot_id)
    except Exception as error:
        print(
            f"[NAVIGATION ARM] STOP after failed ARM: {error}"
        )

    raise HTTPException(
        status_code=503,
        detail=(
            "ARM was not confirmed by fresh safety telemetry. "
            "STOP sent."
        ),
    )


# =========================================================
# COMBINED NAVIGATION ARM AND START
# =========================================================

@app.post("/api/navigation/start")
async def start_navigation(request: NavigationStartRequest):
    if request.bot_id != 10:
        raise HTTPException(
            status_code=400,
            detail="The first navigation test is restricted to Bot 10.",
        )

    # 1. Validate all pre-arm safety conditions.
    safe, reason = check_pre_arm_safety(request.bot_id)

    if not safe:
        raise HTTPException(
            status_code=400,
            detail=reason,
        )

    # 2. Calculate and validate the A* route while disarmed.
    #    This also locks the selected goal coordinates.
    try:
        prepared = navigation.prepare(
            bot_id=request.bot_id,
            goal_id=request.goal_id,
        )
    except (ValueError, RuntimeError) as error:
        raise HTTPException(
            status_code=400,
            detail=str(error),
        )

    # 3. Recheck robot safety immediately before ARM.
    #    Goal visibility is intentionally not checked here because
    #    its coordinates have already been locked by prepare().
    safe, reason = check_pre_arm_safety(request.bot_id)

    if not safe:
        raise HTTPException(
            status_code=400,
            detail=f"Pre-arm safety check failed: {reason}",
        )

    before = get_bot_snapshot()
    baseline = before[request.bot_id]["last_safety_telem"]

    # 4. Send ARM.
    try:
        sent = command_sender.send_arm(request.bot_id)
    except Exception as error:
        raise HTTPException(
            status_code=503,
            detail=f"ARM transmission failed: {error}",
        )

    if not sent:
        raise HTTPException(
            status_code=503,
            detail="ARM command could not be transmitted.",
        )

    print(
        f"[NAVIGATION] ARM sent for Bot {request.bot_id}. "
        "Waiting for fresh armed telemetry."
    )

    # 5. Wait for fresh confirmation from the ESP32.
    deadline = time.monotonic() + DISARM_CONFIRMATION_TIMEOUT
    armed_confirmed = False

    while time.monotonic() < deadline:
        current = get_bot_snapshot().get(request.bot_id)

        if current is not None:
            safety_timestamp = current["last_safety_telem"]

            fresh = (
                safety_timestamp > baseline
                and safety_timestamp > 0
                and time.time() - safety_timestamp
                    <= MAX_SAFETY_TELEMETRY_AGE
            )

            if fresh and current["low_voltage_cutoff"] is True:
                break

            if fresh and current["armed"] is True:
                armed_confirmed = True
                break

        await asyncio.sleep(DISARM_POLL_INTERVAL)

    if not armed_confirmed:
        try:
            command_sender.send_stop(request.bot_id)
        except Exception as error:
            print(
                f"[NAVIGATION] STOP after failed ARM: {error}"
            )

        raise HTTPException(
            status_code=503,
            detail=(
                "ARM was not confirmed by fresh safety telemetry. "
                "STOP sent; navigation was not started."
            ),
        )

    print(
        f"[NAVIGATION] Fresh ARM confirmation received for "
        f"Bot {request.bot_id}. Starting prepared route."
    )

    # 6. Immediately send the first PWM command and start navigation.
    #    The controller uses the stored goal coordinate, not live
    #    goal-marker visibility.
    try:
        return navigation.start_prepared(prepared)

    except (ValueError, RuntimeError) as error:
        try:
            command_sender.send_stop(request.bot_id)
        except Exception as stop_error:
            print(
                f"[NAVIGATION] STOP after start failure: {stop_error}"
            )

        raise HTTPException(
            status_code=503,
            detail=f"Navigation could not start safely: {error}",
        )


# =========================================================
# NAVIGATION STOP / STATUS
# =========================================================

@app.post("/api/navigation/stop")
async def stop_navigation():
    return navigation.stop()


@app.get("/api/navigation/status")
async def navigation_status():
    return navigation.get_status()


# =========================================================
# EMERGENCY DISARM ALL
# =========================================================

@app.post("/api/disarm-all")
async def disarm_all():
    navigation.stop()

    motor_test_result = motor_test.stop_test()

    before = get_bot_snapshot()

    connected_ids = {
        bot_id
        for bot_id, bot in before.items()
        if bot["connected"]
    }

    safety_baseline = {
        bot_id: bot["last_safety_telem"]
        for bot_id, bot in before.items()
    }

    try:
        send_results = command_sender.disarm_all()
    except Exception as error:
        print(
            f"[DISARM] Command transmission error: {error}"
        )
        send_results = {
            bot_id: False
            for bot_id in before
        }

    sent = {
        str(bot_id): bool(success)
        for bot_id, success in send_results.items()
    }

    confirmation = {}

    for bot_id in before:
        key = str(bot_id)

        if bot_id not in connected_ids:
            confirmation[key] = "not_connected"
        elif not sent.get(key, False):
            confirmation[key] = "send_failed"
        else:
            confirmation[key] = "waiting"

    deadline = time.monotonic() + DISARM_CONFIRMATION_TIMEOUT

    while time.monotonic() < deadline:
        current = get_bot_snapshot()

        for bot_id in connected_ids:
            key = str(bot_id)

            if not sent.get(key, False):
                confirmation[key] = "send_failed"
                continue

            if confirmation[key] == "disarmed":
                continue

            bot = current.get(bot_id)

            if bot is None:
                confirmation[key] = "unconfirmed"
                continue

            safety_timestamp = bot["last_safety_telem"]

            fresh_new_telemetry = (
                safety_timestamp > safety_baseline.get(bot_id, 0)
                and safety_timestamp > 0
                and time.time() - safety_timestamp
                    <= SAFETY_TELEMETRY_TIMEOUT
            )

            if not fresh_new_telemetry:
                confirmation[key] = "waiting"
                continue

            if bot["armed"] is False:
                confirmation[key] = "disarmed"
            elif bot["armed"] is True:
                confirmation[key] = "still_armed"
            else:
                confirmation[key] = "waiting"

        final_states = {
            "disarmed",
            "still_armed",
            "send_failed",
        }

        if all(
            confirmation[str(bot_id)] in final_states
            for bot_id in connected_ids
        ):
            break

        await asyncio.sleep(DISARM_POLL_INTERVAL)

    for bot_id in connected_ids:
        key = str(bot_id)

        if confirmation[key] == "waiting":
            confirmation[key] = "unconfirmed"

    confirmed_ids = [
        int(bot_id)
        for bot_id, result in confirmation.items()
        if result == "disarmed"
    ]

    still_armed_ids = [
        int(bot_id)
        for bot_id, result in confirmation.items()
        if result == "still_armed"
    ]

    failed_ids = [
        int(bot_id)
        for bot_id, result in confirmation.items()
        if result == "send_failed"
    ]

    unconfirmed_ids = [
        int(bot_id)
        for bot_id, result in confirmation.items()
        if result == "unconfirmed"
    ]

    disconnected_ids = [
        int(bot_id)
        for bot_id, result in confirmation.items()
        if result == "not_connected"
    ]

    if not connected_ids:
        overall_status = "no_connected_robots"
    elif len(confirmed_ids) == len(connected_ids):
        overall_status = "all_confirmed_disarmed"
    else:
        overall_status = "partial_confirmation"

    return {
        "status": overall_status,
        "results": {
            int(bot_id): success
            for bot_id, success in send_results.items()
        },
        "sent": sent,
        "confirmation": confirmation,
        "connected": sorted(connected_ids),
        "confirmed_disarmed": sorted(confirmed_ids),
        "still_armed": sorted(still_armed_ids),
        "send_failed": sorted(failed_ids),
        "unconfirmed": sorted(unconfirmed_ids),
        "not_connected": sorted(disconnected_ids),
        "motor_test": motor_test_result,
    }


# =========================================================
# MOTOR TEST
# =========================================================

@app.post("/api/motor-test/start")
async def start_motor_test(request: MotorTestRequest):
    try:
        result = motor_test.start_test(
            bot_id=request.bot_id,
            pwm_left=request.pwm_left,
            pwm_right=request.pwm_right,
            duration_ms=request.duration_ms,
            constant_speed_mode=request.constant_speed_mode,
        )

        return result

    except (ValueError, RuntimeError) as error:
        raise HTTPException(
            status_code=400,
            detail=str(error),
        )


@app.post("/api/motor-test/stop")
async def stop_motor_test():
    result = motor_test.stop_test()

    if result["status"] == "error":
        raise HTTPException(
            status_code=503,
            detail=result["message"],
        )

    return result


@app.get("/api/motor-test/status")
async def motor_test_status():
    return motor_test.get_status()


# =========================================================
# CAMERA VIDEO FEED
# =========================================================

def video_generator():
    while True:
        with state.lock:
            frame = state.latest_frame_jpg

        if frame is not None:
            yield (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n\r\n"
                + frame
                + b"\r\n"
            )

        time.sleep(0.03)


@app.get("/video_feed")
async def video_feed():
    return StreamingResponse(
        video_generator(),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


# =========================================================
# WEBSOCKET DASHBOARD DATA
# =========================================================

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()

    try:
        while True:
            with state.lock:
                bots = [
                    {
                        "bot_id": bot.bot_id,
                        "x": bot.x,
                        "y": bot.y,
                        "theta": bot.theta,
                        "visible": bot.visible,
                        "voltage": bot.v_batt,
                        "ip": bot.ip,
                        "last_telem": bot.last_telem,
                        "armed": bot.armed,
                        "low_voltage_cutoff": bot.low_voltage_cutoff,
                        "last_command": bot.last_command,
                        "last_safety_telem": bot.last_safety_telem,
                    }
                    for bot in state.bots.values()
                ]

                obstacles = [
                    {
                        "id": marker_id,
                        "x": position[0],
                        "y": position[1],
                    }
                    for marker_id, position in state.obstacles.items()
                ]

                goals = [
                    {
                        "id": marker_id,
                        "x": position[0],
                        "y": position[1],
                        "last_seen": state.physical_goal_last_seen.get(
                            marker_id,
                            0.0,
                        ),
                    }
                    for marker_id, position in state.physical_goals.items()
                ]

                objects = [
                    {
                        "id": obj.object_id,
                        "x": obj.x,
                        "y": obj.y,
                        "theta": obj.theta,
                        "visible": obj.visible,
                        "last_seen": obj.last_seen,
                        "assigned_bot_id": obj.assigned_bot_id,
                        "assigned_goal_id": obj.assigned_goal_id,
                    }
                    for obj in state.objects.values()
                ]

                camera_status = state.camera_status
                objects_last_seen = state.objects_last_seen

            await websocket.send_json({
                "type": "state",
                "bots": bots,
                "obstacles": obstacles,
                "goals": goals,
                "objects": objects,
                "objects_last_seen": objects_last_seen,
                "status": camera_status,
                "motor_test": motor_test.get_status(),
                "navigation": navigation.get_status(),
            })

            await asyncio.sleep(0.1)

    except WebSocketDisconnect:
        pass


# =========================================================
# STARTUP
# =========================================================

@app.on_event("startup")
async def startup_event():
    print("Starting SwarmBot camera...")
    camera.start()

    print("Starting SwarmBot vision tracker...")
    tracker.start(camera)

    print("Starting ESP32 discovery...")
    discovery.start()

    print("Starting ESP32 telemetry receiver...")
    telemetry.start()

    print("Dashboard server started.")


# =========================================================
# SHUTDOWN
# =========================================================

@app.on_event("shutdown")
async def shutdown_event():
    print("Stopping SwarmBot...")

    navigation.stop()

    motor_test_stopped = motor_test.shutdown()

    if not motor_test_stopped:
        print(
            "[SHUTDOWN] CRITICAL: Motor-test worker did not stop. "
            "Keeping command socket open."
        )
        return

    discovery.stop()
    telemetry.stop()
    tracker.stop()
    camera.stop()
    command_sender.close()

    print("SwarmBot stopped.")
