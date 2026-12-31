import math
import threading
import time

from config import (
    GOAL_TOLERANCE_MM,
    LOOKAHEAD_MM,
    MAX_OBSTACLE_AGE,
    MAX_PATH_LENGTH_MM,
    CONTROL_HZ,
    MIN_SAFE_VOLTAGE,
    MAX_BOT_POSE_AGE,
)

from core.state import GOAL_MEMORY_SECONDS
from movement.algorithms import astar_path
from movement.recovery import check_navigation_safety


MAX_NAV_PWM = 65
MIN_NAV_PWM = 25
TURN_GAIN = 38.0


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class NavigationController:
    def __init__(self, state, command_sender):
        self.state = state
        self.command_sender = command_sender

        self._lock = threading.RLock()
        self._thread = None
        self._stop_event = threading.Event()

        self._status = {
            "active": False,
            "bot_id": None,
            "goal_id": None,
            "status": "idle",
            "message": "Navigation has not started.",
            "path": [],
            "distance_to_goal": None,
        }

    def get_status(self):
        with self._lock:
            return dict(self._status)

    def _set_status(self, **values):
        with self._lock:
            self._status.update(values)

    def _safe_stop(self, reason, final_status="stopped"):
        self._stop_event.set()

        with self._lock:
            bot_id = self._status["bot_id"]

        if bot_id is not None:
            try:
                sent = self.command_sender.send_stop(bot_id)
                if not sent:
                    print("[NAVIGATION] STOP command transmission failed.")
            except Exception as error:
                print(f"[NAVIGATION] STOP transmission failed: {error}")

        self._set_status(
            active=False,
            status=final_status,
            message=reason,
        )

        print(f"[NAVIGATION] {final_status}: {reason}")

    def prepare(self, bot_id, goal_id):
        """
        Calculate and validate the A* route while the robot is disarmed.

        The selected goal coordinate is copied into the prepared route.
        This coordinate becomes the mission's fixed target.
        """

        if bot_id != 10:
            raise ValueError(
                "First autonomous navigation test is restricted to Bot 10."
            )

        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("A navigation session is already running.")

        now = time.time()

        with self.state.lock:
            bot = self.state.bots.get(bot_id)

            if bot is None:
                raise RuntimeError("Robot does not exist.")

            if not bot.visible:
                raise RuntimeError("Robot is not visible.")

            if (
                bot.last_seen <= 0
                or now - bot.last_seen > MAX_BOT_POSE_AGE
            ):
                raise RuntimeError("Robot position is stale.")

            goal_position = self.state.physical_goals.get(goal_id)
            goal_last_seen = (
                self.state.physical_goal_last_seen.get(goal_id, 0.0)
            )

            if goal_position is None or goal_last_seen <= 0:
                raise RuntimeError(
                    f"Physical goal {goal_id} has not been detected."
                )

            goal_age = now - goal_last_seen

            if goal_age > GOAL_MEMORY_SECONDS:
                raise RuntimeError(
                    f"Physical goal {goal_id} has been missing for more "
                    f"than {GOAL_MEMORY_SECONDS:.1f} seconds. "
                    "Wait for the marker to be detected again."
                )

            start = (float(bot.x), float(bot.y))
            goal = (
                float(goal_position[0]),
                float(goal_position[1]),
            )
            heading = float(bot.theta)

            voltage = bot.v_batt

            obstacles = [
                (float(position[0]), float(position[1]))
                for position in self.state.obstacles.values()
            ]

            obstacle_timestamp = getattr(
                self.state,
                "obstacles_last_seen",
                0.0,
            )

        if not all(
            math.isfinite(value)
            for value in (
                start[0],
                start[1],
                goal[0],
                goal[1],
                heading,
            )
        ):
            raise RuntimeError("Robot or goal coordinates are invalid.")

        if voltage is None or voltage < MIN_SAFE_VOLTAGE:
            raise RuntimeError(
                "Battery voltage is below the configured minimum."
            )

        if obstacles and (
            obstacle_timestamp <= 0
            or now - obstacle_timestamp > MAX_OBSTACLE_AGE
        ):
            raise RuntimeError("Obstacle detection is stale.")

        path = astar_path(start, goal, obstacles)

        if not path:
            raise RuntimeError("A* could not find a safe path.")

        path_length = sum(
            distance(path[index - 1], path[index])
            for index in range(1, len(path))
        )

        if path_length > MAX_PATH_LENGTH_MM:
            raise RuntimeError(
                "Planned path exceeds the configured length limit."
            )

        print(
            f"[NAVIGATION] Route prepared while disarmed. "
            f"Bot={bot_id}, Goal={goal_id}, "
            f"GoalAge={goal_age:.2f}s, "
            f"Waypoints={len(path)}, Length={path_length:.1f} mm"
        )

        return {
            "bot_id": bot_id,
            "goal_id": goal_id,
            "path": path,
            "goal": goal,
            "path_length": path_length,
            "goal_locked_at": now,
        }

    def _calculate_pwm(self, position, theta, path):
        target = path[-1]

        for waypoint in path[1:]:
            if distance(position, waypoint) >= LOOKAHEAD_MM:
                target = waypoint
                break

        desired_heading = math.atan2(
            target[1] - position[1],
            target[0] - position[0],
        )

        heading_error = wrap_angle(desired_heading - theta)

        base_pwm = MIN_NAV_PWM + (
            MAX_NAV_PWM - MIN_NAV_PWM
        ) * max(
            0.0,
            1.0 - abs(heading_error) / math.pi,
        )

        turn = TURN_GAIN * heading_error

        left_pwm = max(
            0,
            min(
                MAX_NAV_PWM,
                int(round(base_pwm - turn)),
            ),
        )

        right_pwm = max(
            0,
            min(
                MAX_NAV_PWM,
                int(round(base_pwm + turn)),
            ),
        )

        return left_pwm, right_pwm

    def start_prepared(self, prepared):
        """
        Start a previously prepared route after ARM is confirmed.

        The locked goal coordinate is used throughout the mission.
        Live visibility of the physical goal marker is not required.
        """

        bot_id = prepared["bot_id"]
        goal_id = prepared["goal_id"]
        path = prepared["path"]
        goal = (
            float(prepared["goal"][0]),
            float(prepared["goal"][1]),
        )

        if not all(math.isfinite(value) for value in goal):
            raise RuntimeError("Prepared goal coordinates are invalid.")

        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                raise RuntimeError("A navigation session is already running.")

        safe, reason = check_navigation_safety(
            self.state,
            bot_id,
            goal_id,
        )

        if not safe:
            raise RuntimeError(
                f"Navigation safety check failed: {reason}"
            )

        with self.state.lock:
            bot = self.state.bots.get(bot_id)

            if bot is None:
                raise RuntimeError("Robot does not exist.")

            position = (float(bot.x), float(bot.y))
            theta = float(bot.theta)

        if not math.isfinite(theta):
            raise RuntimeError("Robot heading is invalid.")

        remaining = distance(position, goal)

        if remaining <= GOAL_TOLERANCE_MM:
            self._set_status(
                active=False,
                bot_id=bot_id,
                goal_id=goal_id,
                status="reached",
                message="Destination already within goal tolerance.",
                path=path,
                distance_to_goal=remaining,
            )
            return self.get_status()

        left_pwm, right_pwm = self._calculate_pwm(
            position,
            theta,
            path,
        )

        self._stop_event.clear()

        self._set_status(
            active=True,
            bot_id=bot_id,
            goal_id=goal_id,
            status="running",
            message="Following A* route to locked goal coordinates.",
            path=path,
            distance_to_goal=remaining,
        )

        with self.state.lock:
            self.state.bots[bot_id].path = path
            self.state.bots[bot_id].goal = goal

        # Send the first motor command before starting the worker thread.
        try:
            sent = self.command_sender.send_pwm(
                bot_id,
                left_pwm,
                right_pwm,
            )
        except Exception as error:
            self._safe_stop(
                f"Initial PWM transmission failed: {error}",
                "error",
            )
            raise RuntimeError(
                f"Initial PWM transmission failed: {error}"
            )

        if not sent:
            self._safe_stop(
                "Initial PWM command could not be transmitted.",
                "error",
            )
            raise RuntimeError(
                "Initial PWM command could not be transmitted."
            )

        print(
            f"[NAVIGATION] Initial PWM sent: "
            f"Bot={bot_id}, Left={left_pwm}, Right={right_pwm}. "
            f"Locked goal={goal}"
        )

        self._thread = threading.Thread(
            target=self._run,
            args=(bot_id, goal_id, path, goal),
            daemon=True,
            name="SwarmBot-AStar-Navigation",
        )

        try:
            self._thread.start()
        except Exception as error:
            self._safe_stop(
                f"Navigation thread failed to start: {error}",
                "error",
            )
            raise RuntimeError(
                f"Navigation thread failed to start: {error}"
            )

        return self.get_status()

    def start(self, bot_id, goal_id):
        """
        Compatibility method for an already-armed robot.
        The API should use the combined ARM-and-START sequence instead.
        """

        prepared = self.prepare(bot_id, goal_id)
        return self.start_prepared(prepared)

    def _run(self, bot_id, goal_id, path, goal):
        interval = 1.0 / max(CONTROL_HZ, 1.0)

        try:
            while not self._stop_event.is_set():
                safe, reason = check_navigation_safety(
                    self.state,
                    bot_id,
                    goal_id,
                )

                if not safe:
                    self._safe_stop(
                        f"Safety stop: {reason}",
                        "safety_stop",
                    )
                    return

                with self.state.lock:
                    bot = self.state.bots[bot_id]
                    position = (float(bot.x), float(bot.y))
                    theta = float(bot.theta)

                remaining = distance(position, goal)

                self._set_status(distance_to_goal=remaining)

                if remaining <= GOAL_TOLERANCE_MM:
                    self._safe_stop(
                        "Destination reached.",
                        "reached",
                    )
                    return

                left_pwm, right_pwm = self._calculate_pwm(
                    position,
                    theta,
                    path,
                )

                try:
                    sent = self.command_sender.send_pwm(
                        bot_id,
                        left_pwm,
                        right_pwm,
                    )
                except Exception as error:
                    self._safe_stop(
                        f"PWM transmission error: {error}",
                        "error",
                    )
                    return

                if not sent:
                    self._safe_stop(
                        "PWM command transmission failed.",
                        "error",
                    )
                    return

                time.sleep(interval)

        except Exception as error:
            self._safe_stop(
                f"Navigation error: {error}",
                "error",
            )