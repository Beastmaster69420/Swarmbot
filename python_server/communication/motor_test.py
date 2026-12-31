
import threading
import time

from config import BOT_IDS, MIN_SAFE_VOLTAGE


class MotorTestManager:
    MAX_PWM = 80
    MAX_DURATION_MS = 2000
    COMMAND_HZ = 20
    TELEMETRY_TIMEOUT = 1.0
    ARM_TIMEOUT = 2.5
    STOP_TIMEOUT = 3.0

    ARM_KEEPALIVE_INTERVAL = 0.10

    def __init__(self, system_state, command_sender):
        self.state = system_state
        self.command_sender = command_sender

        self.lock = threading.RLock()
        self.session = None

    def _safety_snapshot(self, bot_id):
        with self.state.lock:
            bot = self.state.bots.get(bot_id)

            if bot is None:
                raise RuntimeError("Robot state unavailable")

            now = time.time()

            if bot.last_safety_telem <= 0:
                raise RuntimeError(
                    "No extended safety telemetry received"
                )

            age = now - bot.last_safety_telem

            if age < 0 or age > self.TELEMETRY_TIMEOUT:
                raise RuntimeError(
                    f"Safety telemetry stale: {age:.3f}s"
                )

            if bot.low_voltage_cutoff is not False:
                raise RuntimeError(
                    f"Battery cutoff active or unknown: "
                    f"{bot.low_voltage_cutoff}"
                )

            if bot.v_batt <= MIN_SAFE_VOLTAGE:
                raise RuntimeError(
                    f"Battery voltage too low: {bot.v_batt:.2f} V"
                )

            return {
                "armed": bot.armed,
                "cutoff": bot.low_voltage_cutoff,
                "voltage": bot.v_batt,
                "ip": bot.ip,
                "last_command": bot.last_command,
                "telemetry_age": age,
                "last_safety_telem": bot.last_safety_telem,
            }

    def _send_safe_stop(self, bot_id):
        try:
            if self.command_sender.send_stop(bot_id):
                print(f"[MOTOR TEST] Bot {bot_id}: STOP transmitted")
                return True

            print(
                f"[MOTOR TEST] STOP failed for Bot {bot_id}; "
                "attempting DISARM"
            )

        except Exception as error:
            print(f"[MOTOR TEST] STOP exception: {error}")

        try:
            if self.command_sender.send_disarm(bot_id):
                print(
                    f"[MOTOR TEST] DISARM fallback sent "
                    f"to Bot {bot_id}"
                )
                return True

        except Exception as error:
            print(f"[MOTOR TEST] DISARM exception: {error}")

        print(
            f"[MOTOR TEST] CRITICAL: STOP and DISARM "
            f"transmission failed for Bot {bot_id}"
        )
        return False

    def start_test(
        self,
        bot_id,
        pwm_left,
        pwm_right,
        duration_ms,
        constant_speed_mode=False
    ):
        try:
            bot_id = int(bot_id)
            pwm_left = int(pwm_left)
            pwm_right = int(pwm_right)
            duration_ms = int(duration_ms)
        except (TypeError, ValueError):
            raise ValueError("Invalid motor-test parameters")

        if bot_id not in BOT_IDS:
            raise ValueError("Unknown bot ID")

        if (
            abs(pwm_left) > self.MAX_PWM
            or abs(pwm_right) > self.MAX_PWM
        ):
            raise ValueError(
                f"Initial test PWM is limited to +/-{self.MAX_PWM}"
            )

        if duration_ms < 100 or duration_ms > self.MAX_DURATION_MS:
            raise ValueError(
                f"Test duration must be 100-{self.MAX_DURATION_MS} ms"
            )

        if not isinstance(constant_speed_mode, bool):
            raise ValueError("Invalid constant-speed mode")

        with self.lock:
            if self.session and self.session["thread"].is_alive():
                raise RuntimeError(
                    "Previous motor-test worker is still running"
                )

            safety = self._safety_snapshot(bot_id)

            print(
                f"[MOTOR TEST] Bot {bot_id}: "
                f"Preflight armed={safety['armed']} "
                f"cutoff={safety['cutoff']} "
                f"voltage={safety['voltage']:.2f}V "
                f"telemetry_age={safety['telemetry_age']:.3f}s "
                f"IP={safety['ip']}"
            )

            if safety["armed"] is not False:
                raise RuntimeError(
                    "Robot must be confirmed disarmed before starting"
                )

            session = {
                "bot_id": bot_id,
                "pwm_left": pwm_left,
                "pwm_right": pwm_right,
                "duration_ms": duration_ms,
                "constant_speed_mode": constant_speed_mode,
                "active": True,
                "status": "Starting",
                "error": None,
                "started_at": time.time(),
                "event": threading.Event(),
                "send_lock": threading.Lock(),
                "thread": None,
            }

            thread = threading.Thread(
                target=self._run_test,
                args=(session,),
                daemon=True,
                name=f"MotorTest-Bot{bot_id}"
            )

            session["thread"] = thread
            self.session = session
            thread.start()

        return {
            "status": "started",
            "bot_id": bot_id,
            "pwm_left": pwm_left,
            "pwm_right": pwm_right,
            "duration_ms": duration_ms,
        }

    def _wait_for_armed(self, session):
        bot_id = session["bot_id"]
        event = session["event"]

        print(f"[MOTOR TEST] Bot {bot_id}: Sending ARM")

        if not self.command_sender.send_arm(bot_id):
            raise RuntimeError("Failed to send ARM command")

        # Send the first neutral command immediately.
        # The ESP32 watchdog starts when ARM is received.
        if event.is_set():
            print(
                f"[MOTOR TEST] Bot {bot_id}: "
                "Arming cancelled before keepalive"
            )
            return False

        print(
            f"[MOTOR TEST] Bot {bot_id}: "
            "Sending immediate zero-PWM keepalive"
        )

        if not self.command_sender.send_pwm(bot_id, 0, 0):
            raise RuntimeError(
                "Failed to send immediate zero-PWM arming keepalive"
            )

        arm_deadline = time.monotonic() + self.ARM_TIMEOUT
        next_keepalive = (
            time.monotonic() + self.ARM_KEEPALIVE_INTERVAL
        )
        last_logged_state = None

        while time.monotonic() < arm_deadline:
            if event.is_set():
                print(
                    f"[MOTOR TEST] Bot {bot_id}: "
                    "Arming cancelled"
                )
                return False

            safety = self._safety_snapshot(bot_id)

            current_state = (
                safety["armed"],
                safety["cutoff"],
                safety["last_command"],
            )

            if current_state != last_logged_state:
                print(
                    f"[MOTOR TEST] Bot {bot_id}: "
                    f"ARM wait | armed={safety['armed']} "
                    f"cutoff={safety['cutoff']} "
                    f"last_command={safety['last_command']} "
                    f"voltage={safety['voltage']:.2f}V "
                    f"telemetry_age={safety['telemetry_age']:.3f}s"
                )
                last_logged_state = current_state

            if safety["armed"] is True:
                print(
                    f"[MOTOR TEST] Bot {bot_id}: "
                    "ARM confirmed by telemetry"
                )
                return True

            now = time.monotonic()

            if now >= next_keepalive:
                if event.is_set():
                    return False

                print(
                    f"[MOTOR TEST] Bot {bot_id}: "
                    "Sending zero-PWM keepalive"
                )

                sent = self.command_sender.send_pwm(
                    bot_id,
                    0,
                    0
                )

                if not sent:
                    raise RuntimeError(
                        "Failed to send zero-PWM arming keepalive"
                    )

                next_keepalive = (
                    time.monotonic() + self.ARM_KEEPALIVE_INTERVAL
                )

            event.wait(0.025)

        final_safety = self._safety_snapshot(bot_id)

        print(
            f"[MOTOR TEST] Bot {bot_id}: ARM TIMEOUT | "
            f"armed={final_safety['armed']} "
            f"cutoff={final_safety['cutoff']} "
            f"last_command={final_safety['last_command']} "
            f"voltage={final_safety['voltage']:.2f}V"
        )

        raise RuntimeError("ESP32 did not confirm arming")

    def _run_test(self, session):
        bot_id = session["bot_id"]
        event = session["event"]
        send_lock = session["send_lock"]

        try:
            with self.lock:
                session["status"] = "Arming"

            if event.is_set():
                return

            armed = self._wait_for_armed(session)

            if not armed or event.is_set():
                return

            if not self.command_sender.send_mode(
                bot_id,
                session["constant_speed_mode"]
            ):
                raise RuntimeError("Failed to send motor mode")

            safety = self._safety_snapshot(bot_id)

            if safety["armed"] is not True:
                raise RuntimeError(
                    "Robot disarmed before motor test could start"
                )

            with self.lock:
                session["status"] = "Running"

            print(
                f"[MOTOR TEST] Bot {bot_id}: "
                f"Starting bounded PWM test "
                f"L={session['pwm_left']} "
                f"R={session['pwm_right']} "
                f"duration={session['duration_ms']}ms"
            )

            interval = 1.0 / self.COMMAND_HZ
            deadline = (
                time.monotonic()
                + session["duration_ms"] / 1000.0
            )

            while time.monotonic() < deadline:
                if event.is_set():
                    break

                safety = self._safety_snapshot(bot_id)

                if safety["armed"] is not True:
                    raise RuntimeError("Robot is no longer armed")

                if safety["cutoff"] is not False:
                    raise RuntimeError(
                        "Battery cutoff active or unknown"
                    )

                with send_lock:
                    if event.is_set():
                        break

                    sent = self.command_sender.send_pwm(
                        bot_id,
                        session["pwm_left"],
                        session["pwm_right"]
                    )

                if not sent:
                    raise RuntimeError(
                        "PWM command transmission failed"
                    )

                remaining = deadline - time.monotonic()

                if remaining > 0:
                    event.wait(min(interval, remaining))

        except Exception as error:
            session["error"] = str(error)
            print(f"[MOTOR TEST] Bot {bot_id}: {error}")

        finally:
            event.set()

            with send_lock:
                stopped = self._send_safe_stop(bot_id)

            if not stopped:
                session["error"] = (
                    session["error"]
                    or "Could not transmit STOP or DISARM"
                )

            with self.lock:
                session["active"] = False

                if session["error"]:
                    session["status"] = "Failed"
                elif session["status"] != "Stopped":
                    session["status"] = "Completed"

            print(
                f"[MOTOR TEST] Bot {bot_id}: "
                f"{session['status']}"
            )

    def stop_test(self):
        with self.lock:
            session = self.session

            if not session:
                return {
                    "status": "idle",
                    "message": "No motor test session"
                }

            if session["active"]:
                session["status"] = "Stopping"
                session["event"].set()

            bot_id = session["bot_id"]
            send_lock = session["send_lock"]
            thread = session["thread"]
            was_active = session["active"]

        if was_active:
            with send_lock:
                stopped = self._send_safe_stop(bot_id)

            if not stopped:
                with self.lock:
                    session["error"] = (
                        "STOP and DISARM transmission failed"
                    )

        if thread is not threading.current_thread():
            thread.join(timeout=self.STOP_TIMEOUT)

        if thread.is_alive():
            print(
                f"[MOTOR TEST] WARNING: Bot {bot_id} worker "
                "did not stop within timeout"
            )
            return {
                "status": "error",
                "message": "Motor-test worker did not stop within timeout"
            }

        with self.lock:
            if session["error"]:
                return {
                    "status": "error",
                    "message": session["error"]
                }

            if was_active:
                session["status"] = "Stopped"

        return {
            "status": "stopped" if was_active else "idle",
            "bot_id": bot_id
        }

    def get_status(self):
        with self.lock:
            if not self.session:
                return {
                    "active": False,
                    "status": "Idle"
                }

            session = self.session

            return {
                "active": session["active"],
                "status": session["status"],
                "bot_id": session["bot_id"],
                "pwm_left": session["pwm_left"],
                "pwm_right": session["pwm_right"],
                "duration_ms": session["duration_ms"],
                "error": session["error"],
            }

    def shutdown(self):
        result = self.stop_test()

        with self.lock:
            session = self.session

        if session and session["thread"].is_alive():
            return False

        return result["status"] != "error"
