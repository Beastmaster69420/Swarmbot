
import socket
import threading
import time

from config import PYTHON_TEL_PORT
from core.state import state


class TelemetryReceiver:
    def __init__(self):
        self.sock = None
        self.running = False
        self.thread = None

        self.bots = {
            10: {"voltage": None, "last_seen": None},
            11: {"voltage": None, "last_seen": None},
            12: {"voltage": None, "last_seen": None},
        }

    def start(self):
        if self.running:
            return

        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )
        self.sock.bind(("0.0.0.0", PYTHON_TEL_PORT))
        self.sock.settimeout(1.0)

        self.running = True
        self.thread = threading.Thread(
            target=self._receive_loop,
            daemon=True
        )
        self.thread.start()

        print(
            f"[TELEMETRY] Listening on UDP port "
            f"{PYTHON_TEL_PORT}"
        )

    def _receive_loop(self):
        while self.running:
            try:
                data, address = self.sock.recvfrom(1024)
                message = data.decode("utf-8").strip()
                parts = message.split(",")

                if len(parts) not in (3, 6):
                    continue

                if parts[0] != "TEL":
                    continue

                bot_id = int(parts[1])
                voltage = float(parts[2])

                if bot_id not in self.bots:
                    continue

                if not 0.0 < voltage < 20.0:
                    continue

                now = time.time()

                armed = None
                cutoff = None
                last_command = None

                if len(parts) == 6:
                    if parts[3] not in ("0", "1"):
                        continue
                    if parts[4] not in ("0", "1"):
                        continue

                    armed = parts[3] == "1"
                    cutoff = parts[4] == "1"
                    last_command = parts[5]

                self.bots[bot_id]["voltage"] = voltage
                self.bots[bot_id]["last_seen"] = now

                with state.lock:
                    bot = state.bots.get(bot_id)

                    if bot is not None:
                        bot.v_batt = voltage
                        bot.last_telem = now
                        bot.ip = address[0]

                        if len(parts) == 6:
                            if bot.last_command != last_command:
                                bot.last_command_time = now

                            bot.armed = armed
                            bot.low_voltage_cutoff = cutoff
                            bot.last_command = last_command
                            bot.last_safety_telem = now

                if len(parts) == 6:
                    print(
                        f"[TELEMETRY] Bot {bot_id}: "
                        f"{voltage:.2f} V | "
                        f"Armed: {armed} | "
                        f"Cutoff: {cutoff} | "
                        f"Last command: {last_command}"
                    )
                else:
                    print(
                        f"[TELEMETRY] Bot {bot_id}: "
                        f"{voltage:.2f} V from {address[0]}"
                    )

            except socket.timeout:
                continue

            except (ValueError, UnicodeDecodeError):
                continue

            except OSError:
                break

    def stop(self):
        self.running = False

        if self.sock:
            self.sock.close()
            self.sock = None

        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2.0)
