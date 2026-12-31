
import socket
import threading
import time

from config import (
    BOT_IDS,
    ESP_CMD_PORT,
    ESP_DISCOVERY_PORT,
    DISCOVERY_INTERVAL,
)


class BotDiscovery:
    def __init__(self, system_state):
        self.state = system_state
        self.sock = None
        self.running = False
        self.thread = None
        self.broadcast_address = "10.57.122.255"

    def start(self):
        if self.running:
            return

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", ESP_DISCOVERY_PORT))
        self.sock.settimeout(1.0)

        self.running = True
        self.thread = threading.Thread(
            target=self._discovery_loop,
            daemon=True
        )
        self.thread.start()

        print(f"[DISCOVERY] Listening on UDP port {ESP_DISCOVERY_PORT}")

    def _send_discovery(self):
        try:
            self.sock.sendto(
                b"DISCOVER",
                (self.broadcast_address, ESP_DISCOVERY_PORT)
            )
            print("[DISCOVERY] Broadcast sent")
        except OSError as error:
            print(f"[DISCOVERY] Send error: {error}")

    def _handle_response(self, message):
        parts = message.split(",")

        if len(parts) != 4 or parts[0] != "ACK":
            return

        try:
            bot_id = int(parts[1])
            bot_ip = parts[2]
            rssi = int(parts[3])
        except ValueError:
            return

        if bot_id not in BOT_IDS:
            return

        with self.state.lock:
            bot = self.state.bots.get(bot_id)
            if bot is None:
                return

            old_ip = bot.ip
            bot.ip = bot_ip

        if old_ip != bot_ip:
            print(f"[DISCOVERY] Bot {bot_id}: {old_ip} -> {bot_ip}")
        else:
            print(f"[DISCOVERY] Bot {bot_id}: {bot_ip}, RSSI {rssi} dBm")

    def _discovery_loop(self):
        next_discovery = 0

        while self.running:
            now = time.time()

            if now >= next_discovery:
                self._send_discovery()
                next_discovery = now + DISCOVERY_INTERVAL

            try:
                data, address = self.sock.recvfrom(1024)
                message = data.decode("utf-8").strip()
                self._handle_response(message)

            except socket.timeout:
                continue
            except (UnicodeDecodeError, OSError):
                if not self.running:
                    break

    def stop(self):
        self.running = False

        if self.sock:
            self.sock.close()
            self.sock = None

        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2.0)

        print("[DISCOVERY] Stopped")


class BotCommandSender:
    def __init__(self, system_state):
        self.state = system_state
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.send_lock = threading.Lock()

    def _get_bot_ip(self, bot_id):
        if bot_id not in BOT_IDS:
            print(f"[COMMAND] Unknown bot ID: {bot_id}")
            return None

        with self.state.lock:
            bot = self.state.bots.get(bot_id)
            if bot is None or not bot.ip:
                print(f"[COMMAND] Bot {bot_id} has no known IP")
                return None
            return bot.ip

    def _send(self, bot_id, message):
        bot_ip = self._get_bot_ip(bot_id)
        if bot_ip is None:
            return False

        try:
            with self.send_lock:
                self.sock.sendto(
                    message.encode("ascii"),
                    (bot_ip, ESP_CMD_PORT)
                )

            print(f"[COMMAND] Bot {bot_id} -> {message}")
            return True

        except OSError as error:
            print(f"[COMMAND] Bot {bot_id} send error: {error}")
            return False

    def send_arm(self, bot_id):
        return self._send(bot_id, "ARM")

    def send_disarm(self, bot_id):
        return self._send(bot_id, "DISARM")

    def send_stop(self, bot_id):
        return self._send(bot_id, "STOP")

    def send_mode(self, bot_id, enabled):
        mode = 1 if enabled else 0
        return self._send(bot_id, f"MODE,{mode}")

    def send_pwm(self, bot_id, pwm_left, pwm_right):
        try:
            pwm_left = int(pwm_left)
            pwm_right = int(pwm_right)
        except (TypeError, ValueError):
            return False

        if not (-255 <= pwm_left <= 255):
            return False
        if not (-255 <= pwm_right <= 255):
            return False

        return self._send(
            bot_id,
            f"CMD,{pwm_left},{pwm_right}"
        )

    def disarm_all(self):
        results = {}

        for bot_id in BOT_IDS:
            results[bot_id] = self.send_disarm(bot_id)

        return results

    def close(self):
        if self.sock:
            self.sock.close()
            self.sock = None
