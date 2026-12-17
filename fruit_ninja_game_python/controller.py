"""Input providers for the STM32 Fruit Ninja game.

TCP input protocol (STM32 -> PC):
    # ATT,<time_ms>,<qx>,<qy>,<qz>,<qw>,<is_slashing>\n
    # SWING,<time_ms>,<LEFT|RIGHT|UP|DOWN>\n
    # BTN,<SPACE|ESC>\n
An optional timestamp is also accepted for button events:
    # BTN,<time_ms>,<SPACE|ESC>\n
PC -> STM32 haptic commands remain the raw ASCII bytes b"1", b"2", b"3".
"""

import math
import socket
import threading
import time
from collections import deque
from dataclasses import dataclass

import pygame

from config import (
    WIDTH,
    HEIGHT,
    SWEEP_RANGE_X,
    SWEEP_RANGE_Y,
    INVERT_X,
    INVERT_Y,
)


@dataclass
class SwordState:
    x: float = 0.5
    y: float = 0.5
    is_slashing: bool = False


class MouseInputProvider:
    """Mouse-based input provider used for local testing."""

    def __init__(self):
        self.state = SwordState()
        self.prev_pos = (WIDTH // 2, HEIGHT // 2)
        self.status_text = "Input: Mouse"

    def poll(self) -> SwordState:
        mx, my = pygame.mouse.get_pos()
        dist = math.hypot(mx - self.prev_pos[0], my - self.prev_pos[1])
        self.prev_pos = (mx, my)

        self.state.x = mx / WIDTH
        self.state.y = my / HEIGHT
        self.state.is_slashing = pygame.mouse.get_pressed()[0] or dist > 12
        return self.state

    def get_button_events(self):
        """Mouse mode has no remote button events."""
        return []

    def trigger_haptic(self, event_id: int):
        print(f"[MOCK HAPTIC] ID={event_id}")

    def close(self):
        pass


class WiFiTCPInputProvider:
    """TCP server receiving IMU, swing, and button events from STM32."""

    VALID_BUTTONS = {"SPACE", "ESC", "ENTER"}

    def __init__(self, port: int = 8002):
        self.port = port
        self.lock = threading.Lock()

        self.state = SwordState()
        self.prev_xy = (0.5, 0.5)
        self.last_swing_label = ""
        self.rx_timestamps = deque(maxlen=100)
        self.button_events = deque(maxlen=32)

        self.client_addr = None
        self.conn = None
        self.running = True
        self.status_text = f"TCP :{port} (Waiting for STM32...)"

        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("0.0.0.0", port))
        self.server.listen(1)
        self.server.settimeout(0.5)

        self.thread = threading.Thread(target=self._serve_loop, daemon=True)
        self.thread.start()

    @property
    def is_connected(self) -> bool:
        with self.lock:
            return self.client_addr is not None

    def _serve_loop(self):
        while self.running:
            try:
                conn, addr = self.server.accept()
            except socket.timeout:
                continue
            except OSError:
                break

            with self.lock:
                self.conn = conn
                self.client_addr = addr[0]
                self.prev_xy = (self.state.x, self.state.y)
                self.last_swing_label = ""
                self.button_events.clear()

            conn.settimeout(1.0)
            buffer = b""

            try:
                while self.running:
                    try:
                        data = conn.recv(1024)
                    except socket.timeout:
                        continue

                    if not data:
                        break

                    buffer += data
                    while b"\n" in buffer:
                        line, buffer = buffer.split(b"\n", 1)
                        message = line.decode("ascii", errors="replace").strip()
                        if message:
                            self._parse_line(message)

            except OSError:
                pass
            finally:
                with self.lock:
                    if self.conn is conn:
                        self.conn = None
                        self.client_addr = None
                        self.state.is_slashing = False
                        self.button_events.clear()

                try:
                    conn.close()
                except OSError:
                    pass

    def _parse_line(self, message: str):
        fields = message.split(",")
        if not fields:
            return

        now = time.monotonic()

        # Attitude packet:
        # # ATT,<time_ms>,<qx>,<qy>,<qz>,<qw>[,<is_slashing>]
        if fields[0] == "# ATT" and len(fields) in (6, 7):
            try:
                qx, qy, qz, qw = map(float, fields[2:6])
                explicit_slash = (
                    fields[6] == "1" if len(fields) == 7 else None
                )
            except ValueError:
                return

            # Project the blade's +X axis onto the screen.
            left = 2.0 * (qx * qy + qw * qz)
            up = 2.0 * (qx * qz - qw * qy)

            sx = 0.5 + (
                left / SWEEP_RANGE_X if INVERT_X else -left / SWEEP_RANGE_X
            ) * 0.5
            sy = 0.5 + (
                up / SWEEP_RANGE_Y if INVERT_Y else -up / SWEEP_RANGE_Y
            ) * 0.5

            sx = max(0.0, min(1.0, sx))
            sy = max(0.0, min(1.0, sy))

            with self.lock:
                dist = math.hypot(sx - self.prev_xy[0], sy - self.prev_xy[1])
                self.prev_xy = (sx, sy)
                self.state.x = sx
                self.state.y = sy
                self.state.is_slashing = (
                    explicit_slash if explicit_slash is not None else dist > 0.018
                )
                self.rx_timestamps.append(now)
            return

        # Swing event:
        # # SWING,<time_ms>,<direction>
        if fields[0] == "# SWING" and len(fields) == 3:
            with self.lock:
                self.last_swing_label = fields[2].strip().upper()
            return

        # Button event:
        # # BTN,SPACE
        # # BTN,ESC
        # An optional timestamp is accepted: # BTN,<time_ms>,SPACE
        if fields[0] in ("# BTN", "# BUTTON") and len(fields) >= 2:
            button = fields[-1].strip().upper()

            if button in self.VALID_BUTTONS:
                with self.lock:
                    self.button_events.append(button)
            return

    def poll(self) -> SwordState:
        now = time.monotonic()

        with self.lock:
            state_copy = SwordState(
                self.state.x,
                self.state.y,
                self.state.is_slashing,
            )

            if self.client_addr:
                hz = sum(1 for t in self.rx_timestamps if now - t <= 1.0)
                swing_info = (
                    f" | Last: {self.last_swing_label}"
                    if self.last_swing_label else ""
                )
                self.status_text = (
                    f"STM32: {self.client_addr} ({hz} Hz){swing_info}"
                )
            else:
                self.status_text = f"TCP :{self.port} (Waiting for STM32...)"

        return state_copy

    def get_button_events(self):
        """Return and consume all button events received since the last call."""
        with self.lock:
            events = list(self.button_events)
            self.button_events.clear()
        return events

    def trigger_haptic(self, event_id: int):
        # Keep the existing PC -> STM32 haptic protocol unchanged.
        payload = str(event_id).encode("ascii")

        with self.lock:
            conn = self.conn

        if conn:
            try:
                conn.sendall(payload)
            except OSError:
                pass

    def close(self):
        self.running = False

        with self.lock:
            conn = self.conn
            self.conn = None
            self.client_addr = None

        if conn:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                conn.close()
            except OSError:
                pass

        try:
            self.server.close()
        except OSError:
            pass

        if self.thread.is_alive():
            self.thread.join(timeout=1.5)
