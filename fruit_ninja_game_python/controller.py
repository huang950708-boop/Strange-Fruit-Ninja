"""Input providers for the STM32 Fruit Ninja game.

TCP input protocol (STM32 -> PC):
    # ATT,<time_ms>,<qx>,<qy>,<qz>,<qw>,<ax>,<ay>,<az>\n
    # BTN,<SPACE|ESC>\n
An optional timestamp is also accepted for button events:
    # BTN,<time_ms>,<SPACE|ESC>\n
ATT carries normalized MotionFX ENU orientation, without startup pose removal.
Position is projected from orientation only. Acceleration is telemetry.
Haptic feedback is disabled (no application data is sent back to STM32).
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

# Physical blade axis in the MotionFX body frame, verified by a barrel-roll test.
BLADE_AXIS = "Y"

# Looking almost straight up/down gives an unreliable horizontal heading.
# Defer calibration only, never interrupt a swing after calibration.
MIN_HORIZONTAL = math.sin(math.radians(10.0))


def blade_direction(q):
    """Rotate the physical blade's longitudinal axis into the MotionFX ENU world frame.

    The appropriate column of the quaternion rotation matrix is selected.
    A local rotation around that SAME axis leaves the blade direction unchanged.
    Quaternion order is x, y, z, w.
    """
    x, y, z, w = q
    if BLADE_AXIS == "X":
        return (
            1.0 - 2.0 * (y*y + z*z),
            2.0 * (x*y + w*z),
            2.0 * (x*z - w*y),
        )
    if BLADE_AXIS == "Y":
        return (
            2.0 * (x*y - w*z),
            1.0 - 2.0 * (x*x + z*z),
            2.0 * (y*z + w*x),
        )
    if BLADE_AXIS == "Z":
        return (
            2.0 * (x*z + w*y),
            2.0 * (y*z - w*x),
            1.0 - 2.0 * (x*x + y*y),
        )
    raise ValueError("BLADE_AXIS must be X, Y, or Z")


def screen_basis(forward):
    """Build fixed screen-right and screen-up axes from a unit aim vector.

    ENU world up is +Z. Using only the blade direction discards grip roll.
    Return None when the horizontal heading is too small to calibrate.
    """
    fx, fy, fz = forward
    horizontal = math.hypot(fx, fy)
    if horizontal < MIN_HORIZONTAL:
        return None

    # right = normalize(forward x world_up), up = right x forward.
    right = (fy / horizontal, -fx / horizontal, 0.0)
    up = (right[1] * fz, -right[0] * fz, horizontal)
    return right, up


def screen_position(direction, basis):
    """Project the current unit blade direction onto the fixed screen axes."""
    x, y, z = direction
    right, up = basis
    aim_right = x * right[0] + y * right[1]
    aim_up = x * up[0] + y * up[1] + z * up[2]

    dx = 0.5 * aim_right / SWEEP_RANGE_X
    dy = 0.5 * aim_up / SWEEP_RANGE_Y
    sx = 0.5 + (-dx if INVERT_X else dx)
    sy = 0.5 + (dy if INVERT_Y else -dy)
    return max(0.0, min(1.0, sx)), max(0.0, min(1.0, sy))


@dataclass
class SwordState:
    x: float = 0.5
    y: float = 0.5


class MouseInputProvider:
    """Mouse-based input provider used for local testing."""

    def __init__(self):
        self.state = SwordState()
        self.status_text = "Input: Mouse"

    def poll(self) -> SwordState:
        mx, my = pygame.mouse.get_pos()
        self.state.x = mx / WIDTH
        self.state.y = my / HEIGHT
        return self.state

    def get_button_events(self):
        """Mouse mode has no remote button events."""
        return []

    def reset_position(self):
        """No position reference to reset in mouse mode."""
        pass

    def reset_reference(self):
        """Mouse mode has no IMU reference to reset."""
        pass

    def trigger_haptic(self, event_id: int):
        """Haptic feedback is disabled."""
        pass

    def close(self):
        pass


class WiFiTCPInputProvider:
    """TCP server receiving IMU and button events from STM32."""

    VALID_BUTTONS = {"SPACE", "ESC", "ENTER"}

    def __init__(self, port: int = 8002):
        self.port = port
        self.lock = threading.Lock()

        self.state = SwordState()
        # Calibrate on the first usable ATT after connect or reset.
        self.screen_basis = None
        # Raw MotionFX linear acceleration in g, in the sensor/body frame.
        # Kept for telemetry only; never used to calculate cursor position.
        self.latest_accel_g = None
        self.latest_sample_time_ms = None
        self.rx_timestamps = deque(maxlen=100)
        self.button_events = deque(maxlen=32)
        self.last_invalid_att_log = -math.inf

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
                self.latest_accel_g = None
                self.latest_sample_time_ms = None
                self.screen_basis = None
                self.state = SwordState()
                self.rx_timestamps.clear()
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
                        self.latest_accel_g = None
                        self.latest_sample_time_ms = None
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
        # # ATT,<time_ms>,<qx>,<qy>,<qz>,<qw>,<ax>,<ay>,<az>
        if fields[0] == "# ATT" and len(fields) == 9:
            try:
                time_ms = int(fields[1])
                q = tuple(map(float, fields[2:6]))
                accel_g = tuple(map(float, fields[6:9]))
            except ValueError:
                return

            if not 0 <= time_ms <= 0xFFFFFFFF:
                return
            if not all(math.isfinite(a) for a in q):
                # A non-finite quaternion cannot be projected safely.
                if now - self.last_invalid_att_log >= 1.0:
                    print(f"[Invalid ATT] quaternion={q}, acceleration={accel_g}")
                    self.last_invalid_att_log = now
                return
            norm = math.hypot(*q)
            if not 0.5 <= norm <= 1.5:
                return
            q = tuple(a / norm for a in q)
            # An invalid accelerometer sample must not interrupt valid
            # quaternion-only control. Mark the telemetry unavailable.
            if not all(math.isfinite(a) for a in accel_g):
                accel_g = None

            direction = blade_direction(q)
            with self.lock:
                self.latest_accel_g = accel_g
                self.latest_sample_time_ms = time_ms
                self.rx_timestamps.append(now)
                if self.screen_basis is None:
                    self.screen_basis = screen_basis(direction)
                    # Stay centered while vertical and on the calibration frame.
                    return
                self.state.x, self.state.y = screen_position(direction, self.screen_basis)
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
            )

            if self.client_addr:
                hz = sum(1 for t in self.rx_timestamps if now - t <= 1.0)
                self.status_text = f"STM32: {self.client_addr} ({hz} Hz)"
                if self.screen_basis is None and self.latest_sample_time_ms is not None:
                    self.status_text += " | Aim toward screen to recenter"
            else:
                self.status_text = f"TCP :{self.port} (Waiting for STM32...)"

        return state_copy

    def get_button_events(self):
        """Return and consume all button events received since the last call."""
        with self.lock:
            events = list(self.button_events)
            self.button_events.clear()
        return events

    def reset_position(self):
        """Recenter the next valid pointing sample (compatibility API)."""
        self.reset_reference()

    def reset_reference(self):
        """Aim at screen center with any grip. Capture the next usable direction."""
        with self.lock:
            self.screen_basis = None
            self.state = SwordState()

    def trigger_haptic(self, event_id: int):
        """Intentionally disabled; preserve the game-facing API."""
        pass

    def close(self):
        self.running = False

        with self.lock:
            conn = self.conn
            self.conn = None
            self.client_addr = None
            self.latest_accel_g = None
            self.latest_sample_time_ms = None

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
