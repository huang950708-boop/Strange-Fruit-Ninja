"""Input providers for the STM32 Fruit Ninja game.

TCP input protocol (STM32 -> PC):
    # ATT,<time_ms>,<qx>,<qy>,<qz>,<qw>,<is_slashing>,<ax>,<ay>,<az>\n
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

# Inertial cursor settings (tune on the actual STM32 controller).
# The firmware sends MotionFX linear acceleration in g, without gravity.
G_TO_MPS2 = 9.80665
SCREEN_WIDTH_M = 0.80       # Physical translation across the screen width
SCREEN_HEIGHT_M = 0.60      # Physical translation across the screen height
ACCEL_DEADBAND_G = 0.03     # Ignore small residual acceleration/noise
QUIET_TIME_S = 0.18         # Approximate zero-velocity update after quiet motion
MAX_SAMPLE_GAP_S = 0.10     # Do not integrate across a long missing-data gap
ADD_ATTITUDE_PROJECTION = False  # True: add the old pointing offset to translation


class AccelerationIntegrator:
    """Integrate body-frame linear acceleration in the fixed reference frame."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.position = [0.0, 0.0, 0.0]  # metres: forward, left, up
        self.velocity = [0.0, 0.0, 0.0]  # m/s in the same frame
        self.previous_accel = None       # m/s^2
        self.previous_time_ms = None
        self.quiet_time = 0.0

    @staticmethod
    def rotate_acceleration(q, a):
        """Use relative quaternion q to rotate board axes to reference axes.

        Matches the rotation convention in STM32 gesture_task.c:
        +X is forward, +Y is left, +Z is up in the calibrated frame.
        """
        x, y, z, w = q
        ax, ay, az = a
        return (
            (1 - 2*(y*y + z*z))*ax + 2*(x*y - w*z)*ay + 2*(x*z + w*y)*az,
            2*(x*y + w*z)*ax + (1 - 2*(x*x + z*z))*ay + 2*(y*z - w*x)*az,
            2*(x*z - w*y)*ax + 2*(y*z + w*x)*ay + (1 - 2*(x*x + y*y))*az,
        )

    def update(self, time_ms, q, accel_g, is_slashing):
        # 1. Rotate every sample BEFORE integration, then convert g to m/s^2.
        quiet = math.hypot(*accel_g) < ACCEL_DEADBAND_G
        accel = self.rotate_acceleration(q, accel_g)
        accel = tuple(a * G_TO_MPS2 for a in accel)
        if quiet:
            accel = (0.0, 0.0, 0.0)

        # 2. Use STM32's sample timestamps, not the TCP arrival intervals.
        # Unsigned subtraction also handles HAL_GetTick() uint32 rollover.
        if self.previous_time_ms is None:
            self.previous_time_ms = time_ms
            self.previous_accel = accel
            return

        dt = ((time_ms - self.previous_time_ms) & 0xFFFFFFFF) / 1000.0
        if dt == 0:
            return
        self.previous_time_ms = time_ms

        if dt > MAX_SAMPLE_GAP_S:
            # Lost samples or STM32 timer reset: velocity is no longer reliable.
            self.velocity = [0.0, 0.0, 0.0]
            self.previous_accel = accel
            self.quiet_time = 0.0
            return

        # 3. Approximate zero-velocity correction. A quiet non-slashing
        # controller is assumed to be stationary (not true in all cases).
        self.quiet_time = self.quiet_time + dt if quiet and not is_slashing else 0.0
        if self.quiet_time >= QUIET_TIME_S:
            self.velocity = [0.0, 0.0, 0.0]
            self.previous_accel = accel
            return

        # 4. Trapezoidal integration: acceleration -> velocity -> position.
        for axis in range(3):
            v_old = self.velocity[axis]
            v_new = v_old + 0.5 * (self.previous_accel[axis] + accel[axis]) * dt
            self.position[axis] += 0.5 * (v_old + v_new) * dt
            self.velocity[axis] = v_new

        self.previous_accel = accel

    def screen_position(self, q):
        # Project the integrated translation (metres) onto the screen.
        _, left_m, up_m = self.position
        left = left_m / SCREEN_WIDTH_M
        up = up_m / SCREEN_HEIGHT_M

        if ADD_ATTITUDE_PROJECTION:
            # Optional: add the original quaternion-based pointing offset.
            qx, qy, qz, qw = q
            left += (qx*qy + qw*qz) / SWEEP_RANGE_X
            up += (qx*qz - qw*qy) / SWEEP_RANGE_Y

        sx = 0.5 + (left if INVERT_X else -left)
        sy = 0.5 + (up if INVERT_Y else -up)
        return max(0.0, min(1.0, sx)), max(0.0, min(1.0, sy))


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

    def reset_position(self):
        """No inertial position to reset in mouse mode."""
        pass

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
        self.integrator = AccelerationIntegrator()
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
                self.integrator.reset()
                self.state = SwordState()
                self.rx_timestamps.clear()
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
        # # ATT,<time_ms>,<qx>,<qy>,<qz>,<qw>,<is_slashing>,<ax>,<ay>,<az>
        if fields[0] == "# ATT" and len(fields) == 10:
            try:
                time_ms = int(fields[1])
                q = tuple(map(float, fields[2:6]))
                explicit_slash = fields[6].strip() == "1"
                accel_g = tuple(map(float, fields[7:10]))
            except ValueError:
                return

            if not 0 <= time_ms <= 0xFFFFFFFF or fields[6].strip() not in ("0", "1"):
                return
            if not all(math.isfinite(a) for a in (*q, *accel_g)):
                print("Invalid ATT:", q, accel_g)
                return
            norm = math.hypot(*q)
            if not 0.5 <= norm <= 1.5:
                return
            q = tuple(a / norm for a in q)

            with self.lock:
                self.integrator.update(time_ms, q, accel_g, explicit_slash)
                sx, sy = self.integrator.screen_position(q)
                self.state.x = sx
                self.state.y = sy
                self.state.is_slashing = explicit_slash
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

    def reset_position(self):
        """Recenter translation and discard velocity/timestamp history.

        Call with the controller held still, e.g. before starting a round.
        Button parsing itself stays separate from game-state decisions.
        """
        with self.lock:
            self.integrator.reset()
            self.state = SwordState()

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
