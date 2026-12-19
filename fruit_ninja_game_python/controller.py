"""Input providers for the STM32 Fruit Ninja game.

TCP input protocol (STM32 -> PC):
    # ATT,<time_ms>,<qx>,<qy>,<qz>,<qw>,<ax>,<ay>,<az>\n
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
SCREEN_WIDTH_M = 1.0        # Increase to reduce horizontal sensitivity
SCREEN_HEIGHT_M = 0.75       # Increase to reduce vertical sensitivity
ACCEL_DEADBAND_G = 0.05      # Ignore small residual acceleration/noise
QUIET_ANGULAR_RATE_DPS = 60.0  # ZUPT also requires low rotation, measured from quaternions
QUIET_TIME_S = 0.10          # Approximate zero-velocity update after quiet motion
MAX_SAMPLE_GAP_S = 0.10     # Do not integrate across a long missing-data gap
VELOCITY_DAMPING = 0.2      # 1/s; 0.0 disables damping (physical integration)
POSITION_LIMIT = 0.5        # Half a screen; 0.45 leaves a 5% margin, None disables
# Firmware takes its reference at startup. Hold the blade forward and the PCB
# upright then. +90: reference +Y points up, +Z points right; -90: opposite.
# 0 restores the old flat-PCB reference (reference +Y left, +Z up).
REFERENCE_ROLL_DEG = -90.0
ADD_ATTITUDE_PROJECTION = False  # True: add the old pointing offset to translation


def relative_quaternion(reference, current):
    """Return conjugate(reference) * current (unit quaternions, x/y/z/w)."""
    rx, ry, rz, rw = reference
    x, y, z, w = current
    return (
        rw*x - rx*w - ry*z + rz*y,
        rw*y + rx*z - ry*w - rz*x,
        rw*z - rx*y + ry*x - rz*w,
        rw*w + rx*x + ry*y + rz*z,
    )


class AccelerationIntegrator:
    """Integrate body-frame linear acceleration in the fixed screen frame."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.position = [0.0, 0.0, 0.0]  # metres: forward, left, up
        self.velocity = [0.0, 0.0, 0.0]  # m/s in the same frame
        self.previous_accel = None       # m/s^2
        self.previous_time_ms = None
        self.previous_q = None           # unit quaternion for the rotation-rate test
        self.quiet_time = 0.0

    @staticmethod
    def reference_to_screen(vector):
        """Map the firmware's startup reference frame to forward/left/up.

        This is a FIXED mounting rotation, not the live barrel-roll angle.
        """
        forward, y, z = vector
        angle = math.radians(REFERENCE_ROLL_DEG)
        c, s = math.cos(angle), math.sin(angle)
        return forward, c*y - s*z, s*y + c*z

    @staticmethod
    def rotate_acceleration(q, a):
        """Use relative quaternion q to rotate board axes to reference axes.

        Matches the rotation convention in STM32 gesture_task.c:
        +X is the blade axis; Y/Z belong to the firmware's startup reference.
        Use ALL quaternion components, including barrel roll, for acceleration.
        """
        x, y, z, w = q
        ax, ay, az = a
        return (
            (1 - 2*(y*y + z*z))*ax + 2*(x*y - w*z)*ay + 2*(x*z + w*y)*az,
            2*(x*y + w*z)*ax + (1 - 2*(x*x + z*z))*ay + 2*(y*z - w*x)*az,
            2*(x*z - w*y)*ax + 2*(y*z + w*x)*ay + (1 - 2*(x*x + y*y))*az,
        )

    @staticmethod
    def blade_direction(q):
        """Rotate only the blade's +X axis. Local roll around +X has no effect."""
        x, y, z, w = q
        return (
            1 - 2*(y*y + z*z),
            2*(x*y + w*z),
            2*(x*z - w*y),
        )

    def limit_translation(self):
        """Anti-windup: constrain game translation and cancel outward velocity."""
        if POSITION_LIMIT is None:
            return
        for axis, span in ((1, SCREEN_WIDTH_M), (2, SCREEN_HEIGHT_M)):
            limit = POSITION_LIMIT * span
            if self.position[axis] >= limit:
                self.position[axis] = limit
                self.velocity[axis] = min(0.0, self.velocity[axis])
            elif self.position[axis] <= -limit:
                self.position[axis] = -limit
                self.velocity[axis] = max(0.0, self.velocity[axis])

    def update(self, time_ms, q, accel_g):
        # 1. Rotate every sample BEFORE integration, then convert g to m/s^2.
        quiet = math.hypot(*accel_g) < ACCEL_DEADBAND_G
        accel = self.reference_to_screen(self.rotate_acceleration(q, accel_g))
        accel = tuple(a * G_TO_MPS2 for a in accel)
        if quiet:
            accel = (0.0, 0.0, 0.0)

        # 2. Use STM32's sample timestamps, not the TCP arrival intervals.
        # Unsigned subtraction also handles HAL_GetTick() uint32 rollover.
        if self.previous_time_ms is None:
            self.previous_time_ms = time_ms
            self.previous_accel = accel
            self.previous_q = q
            return

        dt = ((time_ms - self.previous_time_ms) & 0xFFFFFFFF) / 1000.0
        if dt == 0:
            return
        self.previous_time_ms = time_ms
        previous_q = self.previous_q
        self.previous_q = q

        if dt > MAX_SAMPLE_GAP_S:
            # Lost samples or STM32 timer reset: velocity is no longer reliable.
            self.velocity = [0.0, 0.0, 0.0]
            self.previous_accel = accel
            self.quiet_time = 0.0
            return

        # 3. Approximate ZUPT: require both small linear acceleration and
        # small orientation change. q and -q represent the same rotation.
        # Constant-velocity translation cannot be detected from IMU alone.
        dot = abs(sum(a * b for a, b in zip(previous_q, q)))
        angle_deg = math.degrees(2.0 * math.acos(min(1.0, dot)))
        rotation_quiet = angle_deg / dt < QUIET_ANGULAR_RATE_DPS
        self.quiet_time = self.quiet_time + dt if quiet and rotation_quiet else 0.0
        if self.quiet_time >= QUIET_TIME_S:
            self.velocity = [0.0, 0.0, 0.0]
            self.previous_accel = accel
            return

        # 4. Trapezoidal integration with optional game-friendly velocity decay.
        decay = math.exp(-VELOCITY_DAMPING * dt)
        for axis in range(3):
            v_old = self.velocity[axis]
            v_new = (v_old + 0.5 * (self.previous_accel[axis] + accel[axis]) * dt) * decay
            self.position[axis] += 0.5 * (v_old + v_new) * dt
            self.velocity[axis] = v_new

        self.limit_translation()
        self.previous_accel = accel

    def screen_position(self, q):
        # Project the integrated translation (metres) onto the screen.
        _, left_m, up_m = self.position
        left = left_m / SCREEN_WIDTH_M
        up = up_m / SCREEN_HEIGHT_M

        if ADD_ATTITUDE_PROJECTION:
            # Optional: project the blade axis, NOT Euler roll/pitch/yaw.
            # A roll about the blade's own +X direction does not move its tip.
            _, aim_left, aim_up = self.reference_to_screen(self.blade_direction(q))
            left += 0.5 * aim_left / SWEEP_RANGE_X
            up += 0.5 * aim_up / SWEEP_RANGE_Y

        sx = 0.5 + (left if INVERT_X else -left)
        sy = 0.5 + (up if INVERT_Y else -up)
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
        """No inertial position to reset in mouse mode."""
        pass

    def reset_reference(self):
        """Mouse mode has no IMU reference to reset."""
        pass

    def trigger_haptic(self, event_id: int):
        print(f"[MOCK HAPTIC] ID={event_id}")

    def close(self):
        pass


class WiFiTCPInputProvider:
    """TCP server receiving IMU and button events from STM32."""

    VALID_BUTTONS = {"SPACE", "ESC", "ENTER"}

    def __init__(self, port: int = 8002):
        self.port = port
        self.lock = threading.Lock()

        self.state = SwordState()
        self.integrator = AccelerationIntegrator()
        # The STM32 already sends a quaternion relative to its startup pose.
        self.q_reference = (0.0, 0.0, 0.0, 1.0)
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
                self.integrator.reset()
                self.q_reference = (0.0, 0.0, 0.0, 1.0)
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
            if not all(math.isfinite(a) for a in (*q, *accel_g)):
                # Keep NaN/Inf out of the integrator; avoid flooding the console.
                if now - self.last_invalid_att_log >= 1.0:
                    print(f"[Invalid ATT] quaternion={q}, acceleration={accel_g}")
                    self.last_invalid_att_log = now
                return
            norm = math.hypot(*q)
            if not 0.5 <= norm <= 1.5:
                return
            q = tuple(a / norm for a in q)

            with self.lock:
                # An explicit recenter request captures the next valid pose.
                # Use the same new reference for BOTH aim and acceleration.
                if self.q_reference is None:
                    self.q_reference = q
                q = relative_quaternion(self.q_reference, q)
                self.integrator.update(time_ms, q, accel_g)
                sx, sy = self.integrator.screen_position(q)
                self.state.x = sx
                self.state.y = sy
                self.rx_timestamps.append(now)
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

    def reset_reference(self):
        """Recenter attitude AND translation, using the next valid ATT sample.

        Hold the board still in the upright, forward-facing pose before calling.
        This is a PC-side reference only; STM32 sensor fusion is not restarted.
        """
        with self.lock:
            self.q_reference = None
            self.integrator.reset()
            self.state = SwordState()

    def trigger_haptic(self, event_id: int):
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
