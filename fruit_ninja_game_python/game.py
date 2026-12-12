"""
# how to run:
## mouse input mode:
$python game.py

## wifi connection input mode:
$python game.py --wifi

## mock wifi connection
$python mock_stm32_wifi.py
"""

import argparse
import math
import random
import socket
import threading
import time
from collections import deque
from dataclasses import dataclass
import pygame

# --- Config ---
WIDTH, HEIGHT = 1000, 700
FPS = 60
GRAVITY = 900.0

# --- Sword Mapping Tuning ---
# Main.c projects the blade (+X) onto unit sphere: left/up are in [-1.0, 1.0].
# SWEEP_RANGE = 0.65 means roughly +/-40 degrees covers the full screen.
SWEEP_RANGE_X = 0.30
SWEEP_RANGE_Y = 0.35
INVERT_X = False  # Set True if swinging right moves cursor left
INVERT_Y = False  # Set True if tilting up moves cursor down

# Combo setting
COMBO_WINDOW = 0.5


# Haptic IDs sent as single ASCII bytes ('1', '2', '3')
HAPTIC_FRUIT = 1
HAPTIC_COMBO = 2
HAPTIC_BOMB = 3


@dataclass
class SwordState:
    x: float = 0.5
    y: float = 0.5
    is_slashing: bool = False


class MouseInputProvider:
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

    def trigger_haptic(self, event_id: int):
        print(f"[MOCK HAPTIC] ID={event_id}")

    def close(self):
        pass


class WiFiTCPInputProvider:
    """TCP server matching STM32 main.c + receiver.py on port 8002."""
    def __init__(self, port: int = 8002):
        self.port = port
        self.lock = threading.Lock()
        self.state = SwordState()
        self.prev_xy = (0.5, 0.5)
        self.last_swing_label = ""
        self.rx_timestamps = deque(maxlen=100)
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
                        self._parse_line(line.decode("ascii", errors="replace").strip())
            except OSError:
                pass
            finally:
                with self.lock:
                    self.conn = None
                    self.client_addr = None
                try:
                    conn.close()
                except OSError:
                    pass

    def _parse_line(self, message: str):
        fields = message.split(",")
        now = time.monotonic()

        if fields[0] == "# ATT" and len(fields) in (6, 7):
            try:
                qx, qy, qz, qw = map(float, fields[2:6])
                explicit_slash = (fields[6] == "1") if len(fields) == 7 else None
            except ValueError:
                return

            # Exact blade (+X) projection from main.c UpdateSwing()
            left = 2.0 * (qx * qy + qw * qz)
            up = 2.0 * (qx * qz - qw * qy)

            sx = 0.5 + (left / SWEEP_RANGE_X if INVERT_X else -left / SWEEP_RANGE_X) * 0.5
            sy = 0.5 + (up / SWEEP_RANGE_Y if INVERT_Y else -up / SWEEP_RANGE_Y) * 0.5
            sx = max(0.0, min(1.0, sx))
            sy = max(0.0, min(1.0, sy))

            with self.lock:
                # Fallback velocity slash detection if main.c hasn't added the 7th field yet
                dist = math.hypot(sx - self.prev_xy[0], sy - self.prev_xy[1])
                self.prev_xy = (sx, sy)
                self.state.x = sx
                self.state.y = sy
                self.state.is_slashing = explicit_slash if explicit_slash is not None else (dist > 0.018)
                self.rx_timestamps.append(now)

        elif fields[0] == "# SWING" and len(fields) == 3:
            with self.lock:
                self.last_swing_label = fields[2]

    def poll(self) -> SwordState:
        now = time.monotonic()
        with self.lock:
            state_copy = SwordState(self.state.x, self.state.y, self.state.is_slashing)
            if self.client_addr:
                hz = sum(1 for t in self.rx_timestamps if now - t <= 1.0)
                swing_info = f" | Last: {self.last_swing_label}" if self.last_swing_label else ""
                self.status_text = f"STM32: {self.client_addr} ({hz} Hz){swing_info}"
            else:
                self.status_text = f"TCP :{self.port} (Waiting for STM32...)"
        return state_copy

    def trigger_haptic(self, event_id: int):
        payload = str(event_id).encode("ascii")  # b"1", b"2", or b"3"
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
            if self.conn:
                try:
                    self.conn.close()
                except OSError:
                    pass
        try:
            self.server.close()
        except OSError:
            pass


class Target:
    def __init__(self, is_bomb: bool = False, gravity: float = 900.0):
        self.is_bomb = is_bomb
        self.radius = 32 if is_bomb else random.randint(28, 38)
        self.color = (40, 40, 45) if is_bomb else random.choice([
            (235, 64, 52), (255, 165, 0), (120, 210, 60), (245, 215, 66)
        ])
        self.x = random.uniform(120, WIDTH - 120)
        self.y = HEIGHT + self.radius
        self.vx = random.uniform(-180, 180)

        # speed up mechanics
        self.gravity = gravity
        speed_scale = math.sqrt(gravity / 900.0)
        self.vy = random.uniform(-980, -760) * speed_scale
        self.sliced = False

    def update(self, dt: float):
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.vy += self.gravity * dt

    def draw(self, surf: pygame.Surface):
        pygame.draw.circle(surf, self.color, (int(self.x), int(self.y)), self.radius)
        if self.is_bomb:
            pygame.draw.circle(surf, (255, 60, 60), (int(self.x), int(self.y)), self.radius, 4)


def segment_hits_circle(p1, p2, cx, cy, r) -> bool:
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq == 0:
        return (cx - p1[0]) ** 2 + (cy - p1[1]) ** 2 <= r * r
    t = max(0.0, min(1.0, ((cx - p1[0]) * dx + (cy - p1[1]) * dy) / seg_len_sq))
    closest_x = p1[0] + t * dx
    closest_y = p1[1] + t * dy
    return (cx - closest_x) ** 2 + (cy - closest_y) ** 2 <= r * r


def lerp(start, end, ratio):
    return start + (end - start) * ratio

def calculate_difficulty(score: float) -> float:
    return 50.0 * score / (score + 50.0)


def main():
    parser = argparse.ArgumentParser(description="STM32 Fruit Ninja Game Engine")
    parser.add_argument("--wifi", action="store_true", help="Receive STM32 TCP stream")
    parser.add_argument("--port", type=int, default=8002, help="TCP listen port (default: 8002)")
    args = parser.parse_args()

    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT), pygame.SCALED)
    pygame.display.set_caption("STM32 Fruit Ninja")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("Helvetica", 28, bold=True)
    small_font = pygame.font.SysFont("Menlo", 18)
    combo_font = pygame.font.SysFont("Helvetica", 52, bold=True)

    # background setting
    background_paths = ["resource/background/woodboard.jpg",
    "resource/background/stoneboard.jpg",
    "resource/background/space.jpg",
    "resource/background/panda.jpg"]
    background = pygame.image.load(random.choice(background_paths)).convert()
    background = pygame.transform.smoothscale(background, (WIDTH, HEIGHT))


    # sound setting
    pygame.mixer.init()
    slice_sound = pygame.mixer.Sound("resource/sounds/slice1.mp3")
    #combo_sound = pygame.mixer.Sound("resource/sounds/combo.wav")
    bomb_sound = pygame.mixer.Sound("resource/sounds/bomb1.mp3")
    bomb_sound.set_volume(0.7)

    controller = WiFiTCPInputProvider(args.port) if args.wifi else MouseInputProvider()
    targets: list[Target] = []
    trail = deque(maxlen=12)

    score = 0
    lives = 50
    spawn_timer = 0.0
    running = True
    combo_count = 0
    combo_timer = 0.0

    try:
        while running:
            dt = clock.tick(FPS) / 1000.0

            combo_timer = max(0.0, combo_timer - dt)
            # difficulty setting
            difficulty = calculate_difficulty(score)
            bomb_probability = 0.10 + difficulty / 200.0
            spawn_min = lerp(1.1, 0.45, difficulty//50)
            spawn_max = lerp(1.8, 0.80, difficulty//50)
            now_gravity = lerp(900.0, 1400.0, difficulty//50)


            if combo_timer == 0:
                combo_count = 0

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

            sword = controller.poll()
            sx, sy = int(sword.x * WIDTH), int(sword.y * HEIGHT)
            prev_pt = trail[-1] if trail else (sx, sy)
            trail.append((sx, sy))

            spawn_timer -= dt
            if spawn_timer <= 0:
                for _ in range(random.randint(1, 3)):
                    targets.append(Target(is_bomb=random.random() < bomb_probability,
                                            gravity = now_gravity))
                spawn_timer = random.uniform(spawn_min, spawn_max)

            sliced_this_frame = 0
            bomb_hit_this_frame = False

            # --- Target update & Collision detection ---
            for t in targets[:]:
                t.update(dt)
                if not t.sliced:
                    if segment_hits_circle(
                        prev_pt, (sx, sy),
                        t.x, t.y, t.radius
                    ):
                        t.sliced = True

                        if t.is_bomb:
                            lives -= 1
                            controller.trigger_haptic(HAPTIC_BOMB)
                            bomb_sound.play()

                            bomb_hit_this_frame = True

                        else:
                            sliced_this_frame += 1
                            slice_sound.play()

                        targets.remove(t)
                        continue

                # Remove missed targets
                if t.y > HEIGHT + t.radius + 60 and t.vy > 0:
                    if not t.is_bomb:
                        lives -= 1

                    targets.remove(t)


            # --- Combo & Score ---
            if bomb_hit_this_frame:
                combo_count = 0
                combo_timer = 0.0

                # Fruits still count, but no combo bonus
                score += sliced_this_frame

            elif sliced_this_frame > 0:
                combo_count += sliced_this_frame
                combo_timer = COMBO_WINDOW

                if combo_count >= 2:
                    score += int(
                        sliced_this_frame * min(5, combo_count // 2)
                    )
                    controller.trigger_haptic(HAPTIC_COMBO)

                else:
                    score += sliced_this_frame
                    controller.trigger_haptic(HAPTIC_FRUIT)

            screen.blit(background, (0, 0))
            for t in targets:
                t.draw(screen)

            if len(trail) >= 2:
                pts = list(trail)
                for i in range(1, len(pts)):
                    # color = (180, 240, 255) if sword.is_slashing else (100, 110, 120)
                    color = (180, 240, 255) 
                    pygame.draw.line(screen, color, pts[i - 1], pts[i], max(2, i))

            pygame.draw.circle(screen, (255, 255, 255), (sx, sy), 6, 2)

            hud = font.render(f"Score: {score}   Lives: {max(0, lives)}", True, (240, 240, 240))
            status = small_font.render(controller.status_text, True, (160, 220, 160))
            screen.blit(hud, (20, 20))
            screen.blit(status, (20, 56))

            # combo text showing
            if combo_count >= 2:
                combo_text = combo_font.render(
                    f"COMBO x{combo_count}",
                    True,
                    (255, 215, 0)
                )
                alpha = int(255 * combo_timer / COMBO_WINDOW)
                combo_text.set_alpha(alpha)

                rect = combo_text.get_rect(center=(WIDTH // 2, 100))

                screen.blit(combo_text, rect)
            pygame.display.flip()

            if lives <= 0:
                print(f"Game Over! Final Score: {score}")
                running = False
    finally:
        controller.close()
        pygame.quit()


if __name__ == "__main__":
    main()