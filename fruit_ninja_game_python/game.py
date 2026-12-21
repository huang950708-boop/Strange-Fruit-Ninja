import argparse
import random
from collections import deque

import pygame
import utils

from config import (
    WIDTH, HEIGHT, FPS,
    GRAVITY, MAX_GRAVITY, COMBO_WINDOW,
    HAPTIC_FRUIT, HAPTIC_COMBO, HAPTIC_BOMB, LIVES
)
from controller import MouseInputProvider, WiFiTCPInputProvider
from entities import Target, EffectManager


# ==================== Resource loading ====================

def load_visuals():
    score_font = pygame.font.Font("resource/fonts/RussoOne.ttf", 32)
    small_font = pygame.font.Font("resource/fonts/RussoOne.ttf", 18)
    combo_font = pygame.font.Font("resource/fonts/PermanentMarker.ttf", 64)
    title_font = pygame.font.Font("resource/fonts/PermanentMarker.ttf", 88)
    menu_font = pygame.font.Font("resource/fonts/RussoOne.ttf", 24)

    fonts = (score_font, small_font, combo_font, title_font, menu_font)

    background_paths = [
        "resource/background/woodboard.jpg",
        "resource/background/stoneboard.png",
        "resource/background/space.jpg",
        "resource/background/panda.jpg",
    ]
    background = pygame.image.load(
        random.choice(background_paths)
    ).convert()
    background = pygame.transform.smoothscale(background, (WIDTH, HEIGHT))

    return background, fonts


def load_sounds():
    pygame.mixer.init()

    slice_sound = pygame.mixer.Sound("resource/sounds/slice1.mp3")
    bomb_sound = pygame.mixer.Sound("resource/sounds/bomb1.mp3")
    bomb_sound.set_volume(0.7)
    end_sound = pygame.mixer.Sound("resource/sounds/falling pipe.mp3")

    pygame.mixer.music.load("resource/music/funk.mp3")
    pygame.mixer.music.set_volume(0.25)
    pygame.mixer.music.play(-1)

    return slice_sound, bomb_sound, end_sound


def get_remote_buttons(controller):
    """Read queued STM32 button events; mouse mode returns an empty list."""
    return controller.get_button_events()


# ==================== Menu screens ====================

def draw_start_screen(screen, background, fonts, overlay,
                      status_text, wifi_mode, connected, high_score):
    _, small_font, _, title_font, menu_font = fonts

    screen.blit(background, (0, 0))
    screen.blit(overlay, (0, 0))

    title_shadow = title_font.render("FRUIT NINJA", True, (20, 15, 10))
    title = title_font.render("FRUIT NINJA", True, (255, 215, 60))
    title_rect = title.get_rect(center=(WIDTH // 2, HEIGHT // 2 - 115))
    screen.blit(title_shadow, title_rect.move(5, 6))
    screen.blit(title, title_rect)

    subtitle = menu_font.render("STM32 EDITION", True, (245, 245, 245))
    subtitle_rect = subtitle.get_rect(center=(WIDTH // 2, HEIGHT // 2 - 35))
    screen.blit(subtitle, subtitle_rect)

    best = menu_font.render(f"HIGH SCORE: {high_score}", True, (255, 215, 60))
    screen.blit(best, best.get_rect(center=(WIDTH // 2, HEIGHT // 2 + 14)))

    if wifi_mode:
        if connected:
            message = "STM32 CONNECTED!"
            message_color = (130, 245, 160)
            hint = "AIM AT SCREEN CENTER AND PRESS SPACE TO START"
        else:
            message = "WAITING FOR STM32..."
            message_color = (255, 210, 90)
            hint = "Connect STM32 to the same Wi-Fi network"
    else:
        message = "PRESS SPACE OR CLICK TO START"
        message_color = (255, 235, 160)
        hint = "ESC TO QUIT"

    message_surface = menu_font.render(message, True, message_color)
    message_rect = message_surface.get_rect(
        center=(WIDTH // 2, HEIGHT // 2 + 65)
    )
    screen.blit(message_surface, message_rect)

    hint_surface = small_font.render(hint, True, (220, 220, 220))
    hint_rect = hint_surface.get_rect(
        center=(WIDTH // 2, HEIGHT // 2 + 110)
    )
    screen.blit(hint_surface, hint_rect)

    status_surface = small_font.render(
        status_text, True, (170, 220, 180)
    )
    status_rect = status_surface.get_rect(
        center=(WIDTH // 2, HEIGHT - 35)
    )
    screen.blit(status_surface, status_rect)

    pygame.display.flip()


def show_start_screen(screen, clock, background, fonts,
                      controller, wifi_mode, high_score):
    """SPACE starts; ESC quits. In Wi-Fi mode STM32 must be connected first."""
    overlay = pygame.Surface((WIDTH, HEIGHT), pygame.SRCALPHA)
    overlay.fill((0, 0, 0, 145))


    while True:
        clock.tick(FPS)
        keyboard_start = False
        keyboard_quit = False

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return False

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    keyboard_quit = True
                elif event.key in (pygame.K_SPACE, pygame.K_RETURN):
                    keyboard_start = True

            if not wifi_mode and event.type == pygame.MOUSEBUTTONDOWN:
                keyboard_start = True

        if keyboard_quit:
            return False

        if wifi_mode:
            controller.poll()
            connected = controller.is_connected
            remote_buttons = get_remote_buttons(controller)

            if "ESC" in remote_buttons:
                return False

            if connected and (
                keyboard_start or any(b in ("SPACE", "ENTER") for b in remote_buttons)
            ):
                return True
        else:
            connected = False
            get_remote_buttons(controller)  # Drain any unused events, if present.
            if keyboard_start:
                return True

        draw_start_screen(
            screen, background, fonts, overlay,
            controller.status_text, wifi_mode, connected, high_score
        )


def show_pause_screen(screen, clock, background, fonts, controller):
    """Freeze gameplay and wait for SPACE to resume or ESC to return to menu."""
    _, small_font, _, title_font, menu_font = fonts

    overlay = pygame.Surface((WIDTH, HEIGHT), pygame.SRCALPHA)
    overlay.fill((0, 0, 0, 175))
    paused_frame = screen.copy()

    while True:
        clock.tick(FPS)
        controller.poll()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return "quit"

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE or event.key == pygame.K_RETURN:
                    return "resume"
                if event.key == pygame.K_ESCAPE:
                    return "menu"

            if event.type == pygame.MOUSEBUTTONDOWN:
                return "resume"

        remote_buttons = get_remote_buttons(controller)
        if any(b in ("SPACE", "ENTER") for b in remote_buttons):
            return "resume"
        if "ESC" in remote_buttons:
            return "menu"

        # Keep the last gameplay frame visible underneath the pause overlay.
        screen.blit(paused_frame, (0, 0))
        screen.blit(overlay, (0, 0))

        title = title_font.render("PAUSED", True, (255, 215, 60))
        screen.blit(title, title.get_rect(center=(WIDTH // 2, HEIGHT // 2 - 65)))

        resume_text = menu_font.render(
            "PRESS SPACE TO RESUME", True, (245, 245, 245)
        )
        screen.blit(
            resume_text,
            resume_text.get_rect(center=(WIDTH // 2, HEIGHT // 2 + 20)),
        )

        menu_text = small_font.render(
            "PRESS ESC TO RETURN TO MENU", True, (220, 220, 220)
        )
        screen.blit(
            menu_text,
            menu_text.get_rect(center=(WIDTH // 2, HEIGHT // 2 + 70)),
        )

        status = small_font.render(
            controller.status_text, True, (170, 220, 180)
        )
        screen.blit(status, status.get_rect(center=(WIDTH // 2, HEIGHT - 35)))

        pygame.display.flip()


def show_game_over_screen(screen, clock, background, fonts,
                          controller, final_score, sounds, high_score):
    """SPACE returns to the title screen; ESC quits the application."""
    score_font, small_font, _, title_font, menu_font = fonts

    overlay = pygame.Surface((WIDTH, HEIGHT), pygame.SRCALPHA)
    overlay.fill((0, 0, 0, 175))

    _, _, end_sound = sounds
    end_sound.play()

    while True:
        clock.tick(FPS)
        controller.poll()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return False
            if event.type == pygame.KEYDOWN:
                if event.key in (pygame.K_SPACE, pygame.K_RETURN):
                    return True
                if event.key == pygame.K_ESCAPE:
                    return False
            if event.type == pygame.MOUSEBUTTONDOWN:
                return True

        remote_buttons = get_remote_buttons(controller)
        if any(b in ("SPACE", "ENTER") for b in remote_buttons):
            return True
        if "ESC" in remote_buttons:
            return False

        screen.blit(background, (0, 0))
        screen.blit(overlay, (0, 0))

        title = title_font.render("GAME OVER", True, (255, 90, 80))
        screen.blit(title, title.get_rect(center=(WIDTH // 2, HEIGHT // 2 - 105)))

        score_text = score_font.render(
            f"FINAL SCORE: {final_score}", True, (255, 255, 255)
        )
        screen.blit(
            score_text,
            score_text.get_rect(center=(WIDTH // 2, HEIGHT // 2 - 10)),
        )

        best = menu_font.render(f"HIGH SCORE: {high_score}", True, (255, 215, 60))
        screen.blit(best, best.get_rect(center=(WIDTH // 2, HEIGHT // 2 + 34)))

        hint = menu_font.render(
            "PRESS SPACE TO RETURN TO MENU", True, (255, 215, 60)
        )
        screen.blit(hint, hint.get_rect(center=(WIDTH // 2, HEIGHT // 2 + 96)))

        quit_hint = small_font.render("ESC TO QUIT", True, (220, 220, 220))
        screen.blit(
            quit_hint,
            quit_hint.get_rect(center=(WIDTH // 2, HEIGHT // 2 + 138)),
        )

        pygame.display.flip()


# ==================== Floating score ====================

class FloatingScore:
    """A small score label that rises and fades after a fruit is sliced."""

    def __init__(self, x, y, points):
        self.x = float(x)
        self.y = float(y)
        self.points = points

        self.vx = random.uniform(-18.0, 18.0)
        self.vy = -75.0

        self.lifetime = 0.75
        self.max_lifetime = 0.75

    def update(self, dt):
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.lifetime -= dt

    @property
    def alive(self):
        return self.lifetime > 0.0

    def draw(self, screen, font):
        text = f"+{self.points}"
        color = (255, 230, 90) if self.points == 1 else (255, 175, 55)

        outline = font.render(text, True, (25, 18, 12))
        label = font.render(text, True, color)

        # Keep the popup opaque initially, then fade during its final 0.25 s.
        alpha = int(255 * min(1.0, self.lifetime / 0.25))
        outline.set_alpha(alpha)
        label.set_alpha(alpha)

        rect = label.get_rect(center=(int(self.x), int(self.y)))
        outline_rect = outline.get_rect(center=rect.center)

        for dx, dy in ((-2, 0), (2, 0), (0, -2), (0, 2)):
            screen.blit(outline, outline_rect.move(dx, dy))
        screen.blit(label, rect)


# ==================== Game logic ====================

def spawn_targets(targets, spawn_timer, dt, score):
    spawn_timer -= dt
    if spawn_timer > 0:
        return spawn_timer

    difficulty = utils.calculate_difficulty(score)
    ratio = max(0.0, min(1.0, (difficulty - 1.0) / 49.0))

    bomb_probability = 0.10 + difficulty / 200.0
    spawn_min = utils.lerp(1.1, 0.45, ratio)
    spawn_max = utils.lerp(1.8, 0.80, ratio)
    now_gravity = utils.lerp(GRAVITY, MAX_GRAVITY, ratio)

    for _ in range(random.randint(1, 3)):
        targets.append(Target(
            is_bomb=random.random() < bomb_probability,
            gravity=now_gravity,
        ))

    return random.uniform(spawn_min, spawn_max)


def update_targets(targets, dt, prev_pt, curr_pt,
                   controller, effects, sounds):
    slice_sound, bomb_sound, _ = sounds

    sliced = 0
    bomb_hit = False
    lives_lost = 0
    sliced_positions = []

    for target in targets[:]:
        target.update(dt)

        if not target.sliced and utils.segment_hits_circle(
            prev_pt, curr_pt,
            target.x, target.y, target.radius,
        ):
            target.sliced = True

            if target.is_bomb:
                lives_lost += 1
                bomb_hit = True
                controller.trigger_haptic(HAPTIC_BOMB)
                bomb_sound.play()
            else:
                sliced += 1
                sliced_positions.append((target.x, target.y))
                slice_sound.play()
                effects.spawn_slice(target, prev_pt, curr_pt)

            targets.remove(target)
            continue

        if target.y > HEIGHT + target.radius + 60 and target.vy > 0:
            if not target.is_bomb:
                lives_lost += 1
            targets.remove(target)

    return sliced, bomb_hit, lives_lost, sliced_positions


def update_combo(score, combo_count, combo_timer,
                 sliced, bomb_hit, dt, controller):
    combo_timer = max(0.0, combo_timer - dt)
    if combo_timer == 0:
        combo_count = 0

    if bomb_hit:
        combo_count = 0
        combo_timer = 0.0
        score += sliced

    elif sliced > 0:
        combo_count += sliced
        combo_timer = COMBO_WINDOW

        if combo_count >= 2:
            multiplier = min(5, combo_count // 2)
            score += sliced * multiplier
            controller.trigger_haptic(HAPTIC_COMBO)
        else:
            score += sliced
            controller.trigger_haptic(HAPTIC_FRUIT)

    return score, combo_count, combo_timer


# ==================== Rendering ====================

def draw_sword(screen, trail, curr_pt):
    points = list(trail)
    for i in range(1, len(points)):
        pygame.draw.line(
            screen, (180, 240, 255),
            points[i - 1], points[i], max(2, i),
        )

    pygame.draw.circle(screen, (255, 255, 255), curr_pt, 6, 2)


def render_game(screen, background, targets, effects,
                floating_scores, trail, curr_pt, fonts,
                score, lives, combo_count, combo_timer, status_text, high_score):
    score_font, small_font, combo_font, _, _ = fonts

    screen.blit(background, (0, 0))
    effects.draw_stains(screen)

    for target in targets:
        target.draw(screen)

    effects.draw_foreground(screen)

    # Floating score popups appear above the sliced fruit/effects.
    for popup in floating_scores:
        popup.draw(screen, score_font)

    draw_sword(screen, trail, curr_pt)

    hud = score_font.render(
        f"Score: {score}   Lives: {max(0, LIVES)}",
        True, (240, 240, 240),
    )
    status = small_font.render(status_text, True, (160, 220, 160))
    screen.blit(hud, (20, 20))
    screen.blit(status, (20, 56))
    best = score_font.render(f"High Score: {high_score}", True, (255, 215, 60))
    screen.blit(best, best.get_rect(topright=(WIDTH - 20, 20)))

    if combo_count >= 2:
        combo_text = combo_font.render(
            f"COMBO x{combo_count}", True, (255, 215, 0),
        )
        alpha = int(255 * min(1, 2 * combo_timer / COMBO_WINDOW))
        combo_text.set_alpha(alpha)
        rect = combo_text.get_rect(center=(WIDTH // 2, 100))
        screen.blit(combo_text, rect)

    pygame.display.flip()


# ==================== One round of gameplay ====================

def run_game(screen, clock, background, fonts, controller, sounds, high_score):
    # One recenter per new round. Resuming a paused round keeps its reference.
    controller.reset_reference()
    targets: list[Target] = []
    trail = deque(maxlen=12)
    effects = EffectManager()
    floating_scores = []

    lives = LIVES
    score = 0
    spawn_timer = 0.0
    combo_count = 0
    combo_timer = 0.0

    while lives > 0:
        dt = clock.tick(FPS) / 1000.0
        pause_requested = False
        reset_requested = False

        # Keyboard controls remain available in both input modes.
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return "quit", score
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    reset_requested = True
                if event.key in (pygame.K_SPACE, pygame.K_p):
                    pause_requested = True

        # STM32 button events use the same state-dependent controls.
        remote_buttons = get_remote_buttons(controller)
        if "ESC" in remote_buttons:
            reset_requested = True
        if any(button in ("SPACE", "ENTER") for button in remote_buttons):
            pause_requested = True

        if reset_requested:
            controller.reset_reference()
            trail.clear()  # Do not treat the cursor's recenter jump as a slash.
            continue       # Skip collision detection during this reset frame.

        if pause_requested:
            pygame.mixer.music.pause()
            pause_action = show_pause_screen(
                screen, clock, background, fonts, controller
            )
            pygame.mixer.music.unpause()

            if pause_action == "quit":
                return "quit", score
            if pause_action == "menu":
                return "menu", score

            # Avoid a long sword trail across the pause interval.
            trail.clear()
            continue

        effects.update(dt)

        # Update existing floating score labels.
        for popup in floating_scores[:]:
            popup.update(dt)
            if not popup.alive:
                floating_scores.remove(popup)

        sword = controller.poll()
        curr_pt = (int(sword.x * WIDTH), int(sword.y * HEIGHT))
        prev_pt = trail[-1] if trail else curr_pt
        trail.append(curr_pt)

        spawn_timer = spawn_targets(targets, spawn_timer, dt, score)

        sliced, bomb_hit, lives_lost, sliced_positions = update_targets(
            targets, dt, prev_pt, curr_pt,
            controller, effects, sounds,
        )
        lives -= lives_lost

        score, combo_count, combo_timer = update_combo(
            score, combo_count, combo_timer,
            sliced, bomb_hit, dt, controller,
        )

        # Each fruit popup shows the points awarded for that fruit.
        if bomb_hit:
            points_per_fruit = 1
        elif combo_count >= 2:
            points_per_fruit = min(5, combo_count // 2)
        else:
            points_per_fruit = 1

        for x, y in sliced_positions:
            floating_scores.append(
                FloatingScore(x, y, points_per_fruit)
            )

        render_game(
            screen, background, targets, effects,
            floating_scores, trail, curr_pt, fonts,
            score, lives, combo_count, combo_timer,
            controller.status_text, max(high_score, score),
        )

    print(f"Game Over! Final Score: {score}")
    return "game_over", score


# ==================== Main ====================

def main():
    parser = argparse.ArgumentParser(
        description="STM32 Fruit Ninja Game Engine"
    )
    parser.add_argument(
        "--wifi", action="store_true",
        help="Receive STM32 TCP stream",
    )
    parser.add_argument(
        "--port", type=int, default=8002,
        help="TCP listen port (default: 8002)",
    )
    args = parser.parse_args()

    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT), pygame.SCALED)
    pygame.display.set_caption("STM32 Fruit Ninja")
    clock = pygame.time.Clock()

    background, fonts = load_visuals()
    sounds = load_sounds()

    controller = (
        WiFiTCPInputProvider(args.port)
        if args.wifi else MouseInputProvider()
    )

    # Session only. Scores never decrease within a round, even on a bomb hit.
    high_score = 0
    try:
        while True:
            # Main menu: Wi-Fi mode waits for STM32 connection and SPACE event.
            if not show_start_screen(
                screen, clock, background, fonts,
                controller, args.wifi, high_score,
            ):
                break

            result, final_score = run_game(
                screen, clock, background, fonts,
                controller, sounds, high_score,
            )
            high_score = max(high_score, final_score)

            if result == "quit":
                break

            if result == "game_over":
                return_to_menu = show_game_over_screen(
                    screen, clock, background, fonts,
                    controller, final_score, sounds, high_score
                )
                if not return_to_menu:
                    break
            # result == "menu": loop back to the main menu.

    finally:
        controller.close()
        pygame.quit()


if __name__ == "__main__":
    main()
