import math
import random
import pygame

from config import WIDTH, HEIGHT, GRAVITY

# --- Effect Config ---
SLICE_LIFETIME = 0.6
SLICE_SPEED = 180.0
SLICE_SPIN = 180.0

STAIN_LIFETIME = 3.0
STAIN_ALPHA = 150

class PhysicsObject:
    def __init__(self, x, y, vx, vy, gravity=GRAVITY):
        self.x = x
        self.y = y

        self.vx = vx
        self.vy = vy

        self.gravity = gravity

    def update(self, dt):
        self.x += self.vx * dt
        self.y += self.vy * dt

        self.vy += self.gravity * dt





class Target(PhysicsObject):

    def __init__(self, is_bomb=False, gravity=GRAVITY):

        self.is_bomb = is_bomb
        self.radius = 50 if is_bomb else random.randint(30, 80)

        self.color = (40, 40, 45) if is_bomb else random.choice([
            (235, 64, 52),
            (255, 165, 0),
            (120, 210, 60),
            (245, 215, 66)
        ])

        x = random.uniform(120, WIDTH - 120)
        y = HEIGHT + self.radius

        vx = random.uniform(-180, 180)

        # Dynamic difficulty
        speed_scale = math.sqrt(gravity / GRAVITY)
        vy = random.uniform(-980, -760) * speed_scale

        # Initialize the parent class
        super().__init__(x, y, vx, vy, gravity)

        self.sliced = False

        # Create fruit sprite
        size = self.radius * 2

        self.image = pygame.Surface(
            (size, size), pygame.SRCALPHA
        )

        pygame.draw.circle(
            self.image,
            self.color,
            (self.radius, self.radius),
            self.radius
        )

        if self.is_bomb:
            pygame.draw.circle(
                self.image,
                (255, 60, 60),
                (self.radius, self.radius),
                self.radius,
                4
            )

    def draw(self, surf):
        rect = self.image.get_rect(
            center=(int(self.x), int(self.y))
        )

        surf.blit(self.image, rect)



class SlicedFruit(PhysicsObject):

    def __init__(self, image, x, y, vx, vy,
                 gravity, angular_velocity):

        super().__init__(x, y, vx, vy, gravity)

        self.image = image.copy()

        self.angle = 0.0
        self.angular_velocity = angular_velocity

        self.max_lifetime = SLICE_LIFETIME
        self.lifetime = self.max_lifetime

    def update(self, dt):

        # Linear motion
        super().update(dt)

        # Angular motion
        self.angle += self.angular_velocity * dt

        # Lifetime
        self.lifetime -= dt

    def draw(self, surf):

        # Rotate the fruit
        rotated_image = pygame.transform.rotate(
            self.image, self.angle
        )

        # Fade out
        alpha = int(
            255 * max(0.0, self.lifetime)
            / self.max_lifetime
        )

        rotated_image.set_alpha(alpha)

        rect = rotated_image.get_rect(
            center=(int(self.x), int(self.y))
        )

        surf.blit(rotated_image, rect)


class Stain:
    def __init__(self, x, y, color, radius):

        self.x = x
        self.y = y
        self.max_lifetime = STAIN_LIFETIME
        self.lifetime = self.max_lifetime
        self.color = color

        # Create a transparent surface
        size = radius * 6

        self.image = pygame.Surface(
            (size, size), pygame.SRCALPHA
        )

        center = size // 2

        # Main stain
        pygame.draw.circle(self.image,
            color, (center, center), int(radius * 0.65))

        # Random splashes
        for _ in range(25):

            angle = random.uniform(0, 2 * math.pi)
            distance = random.uniform(0, radius * 2)

            px = center + math.cos(angle) * distance
            py = center + math.sin(angle) * distance

            drop_radius = random.randint(2, max(2, radius // 3))

            pygame.draw.circle(self.image, color,
                (int(px), int(py)), drop_radius)

    def update(self, dt):
        self.lifetime -= dt

    def draw(self, surf):
        alpha = int(
            STAIN_ALPHA * max(0.0, self.lifetime)
            / self.max_lifetime
        )

        self.image.set_alpha(alpha)
        rect = self.image.get_rect(
            center=(int(self.x), int(self.y))
        )

        surf.blit(self.image, rect)


def split_image(image, direction):

    w, h = image.get_size()
    center = pygame.Vector2(w / 2, h / 2)

    d = pygame.Vector2(direction).normalize()
    n = pygame.Vector2(-d.y, d.x)

    length = math.hypot(w, h)
    p1 = center - d * length
    p2 = center + d * length

    pieces = []

    for side in (-1, 1):
        offset = side * n * length

        polygon = [
            tuple(p1),
            tuple(p2),
            tuple(p2 + offset),
            tuple(p1 + offset)
        ]

        mask = pygame.Surface((w, h), pygame.SRCALPHA)

        pygame.draw.polygon(mask,(255, 255, 255, 255), polygon)

        piece = image.copy()

        piece.blit(mask, (0, 0), special_flags=pygame.BLEND_RGBA_MULT)

        pieces.append(piece)
    return pieces



class EffectManager:

    def __init__(self):
        self.sliced_fruits = []
        self.stains = []

    def spawn_slice(self, target, prev_pt, curr_pt):

        # Calculate slash direction
        direction = (pygame.Vector2(curr_pt) - pygame.Vector2(prev_pt))

        # Fallback for stationary sword
        if direction.length_squared() == 0:
            direction = pygame.Vector2(0, 1)

        direction = direction.normalize()

        # Normal vector
        normal = pygame.Vector2(-direction.y, direction.x)

        # Split the fruit image
        pieces = split_image(target.image, direction)

        # Create two sliced fruits
        for side, image in zip((-1, 1), pieces):

            vx = target.vx + side * normal.x * SLICE_SPEED
            vy = target.vy + side * normal.y * SLICE_SPEED

            sliced = SlicedFruit(
                image=image,

                x=target.x + side * normal.x * 2,
                y=target.y + side * normal.y * 2,

                vx=vx,
                vy=vy,

                gravity=target.gravity,

                angular_velocity=side * SLICE_SPIN
            )

            self.sliced_fruits.append(sliced)

        # Create background stain
        self.stains.append(
            Stain(
                target.x,
                target.y,
                target.color,
                target.radius
            )
        )

    def update(self, dt):

        for group in (self.sliced_fruits, self.stains):
            for effect in group[:]:
                effect.update(dt)

                if effect.lifetime <= 0:
                    group.remove(effect)

    def draw_stains(self, surf):
        for stain in self.stains:
            stain.draw(surf)

    def draw_foreground(self, surf):
        for fruit in self.sliced_fruits:
            fruit.draw(surf)

