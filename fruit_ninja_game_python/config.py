# --- Display ---
WIDTH, HEIGHT = 1000, 700
FPS = 120

# --- Physics ---
GRAVITY = 900.0
MAX_GRAVITY = 1400.0

# --- Difficulty ---
MAX_DIFFICULTY = 50.0
HALF_DIFFICULTY_SCORE = 50.0
LIVES = 100

# --- Spawning ---
SPAWN_MIN = 1.1
SPAWN_MAX = 1.8
BOMB_PROBABILITY = 0.10

# --- Combo ---
COMBO_WINDOW = 0.5
MAX_COMBO_MULTIPLIER = 5

# --- Sword Mapping ---
# Main.c projects the blade (+X) onto unit sphere: left/up are in [-1.0, 1.0].
# SWEEP_RANGE = 0.65 means roughly +/-40 degrees covers the full screen.
SWEEP_RANGE_X = 0.30
SWEEP_RANGE_Y = 0.25
INVERT_X = False  # Set True if swinging right moves cursor left
INVERT_Y = False  # Set True if tilting up moves cursor down

# --- Haptic ---
# Haptic IDs sent as single ASCII bytes ('1', '2', '3')
HAPTIC_FRUIT = 1
HAPTIC_COMBO = 2
HAPTIC_BOMB = 3

# Effects constants are in entities.py
