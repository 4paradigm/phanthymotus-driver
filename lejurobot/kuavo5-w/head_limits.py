"""Shared Kuavo 5-W v63 head position/speed limits used by head_servo and whole_body_servo."""
from __future__ import annotations

# Hard limits match Kuavo 5-W v63 HeadPlugin bounds (yaw ±30°, pitch ±25°);
# soft defaults leave a 2-3° braking margin inside the mechanical/firmware stops.
HARD_YAW_MIN_DEG = -30.0
HARD_YAW_MAX_DEG = 30.0
HARD_PITCH_MIN_DEG = -25.0
HARD_PITCH_MAX_DEG = 25.0

DEFAULT_YAW_MIN_DEG = -28.0
DEFAULT_YAW_MAX_DEG = 28.0
DEFAULT_PITCH_MIN_DEG = -22.0
DEFAULT_PITCH_MAX_DEG = 22.0

DEFAULT_MAX_WY = 0.35
DEFAULT_MAX_WZ = 0.45
HARD_MAX_PITCH_DEG_S = 40.0
HARD_MAX_YAW_DEG_S = 50.0
