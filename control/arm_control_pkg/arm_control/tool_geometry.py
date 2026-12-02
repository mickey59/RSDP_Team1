"""Brush held by the arm flange; offsets are in the joint6_flange frame (metres)."""

import math

BRUSH_HANDLE_LENGTH = 0.225
BRUSH_TILT = math.radians(15)
BRUSH_HEAD_OFFSET = (0.0,
                     BRUSH_HANDLE_LENGTH * math.sin(BRUSH_TILT),
                     BRUSH_HANDLE_LENGTH * math.cos(BRUSH_TILT))
