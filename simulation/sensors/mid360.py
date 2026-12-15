"""One vertical grid for the moving Gazebo ray sensor and timed cloud adapter.

Angles are in radians. The 33 rows describe this fixture, not physical Livox channels.
"""
import math

MIN_ANGLE = math.radians(-7.0)
MAX_ANGLE = math.radians(52.0)
ROWS = 33
ROW_STEP = (MAX_ANGLE - MIN_ANGLE) / (ROWS - 1)
