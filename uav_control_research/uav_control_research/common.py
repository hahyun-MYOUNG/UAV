from __future__ import annotations

import math
from typing import Iterable, Tuple

from .interfaces import GoalState, VehicleState


Vector2 = Tuple[float, float]


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def norm2(vector: Iterable[float]) -> float:
    values = list(vector)
    return math.sqrt(sum(component * component for component in values))


def goal_vector(vehicle: VehicleState, goal: GoalState) -> Vector2:
    return goal.x - vehicle.x, goal.y - vehicle.y


def unit(vector: Vector2) -> Vector2:
    magnitude = norm2(vector)
    if magnitude < 1e-9:
        return 0.0, 0.0
    return vector[0] / magnitude, vector[1] / magnitude
