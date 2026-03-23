from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import List


class ControlMode(str, Enum):
    APF = 'APF'
    MPC = 'MPC'
    HYBRID_FAILSAFE_APF = 'HYBRID_FAILSAFE_APF'


@dataclass(slots=True)
class SectorScan:
    distances: List[float] = field(default_factory=list)

    @property
    def minimum_distance(self) -> float:
        return min(self.distances) if self.distances else float('inf')

    @property
    def left_distance(self) -> float:
        half = len(self.distances) // 2
        left = self.distances[:half] if half > 0 else self.distances
        return min(left) if left else float('inf')

    @property
    def right_distance(self) -> float:
        half = len(self.distances) // 2
        right = self.distances[half:] if half > 0 else self.distances
        return min(right) if right else float('inf')


@dataclass(slots=True)
class VehicleState:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0


@dataclass(slots=True)
class GoalState:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass(slots=True)
class ControlCommand:
    vx: float
    vy: float
    vz: float
    yaw_rate: float = 0.0
    source: str = ''
    debug: str = ''
