from __future__ import annotations

from dataclasses import dataclass

from .common import clamp, goal_vector, norm2, unit
from .interfaces import ControlCommand, GoalState, SectorScan, VehicleState


@dataclass(slots=True)
class MPCParameters:
    horizon_steps: int = 12
    time_step: float = 0.2
    max_speed: float = 2.0
    lateral_weight: float = 1.6
    braking_weight: float = 1.4
    collision_distance: float = 1.0
    activation_distance: float = 4.0


class MPCController:
    def __init__(self, params: MPCParameters | None = None) -> None:
        self.params = params or MPCParameters()

    def is_feasible(self, sectors: SectorScan) -> bool:
        return sectors.minimum_distance > self.params.collision_distance * 0.8

    def compute_command(
        self,
        vehicle: VehicleState,
        goal: GoalState,
        sectors: SectorScan,
    ) -> ControlCommand:
        direction = unit(goal_vector(vehicle, goal))
        minimum = sectors.minimum_distance
        left = sectors.left_distance
        right = sectors.right_distance

        braking_ratio = 1.0
        if minimum < self.params.activation_distance:
            braking_ratio = clamp(minimum / self.params.activation_distance, 0.15, 1.0)

        side_bias = self.params.lateral_weight if right < left else -self.params.lateral_weight
        if minimum > self.params.activation_distance:
            side_bias = 0.0

        vx = direction[0] * self.params.max_speed * braking_ratio
        vy = direction[1] * self.params.max_speed * braking_ratio + side_bias * (1.0 - braking_ratio)

        speed = norm2((vx, vy))
        if speed > self.params.max_speed:
            scale = self.params.max_speed / speed
            vx *= scale
            vy *= scale

        emergency_vx = 0.0
        if minimum <= self.params.collision_distance:
            emergency_vx = -self.params.braking_weight
            vy = side_bias

        return ControlCommand(
            vx=vx + emergency_vx,
            vy=vy,
            vz=clamp(goal.z - vehicle.z, -0.8, 0.8),
            source='mpc',
            debug=f'min={minimum:.2f}, braking={braking_ratio:.2f}, feasible={self.is_feasible(sectors)}',
        )
