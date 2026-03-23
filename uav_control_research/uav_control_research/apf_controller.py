from __future__ import annotations

from dataclasses import dataclass

from .common import clamp, goal_vector, norm2, unit
from .interfaces import ControlCommand, GoalState, SectorScan, VehicleState


@dataclass(slots=True)
class APFParameters:
    attractive_gain: float = 1.2
    repulsive_gain: float = 2.4
    influence_distance: float = 6.0
    max_speed: float = 2.5
    cruise_speed: float = 1.5
    safe_height_gain: float = 1.0


class APFController:
    def __init__(self, params: APFParameters | None = None) -> None:
        self.params = params or APFParameters()

    def compute_command(
        self,
        vehicle: VehicleState,
        goal: GoalState,
        sectors: SectorScan,
    ) -> ControlCommand:
        attraction = goal_vector(vehicle, goal)
        attraction_dir = unit(attraction)
        attractive_force = (
            attraction_dir[0] * self.params.attractive_gain,
            attraction_dir[1] * self.params.attractive_gain,
        )

        left = sectors.left_distance
        right = sectors.right_distance
        minimum = sectors.minimum_distance
        repulsive_y = 0.0
        if minimum < self.params.influence_distance:
            distance_margin = max(minimum, 0.2)
            repulsive_gain = self.params.repulsive_gain * (1.0 / distance_margin - 1.0 / self.params.influence_distance)
            repulsive_y = repulsive_gain if right < left else -repulsive_gain

        commanded_vx = self.params.cruise_speed * attraction_dir[0] + attractive_force[0]
        commanded_vy = self.params.cruise_speed * attraction_dir[1] + attractive_force[1] + repulsive_y

        velocity_norm = norm2((commanded_vx, commanded_vy))
        if velocity_norm > self.params.max_speed:
            scale = self.params.max_speed / velocity_norm
            commanded_vx *= scale
            commanded_vy *= scale

        vz = clamp((goal.z - vehicle.z) * self.params.safe_height_gain, -1.0, 1.0)
        return ControlCommand(
            vx=commanded_vx,
            vy=commanded_vy,
            vz=vz,
            source='apf',
            debug=f'min={minimum:.2f}, left={left:.2f}, right={right:.2f}',
        )
