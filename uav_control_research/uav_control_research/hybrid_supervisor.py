from __future__ import annotations

from dataclasses import dataclass

from .apf_controller import APFController
from .interfaces import ControlCommand, ControlMode, GoalState, SectorScan, VehicleState
from .mpc_controller import MPCController


@dataclass(slots=True)
class SupervisorParameters:
    activation_distance: float = 4.0
    collision_distance: float = 1.0
    cpu_fail_safe_threshold: float = 90.0
    cpu_switch_threshold: float = 75.0


class HybridSupervisor:
    def __init__(
        self,
        apf_controller: APFController | None = None,
        mpc_controller: MPCController | None = None,
        params: SupervisorParameters | None = None,
    ) -> None:
        self.apf_controller = apf_controller or APFController()
        self.mpc_controller = mpc_controller or MPCController()
        self.params = params or SupervisorParameters()

    def select_mode(self, sectors: SectorScan, cpu_usage: float) -> ControlMode:
        minimum = sectors.minimum_distance
        if cpu_usage > self.params.cpu_fail_safe_threshold:
            return ControlMode.HYBRID_FAILSAFE_APF
        if minimum <= self.params.activation_distance and cpu_usage <= self.params.cpu_switch_threshold and self.mpc_controller.is_feasible(sectors):
            return ControlMode.MPC
        return ControlMode.APF

    def compute_command(
        self,
        vehicle: VehicleState,
        goal: GoalState,
        sectors: SectorScan,
        cpu_usage: float,
    ) -> ControlCommand:
        mode = self.select_mode(sectors, cpu_usage)
        if sectors.minimum_distance <= self.params.collision_distance:
            mpc_command = self.mpc_controller.compute_command(vehicle, goal, sectors)
            mpc_command.source = f'{mode.value.lower()}_last_defense'
            mpc_command.debug = f'{mpc_command.debug}, collision_barrier=active'
            return mpc_command

        if mode == ControlMode.MPC:
            command = self.mpc_controller.compute_command(vehicle, goal, sectors)
            command.source = 'hybrid_mpc'
            return command

        command = self.apf_controller.compute_command(vehicle, goal, sectors)
        command.source = 'hybrid_apf' if mode == ControlMode.APF else 'hybrid_failsafe_apf'
        command.debug = f'{command.debug}, cpu={cpu_usage:.1f}, mode={mode.value}'
        return command
