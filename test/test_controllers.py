from uav_control_research.apf_controller import APFController
from uav_control_research.hybrid_supervisor import HybridSupervisor
from uav_control_research.interfaces import ControlMode, GoalState, SectorScan, VehicleState
from uav_control_research.mpc_controller import MPCController


def test_apf_pushes_away_from_right_side_obstacle():
    controller = APFController()
    command = controller.compute_command(
        VehicleState(),
        GoalState(x=10.0, y=0.0, z=3.0),
        SectorScan([5.0, 5.0, 1.5, 1.2]),
    )
    assert command.vy > 0.0


def test_mpc_brakes_inside_collision_barrier():
    controller = MPCController()
    command = controller.compute_command(
        VehicleState(),
        GoalState(x=10.0, y=0.0, z=3.0),
        SectorScan([0.8, 0.8, 0.9, 0.7]),
    )
    assert command.vx < 0.0


def test_hybrid_switches_to_mpc_when_cpu_and_distance_allow():
    supervisor = HybridSupervisor()
    mode = supervisor.select_mode(SectorScan([3.5, 3.6, 3.2, 3.1]), cpu_usage=35.0)
    assert mode == ControlMode.MPC


def test_hybrid_failsafe_forces_apf_when_cpu_high():
    supervisor = HybridSupervisor()
    mode = supervisor.select_mode(SectorScan([2.0, 2.0, 2.0, 2.0]), cpu_usage=95.0)
    assert mode == ControlMode.HYBRID_FAILSAFE_APF
