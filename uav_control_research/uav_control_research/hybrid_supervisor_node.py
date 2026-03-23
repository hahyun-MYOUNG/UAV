from __future__ import annotations

from .hybrid_supervisor import HybridSupervisor
from .ros_nodes import BaseControllerNode, spin_node


class HybridSupervisorNode(BaseControllerNode):
    def __init__(self) -> None:
        self.supervisor = HybridSupervisor()
        super().__init__('hybrid_supervisor_node', self._compute)

    def _compute(self):
        return self.supervisor.compute_command(self.vehicle, self.goal, self.sectors, self.cpu_usage)


def main() -> None:
    spin_node(HybridSupervisorNode)
