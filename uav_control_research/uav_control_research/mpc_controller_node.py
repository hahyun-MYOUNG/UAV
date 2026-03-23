from __future__ import annotations

from .mpc_controller import MPCController
from .ros_nodes import BaseControllerNode, spin_node


class MPCControllerNode(BaseControllerNode):
    def __init__(self) -> None:
        self.controller = MPCController()
        super().__init__('mpc_controller_node', self._compute)

    def _compute(self):
        return self.controller.compute_command(self.vehicle, self.goal, self.sectors)


def main() -> None:
    spin_node(MPCControllerNode)
