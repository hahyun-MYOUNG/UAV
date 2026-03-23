from __future__ import annotations

from .apf_controller import APFController
from .ros_nodes import BaseControllerNode, spin_node


class APFControllerNode(BaseControllerNode):
    def __init__(self) -> None:
        self.controller = APFController()
        super().__init__('apf_controller_node', self._compute)

    def _compute(self):
        return self.controller.compute_command(self.vehicle, self.goal, self.sectors)


def main() -> None:
    spin_node(APFControllerNode)
