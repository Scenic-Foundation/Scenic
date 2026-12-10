"""Actions for agents in the robosuite model.

Arms use robosuite's OSC_POSE controller with delta input, and every command
lasts one step. An uncommanded arm gives way to loads such as a held object,
because a delta goal follows the measured pose (use `HoldPosition`). Torsos
and heads hold their start pose, which the simulator resends every step, and
grippers their last command.

``arm`` names one of the robot's ``robosuiteObject.arms``; it may be left out
only for a one-armed robot.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from scenic.core.object_types import Object
from scenic.core.simulators import Action
from scenic.core.vectors import Vector

if TYPE_CHECKING:
    from scenic.simulators.robosuite.simulator import RobosuiteSimulation


class ManipulatorTimeout(Exception):
    """Raised when a move gives up on reaching its target."""


def _arm(agent: Object, arm: str | None) -> str:
    """The arm a command is for: ``arm`` if given, else the robot's only arm."""
    arms = agent.robosuiteObject.arms
    if arm is not None:
        if arm not in arms:
            raise ValueError(f"robot has no arm {arm!r}; its arms are {arms}")
        return arm
    if len(arms) > 1:
        raise ValueError(f"robot has arms {arms}; say which with arm=")
    return arms[0]


def endEffectorPosition(agent: Object, arm: str | None = None) -> Vector:
    """Where a robot's end effector (its gripper's grip site) is, in world coordinates."""
    robot = agent.robosuiteObject
    return Vector(*robot.sim.data.site_xpos[robot.eef_site_id[_arm(agent, arm)]])


def worldToArmBase(agent: Object, vector, arm: str | None = None) -> np.ndarray:
    """Rotate a world-frame vector into the arm's base frame, where OSC_POSE
    reads its deltas."""
    controller = agent.robosuiteObject.composite_controller
    _, rotation = controller.get_controller_base_pose(_arm(agent, arm))
    return rotation.T.dot(np.array(list(vector), dtype=float))


class RobotAction(Action):
    """An action for one arm of a robot."""

    def __init__(self, arm: str | None = None) -> None:
        self.arm = arm

    def canBeTakenBy(self, agent: Object) -> bool:
        if not agent.isRobot:
            return False
        arms = agent.robosuiteObject.arms
        return self.arm in arms if self.arm is not None else len(arms) == 1


class MoveEndEffectorAction(RobotAction):
    """Move a robot's end effector for one step (robosuite OSC_POSE, delta input).

    Args:
        translation: (dx, dy, dz) in the arm's base frame (+x forward; Baxter's
            arms point 45 deg outward), each in [-1, 1]; 1 sets the goal 0.05 m
            ahead (the Panda follows at about 0.25 m/s).
        rotation: axis-angle (ax, ay, az) in the arm's base frame, each in
            [-1, 1]; 1 sets the goal 0.5 rad ahead.
        arm: The arm to move; needed only if the robot has more than one.
    """

    def __init__(
        self,
        translation: tuple[float, float, float],
        rotation: tuple[float, float, float] = (0, 0, 0),
        arm: str | None = None,
    ) -> None:
        super().__init__(arm)
        if len(translation) != 3 or len(rotation) != 3:
            raise ValueError(
                f"translation and rotation need 3 components each, not "
                f"{len(translation)} and {len(rotation)}"
            )
        self.delta = np.array([*translation, *rotation], dtype=float)

    def applyTo(self, agent: Object, simulation: RobosuiteSimulation) -> None:
        agent._partCommands[_arm(agent, self.arm)] = self.delta


class _GripperAction(RobotAction):
    """Move a robot's gripper one step toward open or closed; opening or
    closing fully takes several steps (`OpenGripper`, `CloseGripper`).

    Args:
        arm: The arm whose gripper to move; needed only if the robot has
            more than one.
    """

    command = None  # robosuite's gripper input: 1 closes, -1 opens

    def applyTo(self, agent: Object, simulation: RobosuiteSimulation) -> None:
        robot = agent.robosuiteObject
        arm = _arm(agent, self.arm)
        gripper = robot.gripper[arm]
        part = f"{arm}_gripper"
        from robosuite.models.grippers.inspire_hands import (
            InspireLeftHand,
            InspireRightHand,
        )

        # Hands commanded by finger pose, not an open/close nudge. Their fingers
        # relax open without a command, so the simulator repeats the last one.
        if isinstance(gripper, (InspireLeftHand, InspireRightHand)):
            command = np.sign(gripper.grasp_qpos[self.command])
            simulation.holdCommands[robot][part] = command
        else:
            command = np.full(gripper.dof, self.command)
        agent._partCommands[part] = command


class OpenGripperAction(_GripperAction):
    """Open a robot's gripper for one step."""

    command = -1.0


class CloseGripperAction(_GripperAction):
    """Close a robot's gripper for one step."""

    command = 1.0
