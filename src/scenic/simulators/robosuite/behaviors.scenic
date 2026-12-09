"""Behaviors for dynamic agents in robosuite.

Generic manipulator primitives: ``arm`` is as for the actions (needed only if
the robot has more than one). Scenario-level behaviors should compose these
with ``do ...`` so the overall task, such as where to grasp an object, is
visible in the scenario file.
"""

import numpy as np

from scenic.simulators.robosuite.actions import *
from scenic.simulators.robosuite.actions import _arm

# Metres the goal is set ahead at a command of 1 (OSC_POSE's default; IK arms too).
_MAX_STEP = 0.05

behavior _MoveGripperFully(action, arm):
    """Repeat a gripper action until its command stops ramping and the fingers
    stop moving (no joint moves 1 mm or 1 mrad in 0.1 s)."""
    robot = self.robosuiteObject
    arm = _arm(self, arm)
    gripper = robot.gripper[arm]
    joints = robot._ref_gripper_joint_pos_indexes[arm]
    window = max(1, round(0.1 / simulation().timestep))
    positions = []
    while True:
        before = gripper.current_action.copy()
        take action
        positions.append(robot.sim.data.qpos[joints].copy())
        ramped = np.array_equal(gripper.current_action, before)
        if (ramped and len(positions) > window
                and np.abs(positions[-1] - positions[-1 - window]).max() < 0.001):
            return

behavior OpenGripper(arm=None):
    """Open the gripper fully."""
    do _MoveGripperFully(OpenGripperAction(arm), arm)

behavior CloseGripper(arm=None):
    """Close the gripper fully, on whatever is between its fingers."""
    do _MoveGripperFully(CloseGripperAction(arm), arm)

behavior MoveEndEffectorTo(target, tolerance=0.001, arm=None):
    """Move the end effector in a straight line to a point in world coordinates.

    Slows down within one step's travel of ``target`` (for stability) and
    returns once within ``tolerance`` metres. The gripper and the end
    effector's orientation are left as they are.

    Raises `ManipulatorTimeout` if the end effector ends up 5 cm farther from
    the target than its closest approach (out of reach, robosuite's controller
    can swing the arm across the table), or gets no closer by a tenth in 3
    seconds (blocked or stuck).
    """
    if tolerance <= 0:
        raise ValueError(f"tolerance must be positive, not {tolerance}")
    target = Vector(*target)
    window = round(3 / simulation().timestep)  # the arm's pace is set in seconds
    closest = []
    lastStep = None
    while True:
        if lastStep is not None and simulation().currentTime != lastStep + 1:
            closest = []  # resumed after an interrupt, which may have moved the arm
        lastStep = simulation().currentTime
        error = target - endEffectorPosition(self, arm)
        distance = error.norm()
        if distance < tolerance:
            return
        closest.append(min(distance, closest[-1]) if closest else distance)
        if distance > closest[-1] + 0.05:
            raise ManipulatorTimeout(
                f"MoveEndEffectorTo moving away: {distance * 1000:.1f} mm from the "
                f"target after getting within {closest[-1] * 1000:.1f} mm")
        if len(closest) > window and closest[-1] > 0.9 * closest[-1 - window]:
            raise ManipulatorTimeout(
                f"MoveEndEffectorTo stalled {closest[-1] * 1000:.1f} mm from the target")
        translation = np.clip(worldToArmBase(self, error, arm) / _MAX_STEP, -1, 1)
        take MoveEndEffectorAction(translation, arm=arm)

behavior HoldPosition(arm=None):
    """Hold the end effector where it is, against a load such as a held object.

    Runs until stopped, e.g. ``do HoldPosition() for 2 seconds``. The
    orientation is left free.
    """
    target = endEffectorPosition(self, arm)
    aim = target
    while True:
        position = endEffectorPosition(self, arm)
        # Integral term: creep the aim past the target to cancel the load's
        # sag, capped so a blocked arm does not push ever harder.
        aim = target + np.clip(aim - target + (target - position) / 20, -_MAX_STEP, _MAX_STEP)
        translation = np.clip(worldToArmBase(self, aim - position, arm) / _MAX_STEP, -1, 1)
        take MoveEndEffectorAction(translation, arm=arm)

monitor PrintJoints(robot):
    """Print ``robot``'s arm joint positions (radians or metres, in robosuite's
    order) every step, for debugging, e.g. ``require monitor PrintJoints(ego)``.

    A monitor, not a behavior, so the robot keeps its own behavior. Joint
    state isn't a Scenic property, so it is read from robosuite directly.
    """
    while True:
        robosuiteRobot = robot.robosuiteObject
        positions = robosuiteRobot.sim.data.qpos[robosuiteRobot._ref_joint_pos_indexes]
        print(np.round(positions, 4).tolist())
        wait
