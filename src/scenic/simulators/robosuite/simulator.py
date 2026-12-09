"""Simulator interface for robosuite.

Each simulation builds a robosuite env from its scene: the Table becomes the
arena, and every other object a robot or a free object.
"""

from __future__ import annotations

import math
import time
import warnings

import numpy as np
from robosuite import macros
from robosuite.controllers import load_composite_controller_config
from robosuite.controllers.parts.generic.joint_pos import JointPositionController
from robosuite.environments.manipulation.manipulation_env import ManipulationEnv
from robosuite.models.arenas import TableArena
from robosuite.models.tasks import ManipulationTask
from robosuite.utils.mjcf_utils import array_to_string

from scenic.core.object_types import Object
from scenic.core.scenarios import Scene
from scenic.core.simulators import Simulation, Simulator, SimulatorInterfaceWarning
from scenic.core.vectors import Vector
from scenic.simulators.robosuite.utils import (
    collisionBox,
    robosuiteToScenicOrientation,
    robosuiteToScenicPosition,
    scenicToRobosuitePosition,
    scenicToRobosuiteQuaternion,
    scenicToRobosuiteRobotYaw,
)


def _robotsIn(scene: Scene) -> list[Object]:
    return [obj for obj in scene.objects if obj.isRobot]


def _isLoose(obj: Object) -> bool:
    return not (obj.isRobot or obj.isTable)


def _checkTimestep(timestep: float) -> None:
    """Warn about a timestep robosuite would silently shorten.

    ``timestep`` is Scenic's step, which the user sets. The env gets
    control_freq = 1 / timestep, and each env.step runs
    int((1 / control_freq) / SIMULATION_TIMESTEP) physics steps, where
    SIMULATION_TIMESTEP is robosuite's fixed physics step (0.002 s), not
    Scenic's timestep. The float is truncated, so timestep must be a whole
    number, or MuJoCo's clock unsyncs with Scenic's.
    """
    physics = macros.SIMULATION_TIMESTEP
    steps = int((1 / (1 / timestep)) / physics)
    if math.isclose(steps * physics, timestep):
        return
    physicsRate = round(1 / physics)
    timesteps = [1 / f for f in range(1, physicsRate + 1) if physicsRate % f == 0]
    longer = [t for t in timesteps if t > timestep][-1:]
    shorter = [t for t in timesteps if t < timestep][:1]
    suggestions = " or ".join(f"{t:g}" for t in longer + shorter)
    warnings.warn(
        f"robosuite runs int((1 / control_freq) / {physics:g}) physics steps per "
        f"step, with control_freq = 1 / timestep; for timestep {timestep:g} that is "
        f"{steps}, so each step simulates {steps * physics:g} s, not {timestep:g} s. "
        f"Use a timestep of 1/f seconds "
        f"where f divides {physicsRate} (robosuite's physics rate in Hz), "
        f"e.g. {suggestions} s",
        SimulatorInterfaceWarning,
    )


def _unsupportedReason(robotName: str, gripper: str) -> str | None:
    """Why this robot and gripper aren't supported, or None."""
    if robotName == "SpotWithArm":
        return (
            "robot 'SpotWithArm' isn't supported: it falls over with its legs uncommanded"
        )
    if robotName.startswith("GR1"):
        return (
            f"robot {robotName!r} isn't supported: "
            "the GR1 humanoids each need their own controller workarounds"
        )
    if gripper.startswith("Fourier"):
        return (
            f"gripper {gripper!r} isn't supported: it comes only with the GR1 humanoids"
        )
    if gripper.startswith("Inspire"):
        owner = "PandaDexRH" if gripper == "InspireRightHand" else "PandaDexLH"
        if robotName != owner:
            return (
                f"gripper {gripper!r} fits only robot {owner!r}: "
                f"on {robotName!r} its fingers start inside the arm"
            )
    return None


def _checkScene(scene: Scene) -> None:
    tables = [obj for obj in scene.objects if obj.isTable]
    if len(tables) != 1:
        raise ValueError(f"a robosuite scene needs exactly one Table, not {len(tables)}")
    table = tables[0]
    if (table.yaw, table.pitch, table.roll) != (0, 0, 0):
        raise ValueError(
            "robosuite's table can't be rotated; leave the Table's orientation at 0"
        )
    robots = _robotsIn(scene)
    if not robots:
        raise ValueError("a robosuite scene needs at least one Robot")
    for obj in robots:
        reason = _unsupportedReason(obj.robosuiteName, obj.gripper)
        if reason:
            raise ValueError(reason)


def _absoluteTorsoAndHeadConfig(robotName: str) -> dict:
    # On delta input, the arms' reactive force drags an uncommanded torso or head
    # away; on absolute input, resending the start goal (holdCommands) holds
    # it still.
    config = load_composite_controller_config(robot=robotName)
    for part in ("torso", "head"):
        partConfig = config["body_parts"].get(part)
        if partConfig is not None and partConfig["type"] == "JOINT_POSITION":
            partConfig["input_type"] = "absolute"
    return config


class ScenicRobosuiteEnv(ManipulationEnv):
    """A robosuite env built from a Scenic scene.

    The whole scene goes in here, since MuJoCo can't add bodies to a compiled
    model.
    """

    def __init__(self, scene: Scene, **kwargs) -> None:
        self.scene = scene
        super().__init__(**kwargs)

    def _load_model(self) -> None:
        super()._load_model()

        self.robotFor = dict(zip(_robotsIn(self.scene), self.robots))
        for obj, robot in self.robotFor.items():
            # Scenic positions the robot's shape's center; robosuite, its base.
            base = obj.position + obj.centerToRobosuiteBase.rotatedBy(obj.orientation)
            robot.robot_model.set_base_xpos(scenicToRobosuitePosition(base))
            robot.robot_model.set_base_ori([0, 0, scenicToRobosuiteRobotYaw(obj.yaw)])

        table = next(obj for obj in self.scene.objects if obj.isTable)
        arena = TableArena(
            table_full_size=(table.width, table.length, table.height),
            table_friction=table.friction,
            table_offset=scenicToRobosuitePosition(
                table.position + (0, 0, table.height / 2)  # top of the table
            ),
        )

        self.freeObjects = {
            obj: obj.robosuiteModel(f"object{i}")
            for i, obj in enumerate(self.scene.objects)
            if _isLoose(obj)
        }
        # Scenic positions an object's box center; robosuite, its root body.
        self.boxCenters = {
            obj: Vector(*collisionBox(model)[1])
            for obj, model in self.freeObjects.items()
        }
        for obj, model in self.freeObjects.items():
            center = self.boxCenters[obj].rotatedBy(obj.orientation)
            root = model.get_obj()
            root.set(
                "pos", array_to_string(scenicToRobosuitePosition(obj.position - center))
            )
            root.set(
                "quat", array_to_string(scenicToRobosuiteQuaternion(obj.orientation))
            )

        self.model = ManipulationTask(
            mujoco_arena=arena,
            mujoco_robots=[robot.robot_model for robot in self.robots],
            mujoco_objects=list(self.freeObjects.values()),
        )

    def reward(self, action=None) -> float:
        return 0.0  # scenarios record their own reward


class RobosuiteSimulator(Simulator):
    """Implementation of `Simulator` for robosuite.

    Args:
        render (bool): Whether to open an on-screen viewer.
        real_time (bool): Whether to make each step last at least its timestep,
            so the viewer plays at real speed.
    """

    def __init__(self, render: bool = True, real_time: bool = False) -> None:
        super().__init__()
        self.render = render
        self.real_time = real_time

    def createSimulation(self, scene: Scene, **kwargs) -> RobosuiteSimulation:
        return RobosuiteSimulation(
            scene, render=self.render, real_time=self.real_time, **kwargs
        )


class RobosuiteSimulation(Simulation):
    """Subclass of `Simulation` for robosuite."""

    def __init__(
        self,
        scene: Scene,
        *,
        render: bool,
        real_time: bool,
        timestep: float | None,
        **kwargs,
    ) -> None:
        self.render = render
        self.real_time = real_time
        self.env = None
        timestep = 0.05 if timestep is None else timestep  # robosuite's 20 Hz
        _checkTimestep(timestep)
        _checkScene(scene)
        super().__init__(scene, timestep=timestep, **kwargs)

    def setup(self) -> None:
        robots = _robotsIn(self.scene)
        self.env = ScenicRobosuiteEnv(
            self.scene,
            robots=[obj.robosuiteName for obj in robots],
            gripper_types=[obj.gripper for obj in robots],
            controller_configs=[
                _absoluteTorsoAndHeadConfig(obj.robosuiteName) for obj in robots
            ],
            has_renderer=self.render,
            render_camera=None,  # free camera
            has_offscreen_renderer=False,
            use_camera_obs=False,
            control_freq=1 / self.timestep,
            ignore_done=True,  # Scenic decides when an episode ends; not robosuite
            hard_reset=False,  # the env is built for this scene; don't rebuild it; don't change this variable
        )
        self.env.reset()
        # Fixes the positions of absolute parts that aren't currently being given
        # commands. Only holds for the torso and the head. Only relevant when the
        # robot isn't given full instructions, whether by some RL system or otherwise.
        self.holdCommands = {
            robot: {
                part: controller.goal_qpos.copy()
                for part, controller in robot.composite_controller.part_controllers.items()
                if isinstance(controller, JointPositionController)
                and controller.input_type == "absolute"
            }
            for robot in self.env.robots
        }
        super().setup()

    def createObjectInSimulator(self, obj: Object) -> None:
        # The env already holds every object, so only set the handles.
        if obj.isRobot:
            obj.robosuiteObject = self.env.robotFor[obj]
            obj._partCommands = {}  # this step's commands, by part
        elif _isLoose(obj):
            obj.robosuiteObject = self.env.freeObjects[obj]

    def step(self) -> None:
        start = time.monotonic()
        robots = self.env.robotFor
        action = np.concatenate(
            [
                robot.create_action_vector(self.holdCommands[robot] | obj._partCommands)
                for obj, robot in robots.items()
            ]
        )
        for obj in robots:
            obj._partCommands = {}  # like robosuite, every command lasts one step
        self.env.step(action)
        if self.real_time:
            time.sleep(max(0, self.timestep - (time.monotonic() - start)))

    def getProperties(self, obj: Object, properties: set[str]) -> dict[str, object]:
        if not _isLoose(obj):
            # Robot bases and the table are fixed in place. Joint state isn't a
            # property; `require monitor PrintJoints(ego)` prints it.
            return {prop: getattr(obj, prop) for prop in properties}

        data = self.env.sim.data
        body = obj.robosuiteObject.root_body
        orientation = robosuiteToScenicOrientation(data.get_body_xquat(body))
        yaw, pitch, roll = obj.parentOrientation.localAnglesFor(orientation)
        center = self.env.boxCenters[obj].rotatedBy(orientation)
        angularVelocity = data.get_body_xvelr(body)
        velocity = robosuiteToScenicPosition(
            data.get_body_xvelp(body) + np.cross(angularVelocity, center)
        )
        angularVelocity = robosuiteToScenicPosition(angularVelocity)
        return dict(
            position=robosuiteToScenicPosition(data.get_body_xpos(body)) + center,
            velocity=velocity,
            speed=velocity.norm(),
            angularVelocity=angularVelocity,
            angularSpeed=angularVelocity.norm(),
            yaw=yaw,
            pitch=pitch,
            roll=roll,
        )

    def destroy(self) -> None:
        if self.env is not None:
            self.env.close()
