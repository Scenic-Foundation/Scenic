import glob
import json
import math
import os
import subprocess
import sys
import textwrap

import numpy as np
import pytest

pytest.importorskip("robosuite")

from robosuite.models.objects import MujocoXMLObject

import scenic
from scenic.core.errors import InvalidScenarioError
from scenic.core.simulators import SimulatorInterfaceWarning, TerminationType
from scenic.simulators.robosuite.actions import ManipulatorTimeout
from scenic.simulators.robosuite.simulator import RobosuiteSimulation, ScenicRobosuiteEnv
from scenic.simulators.robosuite.utils import collisionBox
from tests.utils import pickle_test, sampleScene, tryPickling

EXAMPLES = os.path.join(os.path.dirname(__file__), "..", "..", "..", "examples")


def simulate(code, maxSteps, timestep=None):
    scenario = scenic.scenarioFromString(textwrap.dedent(code), params={"render": False})
    return run(scenario, maxSteps, timestep)


def simulateExample(name, maxSteps, params={}):
    path = os.path.join(EXAMPLES, "robosuite", name)
    return run(
        scenic.scenarioFromFile(path, params={"render": False, **params}), maxSteps
    )


def run(scenario, maxSteps, timestep=None):
    scene, _ = scenario.generate(maxIterations=100)
    simulator = scenario.getSimulator()
    try:
        return simulator.simulate(scene, maxSteps=maxSteps, timestep=timestep)
    finally:
        simulator.destroy()


@pytest.fixture
def endEffectorPath(monkeypatch):
    path = []
    step = RobosuiteSimulation.step

    def recordingStep(self):
        step(self)
        robot = self.env.robots[0]
        path.append(self.env.sim.data.site_xpos[robot.eef_site_id["right"]].copy())

    monkeypatch.setattr(RobosuiteSimulation, "step", recordingStep)
    return path


def test_basic(loadLocalScenario):
    scenario = loadLocalScenario("basic.scenic", params={"render": False})
    simulation = run(scenario, maxSteps=3)
    assert len(simulation.result.trajectory) == 4


def test_compiling_with_cached_meshes_does_not_import_robosuite():
    paths = sorted(glob.glob(os.path.join(EXAMPLES, "robosuite", "*.scenic")))
    for path in paths:  # builds and caches every example's robot meshes
        scenic.scenarioFromFile(path).generate(maxIterations=100)
    # A fresh process, since this one has imported robosuite already.
    check = (
        "import sys, scenic\n"
        "for path in sys.argv[1:]:\n"
        "    scenic.scenarioFromFile(path).generate(maxIterations=100)\n"
        "print(sorted({'robosuite', 'mujoco'} & set(sys.modules)))\n"
    )
    result = subprocess.run(
        [sys.executable, "-c", check, *paths], capture_output=True, text=True, check=False
    )
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == "[]"


@pickle_test
@pytest.mark.slow
def test_pickle(loadLocalScenario):
    scenario = tryPickling(loadLocalScenario("basic.scenic"))
    tryPickling(sampleScene(scenario, maxIterations=100))


def test_cube_starts_at_scenic_pose_and_rests_on_table():
    simulation = simulate(
        """
        model scenic.simulators.robosuite.model
        new Table
        new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg
        cube = new Box at (0.1, 0.1, 0.85), facing 30 deg
        record initial cube.position as start
        record final cube.position as end
        record final cube.yaw as yaw
        """,
        maxSteps=60,
    )
    records = simulation.result.records
    assert tuple(records["start"]) == pytest.approx((0.1, 0.1, 0.85))
    # Table top is at z = 0.8 and the cube is 0.04 m tall.
    assert tuple(records["end"]) == pytest.approx((0.1, 0.1, 0.82), abs=1e-3)
    assert records["yaw"] == pytest.approx(math.radians(30), abs=1e-3)


def test_env_reset_returns_cube_to_its_scenic_pose(monkeypatch):
    afterReset = {}
    destroy = RobosuiteSimulation.destroy

    def resetThenDestroy(self):
        self.env.reset()
        (cube,) = [obj for obj in self.objects if not (obj.isRobot or obj.isTable)]
        afterReset.update(self.getProperties(cube, {"position", "yaw"}))
        destroy(self)

    monkeypatch.setattr(RobosuiteSimulation, "destroy", resetThenDestroy)
    simulate(
        """
        model scenic.simulators.robosuite.model
        new Table
        new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg
        new Box at (0.1, 0.1, 0.85), facing 30 deg
        """,
        maxSteps=20,  # long enough for the cube to fall onto the table
    )
    assert tuple(afterReset["position"]) == pytest.approx((0.1, 0.1, 0.85))
    assert afterReset["yaw"] == pytest.approx(math.radians(30))


# Sizes are random and uneven, about 0.7-1.3 times each class's default.
# Uniformly scaled classes (Ball, RoundNut) take only a width.
@pytest.mark.parametrize(
    "cls, size, rolls",
    [
        (
            "Box",
            "with width Range(0.03, 0.05), with length Range(0.05, 0.07), with height Range(0.02, 0.06)",
            False,
        ),
        ("Ball", "with width Range(0.03, 0.06)", True),
        ("Cylinder", "with width Range(0.03, 0.05), with height Range(0.05, 0.1)", False),
        (
            "Bottle",
            "with width Range(0.04, 0.07), with length Range(0.04, 0.07), with height Range(0.12, 0.2)",
            False,
        ),
        (
            "Can",
            "with width Range(0.035, 0.065), with length Range(0.035, 0.065), with height Range(0.06, 0.1)",
            False,
        ),
        (
            "Lemon",
            "with width Range(0.05, 0.085), with length Range(0.03, 0.05), with height Range(0.03, 0.05)",
            True,
        ),
        (
            "Milk",
            "with width Range(0.03, 0.05), with length Range(0.03, 0.05), with height Range(0.1, 0.18)",
            False,
        ),
        (
            "Bread",
            "with width Range(0.035, 0.06), with length Range(0.03, 0.05), with height Range(0.035, 0.06)",
            False,
        ),
        (
            "Cereal",
            "with width Range(0.07, 0.13), with length Range(0.04, 0.06), with height Range(0.1, 0.15)",
            False,
        ),
        (
            "SquareNut",
            "with width Range(0.09, 0.16), with length Range(0.06, 0.11), with height Range(0.015, 0.025)",
            False,
        ),
        ("RoundNut", "with width Range(0.1, 0.18)", False),
    ],
)
def test_free_object_of_random_size_rests_on_table_where_placed(cls, size, rolls):
    simulation = simulate(
        f"""
        model scenic.simulators.robosuite.model
        new Table
        new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg
        # 5 mm above the table top, which is at z = 0.8.
        obj = new {cls} {size}, facing 30 deg, on (0.05, -0.05, 0.805)
        record initial (obj.width, obj.length, obj.height) as size
        record final obj.position as end
        """,
        maxSteps=200 if rolls else 40,  # one standing on its narrow side rolls a while
    )
    records = simulation.result.records
    width, length, height = records["size"]
    (model,) = simulation.env.freeObjects.values()

    assert tuple(collisionBox(model)[0]) == pytest.approx(
        (width, length, height), rel=1e-3
    )
    if rolls:
        # A round object can roll onto its narrower side.
        assert records["end"].z - min(length, height) / 2 == pytest.approx(0.8, abs=2e-3)
    else:
        assert records["end"].z - height / 2 == pytest.approx(0.8, abs=2e-3)
        assert tuple(records["end"])[:2] == pytest.approx((0.05, -0.05), abs=3e-3)


# A tall box released tilted on a near-frictionless table. A contact takes the
# larger friction of its two objects, so the box's own friction decides: with
# grip its base stays put and it tips over about it; without grip its base
# slides out and its center falls straight down.
@pytest.mark.parametrize(
    "friction, minShift, maxShift", [(1.0, 0.04, 0.08), (0.01, 0, 0.002)]
)
def test_box_friction_decides_whether_tilted_box_tips_or_slides(
    friction, minShift, maxShift
):
    simulation = simulate(
        f"""
        model scenic.simulators.robosuite.model
        new Table with friction (0.01, 0.005, 0.0001)
        new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg
        # Pitched 30 deg, its lowest edge 3 mm above the table top at z = 0.8.
        box = new Box with width 0.02, with length 0.02, with height 0.16,
            with friction ({friction}, 0.005, 0.0001),
            at (0.1, 0, 0.877), facing (0, 30 deg, 0)
        record final box.position as end
        """,
        maxSteps=40,
    )
    end = simulation.result.records["end"]
    assert end.z == pytest.approx(0.81, abs=2e-3)  # lying on the table
    assert minShift <= math.hypot(end.x - 0.1, end.y) <= maxShift


@pytest.mark.parametrize(
    "cls, size, volume",
    [
        (
            "Box",
            "with width 0.04, with length 0.05, with height 0.06",
            0.04 * 0.05 * 0.06,
        ),
        ("Ball", "with width 0.06", math.pi / 6 * 0.06**3),
        ("Cylinder", "with width 0.04, with height 0.1", math.pi * 0.02**2 * 0.1),
    ],
)
def test_primitive_mass_follows_its_density(monkeypatch, cls, size, volume):
    masses = []

    def recordingStep(self):
        (model,) = self.env.freeObjects.values()
        sim = self.env.sim
        masses.append(sim.model.body_mass[sim.model.body_name2id(model.root_body)])

    monkeypatch.setattr(RobosuiteSimulation, "step", recordingStep)
    simulate(
        f"""
        model scenic.simulators.robosuite.model
        new Table
        new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg
        new {cls} {size}, with density 300, on (0.1, 0, 0.8)
        """,
        maxSteps=2,
    )
    assert masses[0] == pytest.approx(300 * volume, rel=1e-3)


def test_lift_example_matches_robosuite_lift(monkeypatch):
    import robosuite

    lift = robosuite.make(
        "Lift",
        robots="Panda",
        has_renderer=False,
        has_offscreen_renderer=False,
        use_camera_obs=False,
    )
    liftBase = lift.sim.data.body_xpos[
        lift.sim.model.body_name2id(lift.robots[0].robot_model.root_body)
    ].copy()
    lift.close()

    # Keep the env open after the run so the test can inspect it.
    monkeypatch.setattr(RobosuiteSimulation, "destroy", lambda self: None)
    env = simulateExample("lift.scenic", maxSteps=1).env
    base = env.sim.data.body_xpos[
        env.sim.model.body_name2id(env.robots[0].robot_model.root_body)
    ]
    # Scenic leaves a 0.05 mm contact gap under objects placed `on` something.
    assert base == pytest.approx(liftBase, abs=1e-4)
    assert env.model.mujoco_arena.table_offset == pytest.approx((0, 0, 0.8))
    env.close()


def test_stack_example_cubes_settle_on_table_unstacked():
    simulation = simulateExample("stack.scenic", maxSteps=30)
    _, _, cubeA, cubeB = simulation.result.trajectory[-1]
    # The table top is at z = 0.8; cubeA is 4 cm tall and cubeB 5 cm.
    assert cubeA.z == pytest.approx(0.82, abs=1e-3)
    assert cubeB.z == pytest.approx(0.825, abs=1e-3)
    assert simulation.result.records["reward"][-1][1] == 0


@pytest.mark.parametrize(
    "position, facing, direction",
    [("(-0.56, 0, 0)", "-90 deg", (1, 0, 0)), ("(0, -0.56, 0)", "0 deg", (0, 1, 0))],
)
def test_end_effector_moves_toward_robot_forward(
    endEffectorPath, position, facing, direction
):
    simulate(
        f"""
        model scenic.simulators.robosuite.model
        behavior Forward():
            while True:
                take MoveEndEffectorAction((1, 0, 0))
        new Table
        ego = new Robot at robotPositionFor({position}, {facing}), facing {facing}, with behavior Forward
        """,
        maxSteps=15,
    )
    moved = endEffectorPath[-1] - endEffectorPath[0]
    assert np.dot(moved / np.linalg.norm(moved), direction) > 0.95


def tableAndRobot():
    scenario = scenic.scenarioFromString(
        textwrap.dedent(
            """
            model scenic.simulators.robosuite.model
            new Table
            new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg
            """
        ),
        params={"render": False},
    )
    scene, _ = scenario.generate(maxIterations=100)
    return scene, scenario.getSimulator()


@pytest.mark.parametrize("timestep", [0.05, 0.02])
def test_mujoco_time_matches_scenic_time(monkeypatch, timestep):
    scene, simulator = tableAndRobot()
    monkeypatch.setattr(RobosuiteSimulation, "destroy", lambda self: None)
    simulation = simulator.simulate(scene, maxSteps=30, timestep=timestep)
    assert simulation.env.sim.data.time == pytest.approx(30 * timestep)


# Not whole 0.002 s physics steps; a multiple robosuite's float division
# undercounts; shorter than one physics step.
@pytest.mark.parametrize(
    "timestep, suggestion",
    [
        (1 / 30, "e.g. 0.04 or 0.02 s"),
        (0.086, "e.g. 0.1 or 0.05 s"),
        (0.001, "e.g. 0.002 s"),
        (0.11, "e.g. 0.2 or 0.1 s"),  # 1 / (1 / 0.11) is a hair under 0.11
    ],
)
def test_timestep_robosuite_cannot_simulate_warns(timestep, suggestion):
    scene, simulator = tableAndRobot()
    with pytest.warns(SimulatorInterfaceWarning, match=suggestion):
        simulator.simulate(scene, maxSteps=1, timestep=timestep)


@pytest.mark.parametrize(
    "scene, message",
    [
        (
            'new Table\nnew Robot on (-0.66, 0, 0), with gripper "InspireRightHand"',
            "fits only",
        ),
        (
            'new Table\nnew Robot on (-0.66, 0, 0), with gripper "FourierRightHand"',
            "comes only with the GR1",
        ),
        (
            'new Table\nnew Robot on (-0.9, 0, 0), with robosuiteName "SpotWithArm"',
            "falls over",
        ),
        (
            'new Table\nnew Robot on (-0.55, 0, 0), with robosuiteName "GR1"',
            "GR1 humanoids",
        ),
        (
            'new Table\nnew Robot on (-0.55, 0, 0), with robosuiteName "GR1FloatingBody"',
            "GR1 humanoids",
        ),
        ("new Table facing 30 deg\nnew Robot on (-0.8, 0, 0)", "can't be rotated"),
        ("new Robot", "exactly one Table"),
    ],
)
def test_scene_the_interface_cannot_build_is_rejected(scene, message):
    with pytest.raises(ValueError, match=message):
        simulate("model scenic.simulators.robosuite.model\n" + scene, maxSteps=1)


def test_dexterous_hand_named_on_its_own_robot_is_accepted():
    simulation = simulate(
        """
        model scenic.simulators.robosuite.model
        new Table
        new Robot on (-0.66, 0, 0), with robosuiteName "PandaDexRH",
            with gripper "InspireRightHand"
        """,
        maxSteps=1,
    )
    assert simulation.result.terminationType == TerminationType.timeLimit


def test_failed_setup_raises_its_own_error_and_next_simulation_runs(monkeypatch):
    def fail(self):
        raise RuntimeError("robosuite failed to build")

    scene, simulator = tableAndRobot()
    with monkeypatch.context() as patch:
        patch.setattr(ScenicRobosuiteEnv, "_load_model", fail)
        with pytest.raises(RuntimeError, match="robosuite failed to build"):
            simulator.simulate(scene, maxSteps=1)
    assert simulator.simulate(scene, maxSteps=1) is not None


# Scenes differing in what MuJoCo fixes at compile time: which robot, how many
# objects, their sizes and masses. Each runs on the same simulator.
_SCENES = [
    (
        "Panda",
        [(0.04, 0.04, 0.04, 300)],
    ),
    (
        "UR5e",
        [(0.03, 0.05, 0.08, 1000), (0.06, 0.02, 0.03, 2000)],
    ),
]


def test_one_simulator_builds_each_scene_with_its_own_robot_and_objects(monkeypatch):
    step = RobosuiteSimulation.step

    def measuringStep(self):
        step(self)
        sim = self.env.sim
        self.measured = [
            (
                sim.model.body_mass[sim.model.body_name2id(model.root_body)],
                sim.data.body_xpos[sim.model.body_name2id(model.root_body)][2],
            )
            for model in self.env.freeObjects.values()
        ]

    monkeypatch.setattr(RobosuiteSimulation, "step", measuringStep)
    simulator = None
    try:
        for robot, boxes in _SCENES:
            code = f"""
                model scenic.simulators.robosuite.model
                new Table
                new Robot at robotPositionFor((-0.56, 0, 0), -90 deg, "{robot}"),
                    facing -90 deg, with robosuiteName "{robot}"
                """
            for i, (width, length, height, density) in enumerate(boxes):
                code += f"""
                new Box with width {width}, with length {length}, with height {height},
                    with density {density}, on ({0.1 * i}, 0, 0.805)
                """
            scenario = scenic.scenarioFromString(
                textwrap.dedent(code), params={"render": False}
            )
            scene, _ = scenario.generate(maxIterations=100)
            simulator = simulator or scenario.getSimulator()
            simulation = simulator.simulate(scene, maxSteps=40)

            assert [r.name for r in simulation.env.robots] == [robot]
            models = list(simulation.env.freeObjects.values())
            assert len(simulation.measured) == len(boxes)
            for model, (mass, z), (width, length, height, density) in zip(
                models, simulation.measured, boxes
            ):
                assert tuple(collisionBox(model)[0]) == pytest.approx(
                    (width, length, height), rel=1e-3
                )
                assert mass == pytest.approx(density * width * length * height, rel=1e-3)
                # Resting on the table top, at z = 0.8.
                assert z == pytest.approx(0.8 + height / 2, abs=2e-3)
    finally:
        simulator.destroy()


def test_idle_tiago_holds_its_torso():
    simulation = simulate(
        """
        model scenic.simulators.robosuite.model
        new Table
        ego = new Robot at robotPositionFor((-0.9, 0, 0), -90 deg, "Tiago"), facing -90 deg,
            with robosuiteName "Tiago"
        record initial endEffectorPosition(ego, "right") as start
        record final endEffectorPosition(ego, "right") as end
        """,
        maxSteps=20,
    )
    records = simulation.result.records
    assert (records["end"] - records["start"]).norm() < 0.002


def test_collision_box_is_in_root_body_frame():
    # The slab's root body is turned 90 deg about y in the XML.
    path = os.path.join(os.path.dirname(__file__), "rotated_slab.xml")
    size, _ = collisionBox(MujocoXMLObject(path, name="slab"))
    assert tuple(size) == pytest.approx((0.1, 0.04, 0.02))


# The gripper's command ramps per step but its fingers move in seconds, so at
# 500 Hz the command saturates long before the fingers have moved.
@pytest.mark.parametrize("timestep", [0.05, 0.002])
def test_gripper_behaviors_return_with_fingers_moved(timestep):
    simulation = scenic.scenarioFromString(
        textwrap.dedent(
            """
            model scenic.simulators.robosuite.model
            behavior Grip():
                do OpenGripper()
                take CloseGripperAction()  # one step: record the open fingers
                do CloseGripper()
                terminate simulation
            new Table
            ego = new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg, with behavior Grip
            """
        ),
        params={"render": False},
    )
    scene, _ = simulation.generate(maxIterations=100)
    simulator = simulation.getSimulator()
    fingers = []
    step = RobosuiteSimulation.step

    def recordingStep(self):
        step(self)
        robot = self.env.robots[0]
        fingers.append(
            self.env.sim.data.qpos[robot._ref_gripper_joint_pos_indexes["right"]][0]
        )

    try:
        with pytest.MonkeyPatch.context() as patch:
            patch.setattr(RobosuiteSimulation, "step", recordingStep)
            simulator.simulate(scene, maxSteps=round(5 / timestep), timestep=timestep)
    finally:
        simulator.destroy()
    # The Panda's fingers are about 0.04 open and 0 closed; they start at 0.021.
    assert max(fingers) > 0.035
    assert fingers[-1] < 0.005


def test_gripper_command_lasts_one_step():
    simulation = simulate(
        """
        model scenic.simulators.robosuite.model
        behavior GripOnce():
            take CloseGripperAction()
            while True:
                wait
        new Table
        ego = new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg, with behavior GripOnce
        """,
        maxSteps=20,
    )
    # Like a robosuite action of 0, no command holds the gripper; one close
    # command moves the Panda gripper by its speed, 0.2.
    robot = simulation.env.robots[0]
    assert robot.gripper["right"].current_action == pytest.approx([-0.2, 0.2])


# A robot facing 0 deg has its base frame turned 90 deg from the world frame,
# so these catch a move computed in the wrong frame.
@pytest.mark.parametrize(
    "position, facing", [("(-0.56, 0, 0)", "-90 deg"), ("(0, -0.56, 0)", "0 deg")]
)
def test_move_end_effector_to_reaches_world_point(position, facing):
    simulation = simulate(
        f"""
        model scenic.simulators.robosuite.model
        behavior Reach():
            do MoveEndEffectorTo((0.05, 0.1, 0.95))
            terminate simulation
        new Table
        ego = new Robot at robotPositionFor({position}, {facing}), facing {facing}, with behavior Reach
        record final endEffectorPosition(ego) as reached
        """,
        maxSteps=100,
    )
    assert simulation.result.terminationType == TerminationType.terminatedByBehavior
    assert tuple(simulation.result.records["reached"]) == pytest.approx(
        (0.05, 0.1, 0.95), abs=0.001
    )


def test_arm_argument_moves_only_that_arm_and_gripper():
    simulation = simulate(
        """
        model scenic.simulators.robosuite.model
        behavior RaiseLeft():
            while True:
                take MoveEndEffectorAction((0, 0, 1), arm="left"), CloseGripperAction("left")
        new Table
        ego = new Robot at robotPositionFor((-0.66, 0, 0), -90 deg, "Baxter"), facing -90 deg,
            with robosuiteName "Baxter",
            with behavior RaiseLeft
        record initial endEffectorPosition(ego, "left") as leftStart
        record final endEffectorPosition(ego, "left") as leftEnd
        record initial endEffectorPosition(ego, "right") as rightStart
        record final endEffectorPosition(ego, "right") as rightEnd
        """,
        maxSteps=10,
    )
    records = simulation.result.records
    assert records["leftEnd"].z - records["leftStart"].z > 0.05
    assert (records["rightEnd"] - records["rightStart"]).norm() < 0.01
    grippers = simulation.env.robots[0].gripper
    assert grippers["left"].current_action == pytest.approx([1, -1])  # closed
    assert grippers["right"].current_action == pytest.approx([0, 0])


@pytest.mark.parametrize(
    "robot, action",
    [
        ("Panda", 'CloseGripperAction(arm="left")'),  # it has only a right arm
        ("Baxter", "CloseGripperAction()"),  # which arm?
    ],
)
def test_action_without_a_definite_arm_is_rejected(robot, action):
    with pytest.raises(InvalidScenarioError):
        simulate(
            f"""
            model scenic.simulators.robosuite.model
            behavior Grip():
                take {action}
            new Table
            ego = new Robot at robotPositionFor((-0.66, 0, 0), -90 deg, "{robot}"),
                facing -90 deg, with robosuiteName "{robot}", with behavior Grip
            """,
            maxSteps=2,
        )


def test_move_end_effector_to_accepts_numpy_target():
    simulation = simulate(
        """
        model scenic.simulators.robosuite.model
        import numpy as np
        behavior Reach():
            do MoveEndEffectorTo(np.array([0.05, 0.1, 0.95]))
            terminate simulation
        new Table
        ego = new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg, with behavior Reach
        record final endEffectorPosition(ego) as reached
        """,
        maxSteps=100,
    )
    assert tuple(simulation.result.records["reached"]) == pytest.approx(
        (0.05, 0.1, 0.95), abs=0.001
    )


@pytest.mark.parametrize(
    "arguments, message",
    [("tolerance=0", "tolerance must be positive"), ('arm="left"', "no arm 'left'")],
)
def test_move_end_effector_to_rejects_bad_arguments(arguments, message):
    with pytest.raises(ValueError, match=message):
        simulate(
            f"""
            model scenic.simulators.robosuite.model
            behavior Reach():
                do MoveEndEffectorTo((0.05, 0.1, 0.95), {arguments})
            new Table
            ego = new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg, with behavior Reach
            """,
            maxSteps=5,
        )


def test_move_end_effector_to_resumes_after_interrupt_moves_arm():
    simulation = simulate(
        """
        model scenic.simulators.robosuite.model
        behavior Reach():
            try:
                do MoveEndEffectorTo((0.1, 0, 0.85))
            interrupt when simulation().currentTime == 15:
                do MoveEndEffectorTo((-0.1, 0, 1.1))
            terminate simulation
        new Table
        ego = new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg, with behavior Reach
        record final endEffectorPosition(ego) as reached
        """,
        maxSteps=200,
    )
    assert tuple(simulation.result.records["reached"]) == pytest.approx(
        (0.1, 0, 0.85), abs=0.001
    )


def test_move_end_effector_to_unreachable_point_times_out():
    with pytest.raises(ManipulatorTimeout):
        simulate(
            """
            model scenic.simulators.robosuite.model
            behavior Reach():
                do MoveEndEffectorTo((2, 0, 0.9))
            new Table
            ego = new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg, with behavior Reach
            """,
            maxSteps=200,
        )


def test_tabletop_example_objects_stand_where_placed():
    simulation = simulateExample("tabletop.scenic", maxSteps=40)
    records = simulation.result.records
    for placed, (resting, height) in zip(records["placed"], records["resting"]):
        # Upright on the table top, at z = 0.8, where Scenic put it.
        assert resting.z - height / 2 == pytest.approx(0.8, abs=2e-3)
        assert (resting.x, resting.y) == pytest.approx((placed.x, placed.y), abs=3e-3)
        assert max(abs(resting.x), abs(resting.y)) < 0.4
    assert simulation.env.robots[0].name == records["robot"]
    # `facing toward ego` turns the cereal's front (+y) to the robot.
    turn = records["cerealTurn"]
    assert math.remainder(turn, 2 * math.pi) == pytest.approx(0, abs=0.02)


def test_tabletop_example_samples_several_robot_types():
    path = os.path.join(EXAMPLES, "robosuite", "tabletop.scenic")
    scenario = scenic.scenarioFromFile(path, params={"render": False})
    robots = {
        scenario.generate(maxIterations=100)[0].egoObject.robosuiteName for _ in range(20)
    }
    # Seven equally likely types: 20 draws give fewer than three under once in 10^9.
    assert len(robots) >= 3


# The task examples compose the primitives the way a scenario would: grasp
# each cube at its center from 10 cm above, as a person would script it.


def test_pick_up_example_completes_lift():
    simulation = simulateExample("pick_up.scenic", maxSteps=200)
    # Ended by `terminate when` on Lift's success: the cube 4 cm up.
    assert simulation.result.terminationType == TerminationType.scenarioComplete
    assert simulation.result.records["lifted"] > 0.04


def test_pick_and_place_example_completes_stack():
    simulation = simulateExample("pick_and_place.scenic", maxSteps=400)
    assert simulation.result.terminationType == TerminationType.terminatedByBehavior
    # Stack's success (examples/robosuite/stack.scenic): cubeA (4 cm) resting
    # on cubeB (5 cm), its center within 2.5 cm of cubeB's horizontally.
    offset = simulation.result.records["offset"]
    assert offset.z == pytest.approx(0.045, abs=0.005)
    assert (offset.x, offset.y) == pytest.approx((0, 0), abs=0.025)


def test_bimanual_example_brings_each_hand_over_its_cube():
    simulation = simulateExample("bimanual.scenic", maxSteps=200)
    assert simulation.result.terminationType == TerminationType.terminatedByBehavior
    records = simulation.result.records
    # Each hand 10 cm above its cube, the left one after the right has moved.
    # A hand coasts up to about 1 mm past its target after the move returns,
    # and the idle left one can sink 1.5 mm while the right moves.
    assert tuple(records["leftOffset"]) == pytest.approx((0, 0, 0.1), abs=0.005)
    assert tuple(records["rightOffset"]) == pytest.approx((0, 0, 0.1), abs=0.005)


def test_place_example_sets_cube_down_at_overridden_spot():
    simulation = simulateExample(
        "place.scenic", maxSteps=400, params={"placeX": 0.08, "placeY": -0.12}
    )
    assert simulation is not None, "a temporal requirement rejected the simulation"
    assert simulation.result.terminationType == TerminationType.terminatedByBehavior
    placed = simulation.result.records["placed"]
    # Flat on the table top (z = 0.8): the 4 cm cube's center 2 cm up.
    assert placed.z == pytest.approx(0.82, abs=0.002)
    assert (placed.x, placed.y) == pytest.approx((0.08, -0.12), abs=0.01)


def test_two_robots_example_both_lift_without_meeting():
    simulation = simulateExample("two_robots.scenic", maxSteps=200)
    assert simulation is not None, "the KeepApart monitor rejected the simulation"
    assert simulation.result.terminationType == TerminationType.scenarioComplete
    assert all(lifted > 0.04 for lifted in simulation.result.records["lifted"])


# Dexterous hands: the PandaDex robots' Inspire hands. Their finger joints
# start at 0 (straight); closed on nothing, the mean bend stops near 0.88.
# With no command the fingers relax open, so the hand must hold its last one.
_HANDS = [
    ("PandaDexRH", "(-0.66, 0, 0)", "right", 0.8),
    # A one-armed robot, so its arm is "right" though its hand is a left one.
    ("PandaDexLH", "(-0.66, 0, 0)", "right", 0.8),
]


@pytest.mark.parametrize("robot, place, arm, closed", _HANDS)
@pytest.mark.parametrize("then", ["wait", "open"])
def test_dexterous_hand_holds_its_last_command(robot, place, arm, closed, then):
    then = f'do OpenGripper(arm="{arm}")' if then == "open" else "wait"
    low, high = (closed, 1.6) if then == "wait" else (0, 0.1)
    simulation = simulate(
        f"""
        model scenic.simulators.robosuite.model
        behavior Grip():
            do CloseGripper(arm="{arm}")
            {then}
            for _ in range(20):
                wait
            terminate simulation
        def fingers(robot):  # mean bend, leaving out the thumb's rotation
            return robot.sim.data.qpos[robot._ref_gripper_joint_pos_indexes["{arm}"][1:]].mean()
        new Table
        ego = new Robot at robotPositionFor({place}, -90 deg, "{robot}"), facing -90 deg,
            with robosuiteName "{robot}", with behavior Grip
        record final fingers(ego.robosuiteObject) as fingers
        """,
        maxSteps=300,
    )
    assert simulation.result.terminationType == TerminationType.terminatedByBehavior
    assert low < simulation.result.records["fingers"] < high


def test_two_robots_both_reach_their_points():
    simulation = simulate(
        """
        model scenic.simulators.robosuite.model
        behavior Reach(target):
            do MoveEndEffectorTo(target)
        new Table
        ego = new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg,
            with behavior Reach((-0.2, 0.1, 1.0))
        other = new Robot at robotPositionFor((0.56, 0, 0), 90 deg), facing 90 deg,
            with behavior Reach((0.2, -0.1, 1.0))
        record final endEffectorPosition(ego) as ego
        record final endEffectorPosition(other) as other
        """,
        maxSteps=150,
    )
    records = simulation.result.records
    assert tuple(records["ego"]) == pytest.approx((-0.2, 0.1, 1.0), abs=0.002)
    assert tuple(records["other"]) == pytest.approx((0.2, -0.1, 1.0), abs=0.002)


def test_print_joints_prints_arm_joints_while_robot_moves(capsys):
    simulate(
        """
        model scenic.simulators.robosuite.model
        from scenic.simulators.robosuite.behaviors import *
        behavior Forward():
            while True:
                take MoveEndEffectorAction((1, 0, 0))
        new Table
        ego = new Robot at robotPositionFor((-0.56, 0, 0), -90 deg), facing -90 deg, with behavior Forward
        require monitor PrintJoints(ego)
        """,
        maxSteps=15,
    )
    lines = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    pandaStartPose = [  # robosuite's Panda init_qpos
        0,
        math.pi / 16,
        0,
        -math.pi / 2 - math.pi / 3,
        0,
        math.pi - 0.2,
        math.pi / 4,
    ]
    assert lines[0] == pytest.approx(pandaStartPose, abs=1e-3)
    assert lines[-1] != pytest.approx(lines[0], abs=1e-3)
