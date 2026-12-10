import importlib.metadata
import math
import textwrap

import numpy as np
import pytest

pytest.importorskip("robosuite")
import mujoco
import robosuite

import scenic
from scenic.core.errors import InvalidScenarioError
from scenic.core.regions import BoxRegion
from scenic.core.vectors import Vector
from scenic.simulators.robosuite.meshes import robot_meshes
from scenic.simulators.robosuite.meshes.robot_meshes import (
    MAX_RETRACTION,
    buildRobotMesh,
    supportedRobots,
)
from scenic.simulators.robosuite.meshes.robot_shapes import _robotMesh, _unsupportedReason
from scenic.simulators.robosuite.simulator import RobosuiteSimulation

ROBOTS = supportedRobots()
# Every gripper the interface accepts but the Panda's own (PandaGripper), on a
# Panda, and one on a two-armed robot. Their shapes are built on first use.
OTHER_GRIPPERS = [
    ("Panda", gripper)
    for gripper in robosuite.ALL_GRIPPERS
    if gripper not in (None, "PandaGripper") and not _unsupportedReason("Panda", gripper)
] + [("Baxter", "Robotiq85Gripper")]


def compile(code):
    return scenic.scenarioFromString(
        "model scenic.simulators.robosuite.model\n" + textwrap.dedent(code),
        params={"render": False},
    )


def atSetup(monkeypatch, code, measure):
    """Run ``measure(simulation)`` right after setup, with robots at their
    start pose, and return its result."""
    results = []
    setup = RobosuiteSimulation.setup

    def measuringSetup(self):
        setup(self)
        results.append(measure(self))

    monkeypatch.setattr(RobosuiteSimulation, "setup", measuringSetup)
    scenario = compile(code)
    scene, _ = scenario.generate(maxIterations=1)
    simulator = scenario.getSimulator()
    try:
        simulator.simulate(scene, maxSteps=1)
    finally:
        simulator.destroy()
    return results[0]


def basePoint(simulation):
    """Where robosuite put the first robot's base point, and its yaw."""
    robot = simulation.env.robots[0]
    model, data = simulation.env.sim.model._model, simulation.env.sim.data._data
    root = model.body(robot.robot_model.root_body).id
    rotation = data.xmat[root].reshape(3, 3)
    return data.xpos[root] + robot.robot_model.bottom_offset, math.atan2(
        rotation[1, 0], rotation[0, 0]
    )


@pytest.fixture
def emptyCache(monkeypatch, tmp_path):
    """A mesh cache in an empty home directory, with nothing loaded in memory."""
    monkeypatch.setenv("HOME", str(tmp_path))
    _robotMesh.cache_clear()
    yield tmp_path / ".cache" / "scenic" / "robosuite"
    _robotMesh.cache_clear()


def noBuilds(monkeypatch):
    def fail(*args):
        raise AssertionError("built a mesh instead of reading the cache")

    monkeypatch.setattr(robot_meshes, "buildRobotMesh", fail)


def test_built_mesh_is_cached_and_reused(monkeypatch, emptyCache):
    first = _robotMesh("Panda", "Robotiq85Gripper")
    (cached,) = emptyCache.glob("*/Panda-Robotiq85Gripper.obj.bz2")
    built = buildRobotMesh("Panda", "Robotiq85Gripper")
    assert first.is_volume
    # The cache keeps 8 significant digits.
    assert first.bounds == pytest.approx(built.bounds, abs=1e-6)
    assert first.volume == pytest.approx(built.volume, rel=1e-6)

    _robotMesh.cache_clear()
    noBuilds(monkeypatch)
    assert np.array_equal(
        _robotMesh("Panda", "Robotiq85Gripper").vertices, first.vertices
    )


def test_robosuite_upgrade_rebuilds_cached_mesh(monkeypatch, emptyCache):
    _robotMesh("Panda", "default")
    _robotMesh.cache_clear()
    installed = importlib.metadata.version
    monkeypatch.setattr(
        importlib.metadata,
        "version",
        lambda name: "99.0" if name == "robosuite" else installed(name),
    )
    noBuilds(monkeypatch)
    with pytest.raises(AssertionError, match="built a mesh"):
        _robotMesh("Panda", "default")


# robotPositionFor is how scenarios place a robot by its robosuite base.
@pytest.mark.parametrize(
    "robot, gripper",
    [
        ("Panda", "default"),
        ("SpotWithArmFloating", "default"),
        ("Tiago", "default"),
        ("Panda", "Robotiq140Gripper"),  # its bounding box is wider than the Panda's
    ],
)
def test_robot_position_for_puts_robosuite_base_there(monkeypatch, robot, gripper):
    base, yaw = atSetup(
        monkeypatch,
        f"""
        new Table
        new Robot at robotPositionFor((-1.5, 0.3, 0), 30 deg, "{robot}", "{gripper}"),
            facing 30 deg, with robosuiteName "{robot}", with gripper "{gripper}"
        """,
        basePoint,
    )
    assert tuple(base) == pytest.approx((-1.5, 0.3, 0), abs=1e-6)
    assert yaw == pytest.approx(math.radians(30 + 90))  # robosuite robots face +x


def contactDistances(simulation):
    """For a table moved toward the robot: the distance at which it starts to
    touch the robot by MuJoCo (exact) and by Scenic (the shape), and MuJoCo's
    signed distance between them where Scenic first sees a touch. The table
    comes level from the robot's front, back and sides with its top at 0.8 m
    (the pedestals) and 1.1 m (the arms), and from above over the robot."""
    model, data = simulation.env.sim.model._model, simulation.env.sim.data._data
    tableBody = model.body("table").id
    collides = lambda g: model.geom_contype[g] or model.geom_conaffinity[g]
    (tableGeom,) = [
        g for g in range(model.ngeom) if model.geom_bodyid[g] == tableBody and collides(g)
    ]
    robotGeoms = [
        g
        for g in range(model.ngeom)
        if collides(g) and model.geom_bodyid[g] not in (0, tableBody)  # 0: floor
    ]
    size = 2 * model.geom_size[tableGeom]
    ego = simulation.scene.egoObject
    shape = ego.occupiedSpace
    base, yaw = basePoint(simulation)
    tableStart = model.body_pos[tableBody].copy()

    def mujocoDistance(position):
        """Negative where they overlap, by how far they'd have to move apart."""
        model.body_pos[tableBody] = position - model.geom_pos[tableGeom]
        mujoco.mj_kinematics(model, data)
        return min(
            mujoco.mj_geomDistance(model, data, g, tableGeom, 0.05, None)
            for g in robotGeoms
        )

    def mujocoHits(position):
        return mujocoDistance(position) <= 0

    def scenicHits(position):
        return shape.intersects(BoxRegion(position=Vector(*position), dimensions=size))

    def contact(hits, start, direction):
        """The table center's distance from ``start`` along ``direction`` at
        which the table stops touching the robot."""
        near, far = 0.0, 2.5
        if not hits(start):
            return None  # the robot fits under the table
        while far - near > 5e-5:
            middle = (near + far) / 2
            touching = hits(start + middle * direction)
            near, far = (middle, far) if touching else (near, middle)
        return far

    probes = []
    for top in (0.8, 1.1):
        for turn in (0, 90, 180, 270):
            angle = yaw + math.radians(turn)
            start = np.array([base[0], base[1], top - size[2] / 2])
            probes.append(
                ((top, turn), start, np.array([math.cos(angle), math.sin(angle), 0]))
            )
    center = np.array([ego.position.x, ego.position.y, base[2]])
    probes.append((("above", 0), center, np.array([0, 0, 1])))
    results = []
    for label, start, d in probes:
        exact = contact(mujocoHits, start, d)
        scenicContact = contact(scenicHits, start, d)
        depth = (
            None
            if scenicContact is None
            else mujocoDistance(start + (scenicContact - 1e-4) * d)
        )
        results.append((label, exact, scenicContact, depth))
    model.body_pos[tableBody] = tableStart
    mujoco.mj_kinematics(model, data)
    return results


# The shape is the geoms' hulls shrunk 1 mm, so that robosuite's own flush
# layouts fit, and never more than MAX_RETRACTION at a sharp corner. So where
# Scenic first sees the table touch, the table overlaps MuJoCo's geometry by
# at most MAX_RETRACTION; Scenic never sees a touch before MuJoCo does. (Sliding
# over a gently sloped part, the table can travel several mm further.)
@pytest.mark.parametrize(
    "robot, gripper", [(robot, "default") for robot in ROBOTS] + OTHER_GRIPPERS
)
def test_shape_touches_table_where_mujoco_geometry_does(monkeypatch, robot, gripper):
    distances = atSetup(
        monkeypatch,
        f"""
        new Table at (3, 3, 0.775)
        ego = new Robot at robotPositionFor((0, 0, 0), 30 deg, "{robot}", "{gripper}"),
            facing 30 deg, with robosuiteName "{robot}", with gripper "{gripper}"
        """,
        contactDistances,
    )
    for probe, exact, shape, depth in distances:
        assert (exact is None) == (shape is None), probe
        if exact is not None:
            assert shape <= exact + 1e-4, probe  # 1e-4: both bisections' steps
            assert depth >= -MAX_RETRACTION - 1e-4, probe


def test_spot_inside_the_table_is_rejected():
    with pytest.raises(InvalidScenarioError, match="intersects"):
        compile(
            """
            new Table
            new Robot at robotPositionFor((-0.8, 0, 0), -90 deg, "SpotWithArmFloating"),
                facing -90 deg, with robosuiteName "SpotWithArmFloating"
            """
        )


def test_unknown_robot_is_rejected():
    with pytest.raises(ValueError, match="'NoSuchRobot' is not a robot"):
        compile('new Table\nnew Robot with robosuiteName "NoSuchRobot"')
