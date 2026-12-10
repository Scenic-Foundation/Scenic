"""Build exact collision meshes for robosuite robots (see `robot_shapes`).

A robot's mesh is the union of the convex hulls of its MuJoCo collision geoms
(MuJoCo collides mesh geoms as their hulls), at its start pose, shrunk by
``SHRINK`` so that robosuite's own flush placements (Lift's Panda pedestal
against the table) don't count as overlaps. Meshes are in the robot's Scenic
frame (+y forward), with robosuite's base point (what ``set_base_xpos``
places) at the origin.
"""

from __future__ import annotations

import mujoco
import numpy as np
from robosuite.environments.manipulation.manipulation_env import ManipulationEnv
from robosuite.models.arenas import EmptyArena
from robosuite.models.tasks import ManipulationTask
from robosuite.robots import ROBOT_CLASS_MAPPING
from scipy.optimize import linprog
from scipy.spatial import ConvexHull, HalfspaceIntersection
import trimesh

from scenic.simulators.robosuite.meshes.robot_shapes import _unsupportedReason

SHRINK = 0.001  # metres
# No point of a geom's hull ends up further than this from the shrunk hull.
MAX_RETRACTION = 0.002  # metres
_CIRCLE_SEGMENTS = 32


class _RobotOnlyEnv(ManipulationEnv):
    """A robosuite env holding one robot and nothing else."""

    def _load_model(self) -> None:
        super()._load_model()
        self.model = ManipulationTask(
            mujoco_arena=EmptyArena(),
            mujoco_robots=[robot.robot_model for robot in self.robots],
        )

    def reward(self, action=None) -> float:
        return 0.0


def supportedRobots() -> list[str]:
    return sorted(
        name for name in ROBOT_CLASS_MAPPING if not _unsupportedReason(name, "default")
    )


def _sphere(radius: float) -> np.ndarray:
    """Vertices of the coarsest icosphere (at most 3 subdivisions) containing
    the sphere within 0.1 mm; more points make a tiny sphere's hull degenerate."""
    for subdivisions in range(4):
        sphere = trimesh.creation.icosphere(subdivisions=subdivisions)
        inner = np.abs((sphere.face_normals * sphere.triangles_center).sum(1)).min()
        if radius * (1 / inner - 1) <= 1e-4:
            break
    return sphere.vertices / inner * radius


def _geomPoints(model, data, geom: int) -> np.ndarray:
    """World-frame points whose hull contains a collision geom."""
    kind, size = model.geom_type[geom], model.geom_size[geom]
    if kind == mujoco.mjtGeom.mjGEOM_MESH:
        mesh = model.geom_dataid[geom]
        start = model.mesh_vertadr[mesh]
        local = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
    elif kind == mujoco.mjtGeom.mjGEOM_BOX:
        corners = [(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
        local = np.array(corners) * size
    elif kind == mujoco.mjtGeom.mjGEOM_SPHERE:
        local = _sphere(size[0])
    elif kind == mujoco.mjtGeom.mjGEOM_ELLIPSOID:
        local = _sphere(1) * size  # a unit sphere always gets 3 subdivisions
    elif kind == mujoco.mjtGeom.mjGEOM_CAPSULE:
        ball = _sphere(size[0])
        local = np.vstack([ball + (0, 0, size[1]), ball - (0, 0, size[1])])
    elif kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
        angles = np.linspace(0, 2 * np.pi, _CIRCLE_SEGMENTS, endpoint=False)
        radius = size[0] / np.cos(np.pi / _CIRCLE_SEGMENTS)  # polygon contains circle
        ring = np.c_[radius * np.cos(angles), radius * np.sin(angles), 0 * angles]
        local = np.vstack([ring + (0, 0, size[1]), ring - (0, 0, size[1])])
    else:
        raise ValueError(f"no hull for MuJoCo geom type {kind}")
    return local @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]


def _distinct(points: np.ndarray) -> np.ndarray:
    """Points merged to 0.01 mm: closer ones make degenerate hulls."""
    return np.unique(np.round(points, 5), axis=0)


def _shrunkHull(points: np.ndarray) -> trimesh.Trimesh:
    """The convex hull of ``points`` with every face moved ``SHRINK`` inward.

    Moving faces in pulls a sharp corner in further, so a piece with a corner
    sharp enough to retract more than ``MAX_RETRACTION`` shrinks less. A piece
    thinner than ``2 * SHRINK`` shrinks by a quarter of its thickness instead,
    so it doesn't vanish.
    """
    # C: facets within 0.01 mm of coplanar are merged, or their moved planes
    # meet in near-copies of corners that make a degenerate hull.
    hull = ConvexHull(_distinct(points), qhull_options="Qt C0.00001")
    normals, offsets = hull.equations[:, :3], hull.equations[:, 3]  # n.x + c <= 0
    # Chebyshev center: the deepest point, at depth r, maximizing r.
    deepest = linprog(
        c=[0, 0, 0, -1],
        A_ub=np.c_[normals, np.ones(len(normals))],
        b_ub=-offsets,
        bounds=[(None, None)] * 3 + [(0, None)],
    )
    center, depth = deepest.x[:3], deepest.x[3]
    vertices = hull.points[hull.vertices]

    def shrunk(shrink):
        corners = HalfspaceIntersection(hull.equations + [0, 0, 0, shrink], center)
        # Several faces meeting at a corner give near-copies of it.
        return trimesh.convex.convex_hull(_distinct(corners.intersections))

    def retraction(mesh):
        """How far the hull's furthest point is from ``mesh``: the most at
        one of the hull's corners."""
        _, distances, _ = trimesh.proximity.closest_point(mesh, vertices)
        return distances.max()

    shrink = min(SHRINK, depth / 2)
    mesh = shrunk(shrink)
    if retraction(mesh) > MAX_RETRACTION:
        # Retraction grows with the shrink, so bisect for the largest that fits.
        low, high = 0.0, shrink
        while high - low > 1e-6:
            middle = (low + high) / 2
            if retraction(shrunk(middle)) <= MAX_RETRACTION:
                low = middle
            else:
                high = middle
        mesh = shrunk(low)
    return mesh


def _collisionGeoms(model, rootBody: int) -> list[int]:
    def inRobot(body):
        while body:
            if body == rootBody:
                return True
            body = model.body_parentid[body]
        return False

    return [
        geom
        for geom in range(model.ngeom)
        if (model.geom_contype[geom] or model.geom_conaffinity[geom])
        and inRobot(model.geom_bodyid[geom])
    ]


def buildRobotMesh(robotName: str, gripper: str = "default") -> trimesh.Trimesh:
    """Build a robot's shape from robosuite (a few seconds)."""
    env = _RobotOnlyEnv(
        robots=[robotName],
        gripper_types=[gripper],
        has_renderer=False,
        has_offscreen_renderer=False,
        use_camera_obs=False,
    )
    try:
        env.reset()
        start = env.sim.data.qpos.copy()
        env.reset()
        # The shape is of the start pose, so it must be the same every episode.
        assert np.array_equal(
            start, env.sim.data.qpos
        ), "robosuite randomized the start pose"
        robotModel = env.robots[0].robot_model
        model, data = env.sim.model._model, env.sim.data._data
        root = model.body(robotModel.root_body).id
        # Robosuite's base point. The robot is unturned, so the root body's
        # frame is the world's.
        assert np.allclose(data.xmat[root], np.eye(3).ravel()), "robot is turned"
        base = data.xpos[root] + robotModel.bottom_offset
        # Robosuite robots face +x; Scenic objects face +y.
        toScenic = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        hulls = [
            _shrunkHull((_geomPoints(model, data, geom) - base) @ toScenic.T)
            for geom in _collisionGeoms(model, root)
        ]
    finally:
        env.close()
    return trimesh.boolean.union(hulls, engine="manifold")
