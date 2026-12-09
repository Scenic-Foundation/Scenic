"""Conversions between Scenic and robosuite coordinates.

Scenic's world frame is robosuite's: origin on the floor, +z up, metres.
"""

import copy
import itertools
import math

import numpy as np

from scenic.core.vectors import Orientation, Vector


def scenicToRobosuitePosition(pos: Vector) -> np.ndarray:
    return np.array([pos.x, pos.y, pos.z])


def robosuiteToScenicPosition(pos: np.ndarray) -> Vector:
    return Vector(*pos)


def scenicToRobosuiteQuaternion(orientation: Orientation) -> np.ndarray:
    """Scenic quaternions are (x, y, z, w); MuJoCo's are (w, x, y, z)."""
    x, y, z, w = orientation.q
    return np.array([w, x, y, z])


def robosuiteToScenicOrientation(quat: np.ndarray) -> Orientation:
    w, x, y, z = quat
    return Orientation.fromQuaternion([x, y, z, w])


def scenicToRobosuiteRobotYaw(yaw: float) -> float:
    """Robosuite robots face their local +x; Scenic objects face their local +y."""
    return yaw + math.pi / 2


def collisionBox(mujocoObject) -> tuple[np.ndarray, np.ndarray]:
    """The (size, center) of a robosuite object's collision geoms' bounding box,
    in the frame of its root body.

    Scenic's box for an object is this box; robosuite places the root body,
    so the center is the offset between the two.
    """
    import mujoco
    from robosuite.models.arenas import EmptyArena
    from robosuite.models.tasks import ManipulationTask

    mujocoObject = copy.deepcopy(mujocoObject)
    task = ManipulationTask(
        mujoco_arena=EmptyArena(), mujoco_robots=[], mujoco_objects=[mujocoObject]
    )
    model = task.get_model(mode="mujoco")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    root = model.body(mujocoObject.root_body).id
    points = []
    for geom in range(model.ngeom):
        body = model.geom_bodyid[geom]
        while body not in (0, root):
            body = model.body_parentid[body]
        if body != root or not (model.geom_contype[geom] or model.geom_conaffinity[geom]):
            continue  # another object's geom, or a visual-only geom
        rotation = data.geom_xmat[geom].reshape(3, 3)
        if model.geom_type[geom] == mujoco.mjtGeom.mjGEOM_MESH:
            mesh = model.geom_dataid[geom]
            start = model.mesh_vertadr[mesh]
            local = model.mesh_vert[start : start + model.mesh_vertnum[mesh]]
        else:
            center, half = model.geom_aabb[geom][:3], model.geom_aabb[geom][3:]
            local = [
                center + np.array(signs) * half
                for signs in itertools.product((-1, 1), repeat=3)
            ]
        points.extend(data.geom_xpos[geom] + np.asarray(local) @ rotation.T)

    points = (np.array(points) - data.xpos[root]) @ data.xmat[root].reshape(3, 3)
    low, high = points.min(axis=0), points.max(axis=0)
    return high - low, (high + low) / 2
