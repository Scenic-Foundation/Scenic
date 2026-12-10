"""Scenic shapes for robosuite robots: their exact collision geometry.

A robot's mesh, for each gripper, is built by `robot_meshes` on first use
(a few seconds) and cached in ``~/.cache/scenic/robosuite``, as Isaac caches
its converted assets. The meshes have 9,000 to 41,000 faces, so checking a
robot against a nearby object costs more than checking two boxes.
"""

from __future__ import annotations

import bz2
import functools
import hashlib
import importlib.metadata
import os
from pathlib import Path

import trimesh

from scenic.core.distributions import distributionFunction
from scenic.core.shapes import MeshShape
from scenic.core.vectors import Vector


def _cachePath(robotName: str, gripper: str) -> Path:
    """Where a robot's built mesh is cached. The key changes with robosuite,
    MuJoCo and the builder, so upgrading any of them rebuilds the meshes."""
    # Package metadata, so a cache hit doesn't import robosuite or MuJoCo.
    robosuite = importlib.metadata.version("robosuite")
    mujoco = importlib.metadata.version("mujoco")
    builder = (Path(__file__).parent / "robot_meshes.py").read_bytes()
    digest = hashlib.sha1(builder).hexdigest()[:12]
    key = f"robosuite-{robosuite}_mujoco-{mujoco}_{digest}"
    folder = Path.home() / ".cache" / "scenic" / "robosuite" / key
    return folder / f"{robotName}-{gripper}.obj.bz2"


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


@functools.cache
def _robotMesh(robotName: str, gripper: str) -> trimesh.Trimesh:
    reason = _unsupportedReason(robotName, gripper)
    if reason:
        raise ValueError(reason)
    path = _cachePath(robotName, gripper)
    if not path.is_file():
        # Building needs robosuite; a cached mesh doesn't.
        from scenic.simulators.robosuite.meshes.robot_meshes import (
            buildRobotMesh,
            supportedRobots,
        )

        if robotName not in supportedRobots():
            raise ValueError(f"{robotName!r} is not a robot the interface supports")
        mesh = buildRobotMesh(robotName, gripper)
        path.parent.mkdir(parents=True, exist_ok=True)
        # Written aside and renamed, so a parallel run never reads half a file.
        partial = path.with_name(f"{path.name}.{os.getpid()}.partial")
        with bz2.open(partial, "wt") as file:
            file.write(trimesh.exchange.obj.export_obj(mesh, digits=8))
        os.replace(partial, path)
    # Always read from the cache, so the first run gets the same mesh as later ones.
    with bz2.open(path, "rt") as file:
        return trimesh.load(file, file_type="obj", force="mesh", process=False)


@functools.cache
def _robotShape(robotName: str, gripper: str) -> MeshShape:
    return MeshShape(_robotMesh(robotName, gripper))


@distributionFunction(valueType=MeshShape)
def robotShape(robotName: str, gripper: str = "default") -> MeshShape:
    """A robot's shape, which `MeshShape` centers on its bounding box."""
    return _robotShape(robotName, gripper)


@distributionFunction(valueType=Vector)
def centerToRobosuiteBase(robotName: str, gripper: str = "default") -> Vector:
    """From the center of a robot's shape to its robosuite base point, in the
    robot's Scenic frame."""
    low, high = _robotMesh(robotName, gripper).bounds
    return Vector(*(-(low + high) / 2))
