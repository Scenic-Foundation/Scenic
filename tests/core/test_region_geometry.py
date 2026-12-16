import pytest
import trimesh

from scenic.core.regions import CircularRegion, MeshSurfaceRegion
from scenic.core.vectors import Vector


def test_circular_region_distance_uses_the_circle_height():
    circle = CircularRegion(Vector(0, 0, 5), 1)
    # A point below the circle is a full 5 m away, not the in-plane shortcut.
    assert circle.distanceTo(Vector(0, 0, 0)) == pytest.approx(5)

    flat = CircularRegion(Vector(0, 0, 0), 1)
    assert flat.distanceTo(Vector(3, 0, 0)) == pytest.approx(2)
    assert flat.distanceTo(Vector(0, 0, 0)) == pytest.approx(0)


def test_mesh_project_vector_returns_the_closest_hit():
    lower = trimesh.creation.box((1, 1, 1))
    upper = trimesh.creation.box(
        (1, 1, 1), transform=trimesh.transformations.translation_matrix((0, 0, 4))
    )
    mesh = trimesh.util.concatenate([lower, upper])
    region = MeshSurfaceRegion(mesh, centerMesh=False)

    hit = region.projectVector(Vector(0, 0, 1), (0, 0, 1))

    assert hit is not None
    assert tuple(hit) == pytest.approx((0, 0, 0.5))
