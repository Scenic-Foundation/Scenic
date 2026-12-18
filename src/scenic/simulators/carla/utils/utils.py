import math
import warnings

import carla
import scipy

from scenic.core.geometry import normalizeAngle
from scenic.core.object_types import Object
from scenic.core.simulators import SimulationCreationError
from scenic.core.vectors import Orientation, Vector, _getEulerAngles
from scenic.simulators.carla.blueprints import oldBlueprintNames


def _snapToGround(world, location, blueprint):
    """Mutates @location to have the same z-coordinate as the nearest waypoint in @world."""
    waypoint = world.get_map().get_waypoint(location)
    # patch to avoid the spawn error issue with vehicles and walkers.
    z_offset = 0
    if blueprint is not None and ("vehicle" in blueprint or "walker" in blueprint):
        z_offset = 0.5

    location.z = waypoint.transform.location.z + z_offset
    return location


def scenicToCarlaVector3D(x, y, z=0.0):
    # NOTE: Used for velocity, acceleration; superclass of carla.Location
    z = 0.0 if z is None else z
    return carla.Vector3D(x, -y, z)


def scenicToCarlaLocation(pos, world=None, blueprint=None, snapToGround=False):
    if snapToGround:
        assert world is not None
        return _snapToGround(world, carla.Location(pos.x, -pos.y, pos.z), blueprint)
    return carla.Location(pos.x, -pos.y, pos.z)


def scenicToCarlaRotation(orientation):
    # CARLA uses intrinsic yaw, pitch, roll rotations (in that order), like Scenic,
    # but with yaw being left-handed and with zero yaw being East.
    yaw, pitch, roll = _getEulerAngles(orientation.r, "ZXY", degrees=True)
    yaw = -yaw - 90
    return carla.Rotation(pitch=pitch, yaw=yaw, roll=roll)


def carlaToScenicPosition(loc):
    return Vector(loc.x, -loc.y, loc.z)


def carlaToScenicElevation(loc):
    return loc.z


def carlaToScenicOrientation(rot):
    angles = (-rot.yaw - 90, rot.pitch, rot.roll)
    r = scipy.spatial.transform.Rotation.from_euler(
        seq="ZXY", angles=angles, degrees=True
    )
    return Orientation(r)


def carlaToScenicHeading(rot):
    return normalizeAngle(-math.radians(rot.yaw + 90))


def carlaToScenicAngularSpeed(vel):
    return math.hypot(math.radians(vel.x), -math.radians(vel.y), math.radians(vel.y))


def carlaToScenicAngularVel(vel):
    return Vector(math.radians(vel.x), -math.radians(vel.y), math.radians(vel.y))


_scenicToCarlaMap = {
    "red": carla.TrafficLightState.Red,
    "green": carla.TrafficLightState.Green,
    "yellow": carla.TrafficLightState.Yellow,
    "off": carla.TrafficLightState.Off,
    "unknown": carla.TrafficLightState.Unknown,
}


def scenicToCarlaTrafficLightStatus(status):
    return _scenicToCarlaMap.get(status, None)


def carlaToScenicTrafficLightStatus(status):
    return str(status).lower()


def getBlueprint(library: carla.BlueprintLibrary, obj: Object) -> carla.ActorBlueprint:
    """Get the CARLA blueprint of an object, with its color.

    Args:
        library: The blueprints CARLA has.
        obj: The object. If CARLA only has an older version of its blueprint, its
            ``blueprint`` is changed to that one.
    """
    try:
        blueprint = library.find(obj.blueprint)
    except IndexError as e:
        found = False
        if obj.blueprint in oldBlueprintNames:
            for oldName in oldBlueprintNames[obj.blueprint]:
                try:
                    blueprint = library.find(oldName)
                    found = True
                    warnings.warn(
                        f"CARLA blueprint {obj.blueprint} not found; "
                        f"using older version {oldName}"
                    )
                    obj.blueprint = oldName
                    break
                except IndexError:
                    continue
        if not found:
            raise SimulationCreationError(
                f"Unable to find blueprint {obj.blueprint}" f" for object {obj}"
            ) from e
    if blueprint.has_attribute("color") and obj.color is not None:
        c = obj.color
        c_str = f"{int(c.r*255)},{int(c.g*255)},{int(c.b*255)}"
        blueprint.set_attribute("color", c_str)
    return blueprint
