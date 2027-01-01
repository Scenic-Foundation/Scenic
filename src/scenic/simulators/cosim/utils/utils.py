import math
import os
import xml.etree.ElementTree as ET

import carla
import numpy as np

from scenic.core.object_types import Object


def point_to_segment_distance(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    """Get the distance from (px, py) to the segment (ax, ay)-(bx, by)."""
    dx, dy = bx - ax, by - ay
    seg_sq = dx * dx + dy * dy
    if seg_sq == 0.0:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / seg_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def polyline_distance(
    point: tuple[float, float], polyline: list[tuple[float, float]]
) -> float:
    """Get the distance from a point to a polyline, infinite if it has no points."""
    px, py = point
    if not polyline:
        return math.inf
    if len(polyline) == 1:
        return math.hypot(px - polyline[0][0], py - polyline[0][1])
    return min(
        point_to_segment_distance(px, py, ax, ay, bx, by)
        for (ax, ay), (bx, by) in zip(polyline, polyline[1:])
    )


def circle_aabb_intersects(
    cx: float, cy: float, radius: float, bounds: tuple[float, float, float, float]
) -> bool:
    """Whether a circle touches a box, given as (xmin, ymin, xmax, ymax)."""
    xmin, ymin, xmax, ymax = bounds
    dx = max(xmin - cx, 0.0, cx - xmax)
    dy = max(ymin - cy, 0.0, cy - ymax)
    return dx * dx + dy * dy <= radius * radius


def get_metsr_rotation(carla_yaw: float) -> float:
    """Convert a CARLA yaw to a METS-R bearing, both in degrees."""
    carla_yaw = carla_yaw % 360
    return (carla_yaw + 90) % 360


def get_carla_light_state(light: carla.TrafficLight) -> dict:
    """Query CARLA for the phase durations and current state of a traffic light."""
    light_state_dict = {
        "green_time": light.get_green_time(),
        "red_time": light.get_red_time(),
        "yellow_time": light.get_yellow_time(),
        "state": light.get_state(),
    }

    return light_state_dict


def disable_carla_autopilot(obj: Object, tm: carla.TrafficManager) -> bool | None:
    """Turn off CARLA's autopilot for a car, returning whether the car has an actor."""
    if hasattr(obj, "carlaActor"):
        if obj.carlaActor != None:
            obj.carlaActor.set_autopilot(False, tm.get_port())
            return True
    else:
        return False
