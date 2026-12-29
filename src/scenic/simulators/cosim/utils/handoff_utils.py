"""Which METS-R road a car driven by CARLA is on, and which roads can be given back.

The road under a car is looked up on METS-R's own lanes, with `LaneMap`. CARLA's roads
start and end at different places, so they cannot tell which METS-R road a car is on.

In these functions, ``connectors`` are the ends of METS-R's connectors, from
`connector_roads`, and ``controlled`` are the METS-R roads given to the co-simulator.
"""

from collections.abc import Collection

from scenic.core.object_types import Object
from scenic.core.vectors import Vector
from scenic.simulators.metsr.utils import LaneMap, METSRLane


def connector_roads(lane_map: LaneMap) -> dict[str, tuple[str, str]]:
    """Get the roads leading into and out of each METS-R connector."""
    return {
        lane.segment: (lane.source_road, lane.target_road)
        for lane in lane_map.lanes
        if lane.in_intersection
    }


def getBubbleSegments(
    connectors: dict[str, tuple[str, str]], controlled: Collection[str]
) -> list[str]:
    """Get the METS-R segments in the bubble, and the roads leading into it."""
    segments = set(controlled)
    for connector, (source, target) in connectors.items():
        if source in controlled or target in controlled:
            segments.update((connector, source))
    return sorted(segments)


def is_road_leading_into_connector(
    connectors: dict[str, tuple[str, str]], segment: str | None, road: str
) -> bool:
    """Whether a road is the one leading into the segment, if that is a connector."""
    return segment in connectors and connectors[segment][0] == road


def metsr_lane_under(
    lane_map: LaneMap,
    connectors: dict[str, tuple[str, str]],
    front: Vector,
    heading: float,
    segment: str | None,
) -> METSRLane | None:
    """Find the METS-R lane under the front of a car driven by CARLA.

    Args:
        lane_map: The `LaneMap` of METS-R's map.
        connectors: See above.
        front: Middle of the car's front, which METS-R uses as its position.
        heading: Scenic heading of the car.
        segment: Road or connector METS-R has the car on, if any.

    Returns:
        The lane, or `None` if METS-R should keep the segment it has: the car is far from
        its lanes, or just entering the connector.
    """
    lane = lane_map.laneAt(front, heading)
    if lane is None:
        return None
    # CARLA's cars don't follow METS-R's lanes exactly, so just after entering a connector
    # they can still be over the road before it.
    if is_road_leading_into_connector(connectors, segment, lane.segment):
        return None
    return lane


def is_cosimulated(lane: METSRLane, controlled: Collection[str]) -> bool:
    """Whether METS-R treats a lane as co-simulated.

    It does if the lane's road, or a road at either end of its connector, is controlled.
    """
    return lane.source_road in controlled or lane.target_road in controlled


def pose_lane(
    lane: METSRLane | None, controlled: Collection[str], is_ego: bool
) -> METSRLane | None:
    """Choose the lane whose segment to send with the pose of a car driven by CARLA.

    METS-R never works out the road of such a car itself, so it must be told of changes.

    Args:
        lane: METS-R lane under the car, from `metsr_lane_under`.
        controlled: See above.
        is_ego: Whether the car is the ego, which is never handed back.

    Returns:
        A co-simulated lane to record the car on, a lane of one of METS-R's roads to hand
        an NPC back on, or `None` for METS-R to keep the segment it has on record.
    """
    if lane is None:
        return None
    if is_cosimulated(lane, controlled):
        return lane
    # Cars can only be handed back on a road, not on a connector.
    if is_ego or lane.in_intersection:
        return None
    return lane


def getBoundaryCars(
    ids: list[int], vehicle_ids: dict[Object, int], carla_cars: set[Object]
) -> list[Object]:
    """Select the cars with the given METS-R IDs which CARLA does not drive.

    Args:
        ids: METS-R IDs, which may be repeated.
        vehicle_ids: METS-R ID of each car.
        carla_cars: Cars driven by CARLA.
    """
    ids = set(ids)
    return [car for car, i in vehicle_ids.items() if i in ids and car not in carla_cars]


def getRestingHeight(half_height: float, box_center: float) -> float:
    """Get how far above the road a CARLA actor's origin is when its wheels touch it.

    Args:
        half_height: Half the height of the actor's bounding box.
        box_center: Height of the center of the box above the actor's origin.
    """
    return half_height - box_center


def releasable_roads(
    leaving: tuple[str, ...],
    segments: dict[Object, str | None],
    connectors: dict[str, tuple[str, str]],
) -> list[str]:
    """Select the roads leaving the bubble which can be given back to METS-R.

    A road is kept while a car driven by CARLA is on it, or on a connector touching it.

    Args:
        leaving: METS-R roads no longer in the bubble.
        segments: Road or connector METS-R has each car driven by CARLA on.
        connectors: See above.
    """
    # A car without a segment could be on any road, and METS-R would drive it too.
    if None in segments.values():
        return []
    held = set(segments.values())
    for segment in segments.values():
        held.update(connectors.get(segment, ()))
    return [road for road in leaving if road not in held]
