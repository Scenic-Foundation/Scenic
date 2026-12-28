"""Which METS-R road a car driven by CARLA is on, and which roads can be given back.

Ported from METSR2 (``metsr/routing_utils.py``, ``metsr/bridge_utils.py``), except that the
road under a car is looked up on METS-R's own lanes, with METSRSim's `LaneMap`. CARLA's roads
start and end at different places, so they cannot tell which METS-R road a car is on.
"""


def connector_roads(lane_map):
    """Find the roads at both ends of each METS-R connector."""
    return {  # Connector ID -> (road leading in, road leading out)
        lane.segment: (lane.source_road, lane.target_road)  # Same for all its paths
        for lane in lane_map.lanes  # Roads and connectors
        if lane.in_intersection  # Only connectors
    }


def getBubbleSegments(connectors, controlled):
    """Get the METS-R roads and connectors in the bubble, and the roads leading into it.

    Args:
        connectors: Ends of METS-R's connectors, from `connector_roads`.
        controlled: Roads given to the co-simulator.
    """
    segments = set(controlled)
    for connector, (source, target) in connectors.items():
        if source in controlled or target in controlled:  # So METS-R gave it up too
            segments.update((connector, source))
    return sorted(segments)


def is_road_leading_into_connector(connectors, segment, road):
    """Whether a road is the one leading into the METS-R connector a car is on, as METSR2.

    A car driven by CARLA does not follow METS-R's lanes exactly, so just after entering a
    connector it can still be over the road before it. That is not a new road for the car.

    Args:
        connectors: Ends of METS-R's connectors, from `connector_roads`.
        segment: Road or connector METS-R has the car on, or `None`.
        road: METS-R road under the car, from `LaneMap.laneAt`.
    """
    return segment in connectors and connectors[segment][0] == road  # Its source road


def metsr_lane_under(lane_map, connectors, front, heading, segment):
    """Find the METS-R lane under the front of a car driven by CARLA.

    Args:
        lane_map: The `LaneMap` of METS-R's map.
        connectors: Ends of METS-R's connectors, from `connector_roads`.
        front: Middle of the car's front, which METS-R uses as its position.
        heading: Scenic heading of the car.
        segment: Road or connector METS-R has the car on, or `None`.

    Returns:
        The `METSRLane`, which can be a path through an intersection, or `None` if the car is
        far from METS-R's lanes or just entering `segment`.
    """
    lane = lane_map.laneAt(front, heading)  # METS-R's own lane there, if any
    if lane is None:  # Far from its lanes
        return None  # METS-R keeps the segment it has
    if is_road_leading_into_connector(connectors, segment, lane.segment):
        return None  # Keep the connector METS-R has, as METSR2
    return lane  # The lane METS-R itself has at this position


def is_cosimulated(lane, controlled):
    """Whether METS-R treats a lane as co-simulated.

    It does if the lane's road, or a road at either end of its connector, has been given to
    the co-simulator.

    Args:
        lane: The `METSRLane`.
        controlled: Roads given to the co-simulator.
    """
    return lane.source_road in controlled or lane.target_road in controlled  # Either end


def pose_lane(lane, controlled, is_ego):
    """Choose the lane whose segment to send with the pose of a car driven by CARLA.

    METS-R never works out the road of such a car itself, so it must be told of every change.

    Args:
        lane: METS-R lane under the car, from `metsr_lane_under`, or `None`.
        controlled: Roads given to the co-simulator.
        is_ego: Whether the car is the ego, which is never handed back.

    Returns:
        A co-simulated lane to record the car on, a lane of one of METS-R's roads to hand an
        NPC back on, or `None` for METS-R to keep the segment it has on record.
    """
    if lane is None:  # Nothing to tell METS-R
        return None  # It keeps its record
    if is_cosimulated(lane, controlled):  # Inside the region
        return lane  # METS-R records the car there, and CARLA keeps driving it
    if is_ego or lane.in_intersection:  # Never handed back, or not on a road yet
        return None  # CARLA keeps driving the car, and METS-R keeps its record
    return lane  # An NPC on one of METS-R's roads: hands it back


def getBoundaryCars(ids, vehicle_ids, carla_cars):
    """Select the cars METS-R drives in or near the bubble.

    Args:
        ids: METS-R IDs of the cars there, from `query_boundary_vehicle` for the cars to
            show in CARLA as obstacles, or `query_on_road_vehicles`.
        vehicle_ids: METS-R ID of each car.
        carla_cars: Cars driven by CARLA, which must not be given a second actor.
    """
    ids = set(ids)  # Each car once, even if METS-R repeats it
    return [car for car, i in vehicle_ids.items() if i in ids and car not in carla_cars]


def getRestingHeight(half_height, box_center):
    """Get how far above the road a CARLA actor's origin is when its wheels touch it.

    Args:
        half_height: Half the height of the actor's bounding box.
        box_center: Height of the center of the box above the actor's origin.
    """
    return half_height - box_center  # How far the bottom of the box is below the origin


def releasable_roads(leaving, segments, connectors):
    """Select the roads leaving the bubble which no car driven by CARLA is on.

    As METSR2's `releasable_old_roads`: a road is kept while a car driven by CARLA is on it,
    or on a connector touching it. If METS-R has no segment for one of those cars, every road
    is kept, since releasing its road would let METS-R drive it too.

    Args:
        leaving: METS-R roads no longer in the bubble.
        segments: Road or connector METS-R has each car driven by CARLA on.
        connectors: Ends of METS-R's connectors, from `connector_roads`.
    """
    if None in segments.values():  # A car without a segment, as METSR2
        return []  # Keep every road this step
    held = set(segments.values())  # Roads and connectors with a car on them
    for segment in segments.values():  # Connectors keep both of their roads
        held.update(connectors.get(segment, ()))  # Nothing for ordinary roads
    return [road for road in leaving if road not in held]  # Roads free to give back
