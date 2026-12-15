"""Which METS-R road a car driven by CARLA is on, and which roads can be given back.

Ported from METSR2 (``metsr/routing_utils.py``, ``metsr/bridge_utils.py``), using METSRSim's
`LaneMap` for METS-R's lanes instead of querying their centerlines again.
"""

import carla
import shapely.geometry

# A car further than this from CARLA's nearest driving lane is not handed back. (Meters)
CARLA_OWNED_PROJECTION_TOLERANCE = 4.25  # As METSR2 (metsr/routing_utils.py:18)


def lanes_by_index(lane_map):
    """Index METS-R's lanes by road or connector and lane index."""
    return {
        (lane.segment, lane.index): lane for lane in lane_map.lanes
    }  # Every lane once


def connector_roads(lane_map):
    """Find the roads at both ends of each METS-R connector."""
    return {  # Connector ID -> (road leading in, road leading out)
        lane.segment: (lane.source_road, lane.target_road)  # Same for all its paths
        for lane in lane_map.lanes  # Roads and connectors
        if lane.in_intersection  # Only connectors
    }


def query_carla_road_from_location(carla_map, location):
    """Ask CARLA for the driving lane nearest a location, as METSR2.

    Args:
        carla_map: CARLA's map.
        location: CARLA location of a car.

    Returns:
        CARLA's waypoint on that lane, which names its road and lane, or `None` if the
        location is in a junction or further than `CARLA_OWNED_PROJECTION_TOLERANCE` from it.
    """
    # TODO: the 4.25 m tolerance is METSR2's constant and awaits a decision.
    waypoint = carla_map.get_waypoint(  # CARLA's nearest driving lane, as METSR2
        location, project_to_road=True, lane_type=carla.LaneType.Driving
    )
    if waypoint is None or waypoint.is_junction:  # No lane, or not on an ordinary road
        return None  # As METSR2
    if waypoint.transform.location.distance(location) > CARLA_OWNED_PROJECTION_TOLERANCE:
        return None  # Too far from the lane to trust it, as METSR2
    return waypoint  # Its road_id and lane_id name the CARLA lane


def query_metsr_road_from_carla(metadata, lanes, waypoint, location):
    """Translate a CARLA lane into the METS-R road it corresponds to at a location, as METSR2.

    Looks up the SUMO lanes of the CARLA lane in the lane mapping. Where SUMO split the CARLA
    road into several roads, picks the one whose METS-R lane is nearest the location.

    Args:
        metadata: The `NetworkMetadata` of METS-R's map.
        lanes: METS-R's lanes, from `lanes_by_index`.
        waypoint: CARLA's waypoint, from `query_carla_road_from_location`.
        location: CARLA location of the car.

    Returns:
        The ID of the METS-R road, or `None` if METS-R has no ordinary road for the lane.
    """
    key = f"{waypoint.road_id}_{waypoint.lane_id}"  # Scenic lane key of the waypoint
    candidates = []  # (METS-R road, lane index) of each mapped SUMO lane
    for sumo_lane in metadata.lane_mapping.get(key, ()):  # SUMO lanes of this lane
        index = metadata.lane_indices.get(sumo_lane)  # METS-R's index, if it has the lane
        road = sumo_lane.rpartition("_")[0]  # SUMO lane IDs are "{road}_{lane}"
        if index is not None and not road.startswith(":"):  # Ordinary roads, as METSR2
            candidates.append((road, index))  # A road the car may be on
    if not candidates:  # Nothing METS-R has
        return None  # As METSR2
    if len(candidates) == 1:  # Unambiguous
        return candidates[0][0]  # Its only road
    # A long CARLA road split by SUMO: pick the nearest METS-R lane, as METSR2
    point = shapely.geometry.Point(location.x, -location.y)  # In METS-R's coordinates
    nearest = min(  # Distance to the whole lane, not only its start
        (
            lanes[candidate] for candidate in candidates if candidate in lanes
        ),  # Known lanes
        key=lambda lane: lane.centerline.distance(point),  # Nearest centerline
        default=None,  # If METS-R reported none of them
    )
    return None if nearest is None else nearest.segment  # The road of the nearest lane


def is_road_leading_into_connector(connectors, segment, road):
    """Whether a road is the one leading into the METS-R connector a car is on, as METSR2.

    CARLA and SUMO start junctions at slightly different places, so a car just entering a
    connector can still be over the road before it. That road is not a new road for the car.

    Args:
        connectors: Ends of METS-R's connectors, from `connector_roads`.
        segment: Road or connector METS-R has the car on, or `None`.
        road: METS-R road under the car, from `query_metsr_road_from_carla`.
    """
    return segment in connectors and connectors[segment][0] == road  # Its source road


def metsr_road_under(
    carla_map, metadata, lanes, connectors, location, segment
):  # Road lookup, in one call
    """Find the METS-R road under a car driven by CARLA, as METSR2.

    Args:
        carla_map: CARLA's map.
        metadata: The `NetworkMetadata` of METS-R's map.
        lanes: METS-R's lanes, from `lanes_by_index`.
        connectors: Ends of METS-R's connectors, from `connector_roads`.
        location: CARLA location of the car.
        segment: Road or connector METS-R has the car on, or `None`.

    Returns:
        The ID of the METS-R road, or `None` if that is unclear: in a junction, far from
        CARLA's lanes, on a lane METS-R has no road for, or just entering `segment`.
    """
    waypoint = query_carla_road_from_location(
        carla_map, location
    )  # CARLA's lane, if clear
    if waypoint is None:  # In a junction, or far from a CARLA lane
        return None  # Unclear, as METSR2
    road = query_metsr_road_from_carla(
        metadata, lanes, waypoint, location
    )  # Through the lane mapping
    if is_road_leading_into_connector(
        connectors, segment, road
    ):  # Just entered a junction
        return None  # Keep the connector METS-R has
    return road  # A METS-R road, or None if it has none


def pose_segment(
    road, segment, controlled, leaving, is_ego
):  # The segment choice, without the simulation
    """Choose the segment to send with the pose of a car driven by CARLA, as METSR2.

    Args:
        road: METS-R road under the car, from `metsr_road_under`, or `None`.
        segment: Road or connector METS-R has the car on, or `None`.
        controlled: Roads given to the co-simulator.
        leaving: Roads leaving the bubble this step.
        is_ego: Whether the car is the ego, which is never handed back.

    Returns:
        A new road staying in the bubble for the ego, a METS-R road to hand an NPC back on,
        or `None` for METS-R to keep the segment it has on record.
    """
    if is_ego:  # The ego is never handed back
        stays = (
            road in controlled and road not in leaving
        )  # Still co-simulated after this step
        return road if stays and road != segment else None  # Only a new road
    if road is not None and road not in controlled:  # Left the region
        return road  # A METS-R road: hands it back, as METSR2
    return None  # Inside the region, or unclear: METS-R keeps its record, as METSR2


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
