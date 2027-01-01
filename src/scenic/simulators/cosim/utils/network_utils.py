"""METS-R network metadata and Scenic-to-METS-R road mappings for co-simulation."""

from collections.abc import Mapping
from dataclasses import dataclass, field
from os import PathLike
from types import MappingProxyType
import xml.etree.ElementTree as ET

import carla

from scenic.core.object_types import Object
from scenic.domains.driving.roads import Lane, LinearElement, Road
from scenic.simulators.carla.utils.utils import scenicToCarlaLocation
from scenic.simulators.cosim.utils.global_route_planner import GlobalRoutePlanner
from scenic.simulators.metsr.client import METSRClient, METSRError
from scenic.simulators.metsr.utils import LaneMap


@dataclass(frozen=True)
class NetworkMetadata:
    """Immutable mappings between Scenic, SUMO and METS-R IDs, shared between runs.

    Scenic lanes have keys of the form ``{road}_{lane}``, as in OpenDRIVE.
    """

    #: SUMO lanes of each Scenic lane.
    lane_mapping: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    #: METS-R's lane index of each SUMO lane.
    lane_indices: Mapping[str, int] | None = field(default_factory=dict)
    #: Pairs of SUMO lanes (incoming, outgoing) which each junction lane connects.
    internal_lane_connections: Mapping[str, tuple[tuple[str, str], ...]] = field(
        default_factory=dict
    )
    #: The same for each junction edge.
    internal_edge_connections: Mapping[str, tuple[tuple[str, str], ...]] = field(
        default_factory=dict
    )
    #: SUMO lanes of each signal link, whose key is ``{traffic light}_{link}``.
    signal_mapping: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    #: Scenic lanes of each SUMO lane.
    carla_keys_by_lane: Mapping[str, frozenset[str]] = field(init=False)
    #: METS-R roads of each Scenic road.
    roads_by_scenic: Mapping[str, frozenset[str]] = field(init=False)
    #: Scenic roads of each METS-R road.
    scenic_roads_by_native: Mapping[str, tuple[str, ...]] = field(init=False)

    def __post_init__(self) -> None:
        # Copy nested inputs so callers cannot mutate metadata shared by runs. The
        # dataclass is frozen, so attributes have to be set through object.
        for name in ("lane_mapping", "signal_mapping"):
            object.__setattr__(
                self,
                name,
                MappingProxyType(
                    {key: tuple(values) for key, values in getattr(self, name).items()}
                ),
            )
        for name in (
            "internal_lane_connections",
            "internal_edge_connections",
        ):
            object.__setattr__(
                self,
                name,
                MappingProxyType(
                    {
                        key: tuple(tuple(pair) for pair in values)
                        for key, values in getattr(self, name).items()
                    }
                ),
            )
        if self.lane_indices is not None:
            object.__setattr__(
                self,
                "lane_indices",
                MappingProxyType(dict(self.lane_indices)),
            )
        forward, reverse = build_road_mappings(self.lane_mapping)
        object.__setattr__(
            self,
            "roads_by_scenic",
            MappingProxyType({key: frozenset(values) for key, values in forward.items()}),
        )
        object.__setattr__(
            self,
            "scenic_roads_by_native",
            MappingProxyType({key: tuple(values) for key, values in reverse.items()}),
        )
        lane_keys = {}
        for carla_key, native_lanes in self.lane_mapping.items():
            for lane in native_lanes:
                lane_keys.setdefault(str(lane), set()).add(str(carla_key))
        object.__setattr__(
            self,
            "carla_keys_by_lane",
            MappingProxyType(
                {key: frozenset(values) for key, values in lane_keys.items()}
            ),
        )

    def __reduce__(self) -> tuple:
        # Mapping proxies cannot be pickled, so rebuild from the source mappings.
        return type(self), (
            dict(self.lane_mapping),
            (None if self.lane_indices is None else dict(self.lane_indices)),
            dict(self.internal_lane_connections),
            dict(self.internal_edge_connections),
            dict(self.signal_mapping),
        )


def load_network_metadata(xml_path: str | PathLike) -> NetworkMetadata:
    """Read the metadata of the SUMO network which METS-R is using.

    METS-R's lane indices differ from SUMO's: they count only driving lanes.
    """
    root = ET.parse(xml_path).getroot()
    lane_mapping = {}
    lane_indices = {}
    internal_lane_connections = {}
    internal_edge_connections = {}
    signal_mapping = {}
    lane_by_road_and_index = {}
    internal_edge_by_lane = {}

    for edge in root.iterfind("edge"):
        road_id = edge.get("id")
        lanes = edge.findall("lane")
        for lane in lanes:
            lane_id = lane.get("id")
            for param in lane.findall("param"):
                if param.get("key") == "origId":
                    for original_id in param.get("value", "").split():
                        lane_mapping.setdefault(original_id, []).append(lane_id)
            if road_id and road_id.startswith(":") and lane_id:
                internal_edge_by_lane[lane_id] = road_id

        # Only driving lanes of ordinary roads get a METS-R index.
        edge_type = (edge.get("type") or "").lower()
        if (edge.get("function") or "").lower() == "internal" or not any(
            marker in edge_type for marker in ("highway", "driving")
        ):
            continue
        driving_lanes = []
        for lane in lanes:
            lane_type = lane.get("type")
            if lane_type is not None and lane_type.lower() != "driving":
                continue
            lane_id = lane.get("id")
            if not lane_id:
                continue
            try:
                suffix = int(lane_id.rsplit("_", 1)[1])
            except (IndexError, ValueError):
                continue
            driving_lanes.append((suffix, lane_id))
        for lane_index, (_, lane_id) in enumerate(sorted(driving_lanes)):
            lane_indices[lane_id] = lane_index

        if road_id and not road_id.startswith(":"):
            for lane in lanes:
                lane_id, raw_index = lane.get("id"), lane.get("index")
                if lane_id in lane_indices and raw_index is not None:
                    lane_by_road_and_index[road_id, raw_index] = lane_id

    for connection in root.iterfind("connection"):
        source, target, via = (
            connection.get("from"),
            connection.get("to"),
            connection.get("via"),
        )
        # Keep only connections between two ordinary roads through a junction lane.
        if (
            not source
            or not target
            or not via
            or source.startswith(":")
            or target.startswith(":")
        ):
            continue
        source_lane = lane_by_road_and_index.get((source, connection.get("fromLane")))
        target_lane = lane_by_road_and_index.get((target, connection.get("toLane")))
        if source_lane is None or target_lane is None:
            continue
        pair = source_lane, target_lane
        via_pairs = internal_lane_connections.setdefault(via, [])
        if pair not in via_pairs:
            via_pairs.append(pair)
        internal_edge = internal_edge_by_lane.get(via)
        if internal_edge is not None:
            edge_pairs = internal_edge_connections.setdefault(internal_edge, [])
            if pair not in edge_pairs:
                edge_pairs.append(pair)

    for signal in root.findall(".//tlLogic"):
        for param in signal.findall("param"):
            key = param.get("key", "")
            if key.startswith("linkSignalID:"):
                signal_key = f"{signal.get('id')}_{key.split(':')[1]}"
                signal_mapping[signal_key] = param.get("value", "").split()
    return NetworkMetadata(
        lane_mapping=lane_mapping,
        lane_indices=lane_indices,
        internal_lane_connections=internal_lane_connections,
        internal_edge_connections=internal_edge_connections,
        signal_mapping=signal_mapping,
    )


def build_road_mappings(
    lane_mapping: Mapping[str, tuple[str, ...]],
) -> tuple[dict[str, set[str]], dict[str, list[str]]]:
    """Get the METS-R roads of each Scenic road, and the reverse."""
    roads_by_scenic = {}
    scenic_roads_by_native = {}
    for scenic_lane, native_lanes in lane_mapping.items():
        # Remove the lane from the ID, for example "43_-1" -> "43".
        scenic_road = scenic_lane.rsplit("_", 1)[0]
        mapped_roads = roads_by_scenic.setdefault(scenic_road, set())
        for native_lane in native_lanes:
            native_road = native_lane.rsplit("_", 1)[0]
            if native_road not in mapped_roads:
                mapped_roads.add(native_road)
                scenic_roads_by_native.setdefault(native_road, []).append(scenic_road)
    return roads_by_scenic, scenic_roads_by_native


def map_scenic_to_metsr_road(metadata: NetworkMetadata, road: Road) -> frozenset[str]:
    """Get the METS-R roads of a Scenic road, if any: SUMO can lack roads in junctions."""
    road_id = str(road.id)
    mapped = metadata.roads_by_scenic.get(road_id)
    if mapped is None and road in road.network.connectingRoads:
        return frozenset()
    assert mapped is not None, f"Error identifying associated ID for {road_id}"
    return mapped


def map_scenic_to_metsr_lanes(metadata: NetworkMetadata, lane: Lane) -> set[str] | None:
    """Get the METS-R roads of a Scenic lane, if it has any."""
    lanes = metadata.lane_mapping.get(f"{lane.road.id}_{lane.id}")
    if lanes is None:
        return None
    return {lane_id.rsplit("_", 1)[0] for lane_id in lanes}


def generate_metsr_trajectory(
    metadata: NetworkMetadata, trajectory: list[Lane]
) -> list[str]:
    """Convert a sequence of Scenic lanes to the METS-R roads to follow."""
    roads = []
    for lane in trajectory:
        mapped = map_scenic_to_metsr_lanes(metadata, lane)
        if mapped:
            if len(mapped) > 1:
                print(f"What do you even do in this case: {mapped} ")
            roads.append(mapped.pop())
        else:
            print(
                f"Skipped non existing mapping for laneSection: {lane.road.id}_{lane.id}"
            )
    # METS-R finds the way through intersections, and rejects routes which include them.
    # Their IDs start with ":" in SUMO.
    return [road for road in roads if not road.startswith(":")]


def getMetsrRoad(
    lane_map: LaneMap, element: LinearElement | int, role: str
) -> str | None:
    """Get the METS-R road of a car's origin or destination, or `None` for -1 (any road).

    The role, "origin" or "destination", is for error messages.
    """
    if isinstance(element, LinearElement):
        road = lane_map.roadOf(element)
        if road not in lane_map.roads:
            raise METSRError(f"METS-R's map has no road for {role} {element}")
        return road
    if element == -1:
        return None
    raise METSRError(f"a background car's {role} must be a road, a lane or -1")


def getRemainingLanes(obj: Object) -> list[Lane]:
    """Get the lanes of a car's trajectory from the one it is on, or all if on none."""
    lanes = obj.trajectory
    start = next(
        (i for i, lane in enumerate(lanes) if lane.containsPoint(obj.position)),
        0,
    )
    return lanes[start:]


def getCarlaPath(
    client: METSRClient, planner: GlobalRoutePlanner, obj: Object
) -> list[carla.Location]:
    """Get the path for CARLA's autopilot to follow with a car.

    Returns:
        The end of each remaining lane of the car's trajectory if it has one; otherwise
        the path from `generate_carla_trajectory`.
    """
    if obj.trajectory:
        return [
            scenicToCarlaLocation(lane.centerline[-1]) for lane in getRemainingLanes(obj)
        ]
    return generate_carla_trajectory(client, planner, route=obj.route, obj=obj)


def generate_carla_trajectory(
    client: METSRClient, planner: GlobalRoutePlanner, route: list[str], obj: Object
) -> list[carla.Location]:
    """Plan a path on CARLA's map from a car to the end of its METS-R route.

    Queries METS-R for the position of the end. Only the last road of the route is used.
    """
    end = route[-1]
    (record,) = client.query_centerline([end], 0)
    target_end = record["centerline"][-1]

    # CARLA's y axis points the opposite way.
    target_start = carla.Location(obj.position.x, -obj.position.y, 0)
    target_end = carla.Location(target_end[0], -target_end[1], 0)

    waypoints = [wp for wp, _ in planner.trace_route(target_start, target_end)]
    # Only the end of each road: with points inside junctions, or several on a road,
    # CARLA's autopilot can take the wrong exit of a junction.
    ends = [
        wp
        for wp, following in zip(waypoints, waypoints[1:] + [None])
        if not wp.is_junction
        and (
            following is None or following.is_junction or following.road_id != wp.road_id
        )
    ]
    # A path entirely inside a junction has no such point: keep all of its points.
    return [wp.transform.location for wp in ends or waypoints]


def repair_mapping(
    metadata: NetworkMetadata,
    road_ids: list[str],
    bubble_road_ids: tuple[str, ...],
    scenic_roads_by_id: Mapping[str, Road],
) -> list[Road]:
    """Get the Scenic roads missing from a bubble which are part of its METS-R roads.

    Args:
        metadata: The metadata of METS-R's map.
        road_ids: Scenic roads in the bubble.
        bubble_road_ids: METS-R roads in the bubble.
        scenic_roads_by_id: Every road of the Scenic network.
    """
    repaired = []
    for road_id in bubble_road_ids:
        connected = metadata.scenic_roads_by_native.get(road_id, ())
        if len(connected) > 1:
            repaired.extend(
                scenic_roads_by_id[scenic_id]
                for scenic_id in connected
                if scenic_id not in road_ids and scenic_id in scenic_roads_by_id
            )
    return repaired
