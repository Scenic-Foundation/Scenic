"""METS-R network metadata and Scenic-to-METS-R road mappings for co-simulation."""  # Ported from METSR2's metsr/network_utils.py

from collections.abc import Mapping  # Read-only mapping type for the metadata fields
from dataclasses import dataclass, field  # Frozen container for the metadata
from types import MappingProxyType  # Read-only views, so runs cannot change shared data
import xml.etree.ElementTree as ET  # Parser for METS-R's SUMO XML map

import carla

from scenic.core.object_types import Object
from scenic.domains.driving.roads import Lane, LinearElement
from scenic.simulators.carla.utils.utils import scenicToCarlaLocation
from scenic.simulators.cosim.utils.global_route_planner import GlobalRoutePlanner
from scenic.simulators.metsr.client import METSRClient, METSRError
from scenic.simulators.metsr.utils import LaneMap


@dataclass(frozen=True)  # Shared by every simulation of one simulator, so immutable
class NetworkMetadata:
    """Copied, immutable mappings and derived indexes shared between runs."""

    lane_mapping: Mapping[str, tuple[str, ...]] = field(
        default_factory=dict
    )  # Scenic lane key -> SUMO lanes
    lane_indices: Mapping[str, int] | None = field(
        default_factory=dict
    )  # SUMO lane -> METS-R lane index
    internal_lane_connections: Mapping[str, tuple[tuple[str, str], ...]] = (
        field(  # Junction lane ->
            default_factory=dict  # (incoming lane, outgoing lane) pairs
        )
    )
    internal_edge_connections: Mapping[str, tuple[tuple[str, str], ...]] = (
        field(  # Junction edge ->
            default_factory=dict  # (incoming lane, outgoing lane) pairs
        )
    )
    signal_mapping: Mapping[str, tuple[str, ...]] = field(
        default_factory=dict
    )  # Signal link -> SUMO lanes
    carla_keys_by_lane: Mapping[str, frozenset[str]] = field(
        init=False
    )  # SUMO lane -> Scenic lane keys
    roads_by_scenic: Mapping[str, frozenset[str]] = field(
        init=False
    )  # Scenic road -> METS-R roads
    scenic_roads_by_native: Mapping[str, tuple[str, ...]] = field(
        init=False
    )  # METS-R road -> Scenic roads

    def __post_init__(self):
        # Copy nested inputs so callers cannot mutate metadata shared by runs.
        for name in ("lane_mapping", "signal_mapping"):  # Mappings of ID lists
            object.__setattr__(  # Frozen dataclass, so set through object
                self,  # On this metadata
                name,  # The field being copied
                MappingProxyType(  # As a read-only view
                    {
                        key: tuple(values) for key, values in getattr(self, name).items()
                    }  # Lists become tuples
                ),
            )
        for name in (
            "internal_lane_connections",
            "internal_edge_connections",
        ):  # Mappings of pairs
            object.__setattr__(  # Frozen dataclass, so set through object
                self,  # On this metadata
                name,  # The field being copied
                MappingProxyType(  # As a read-only view
                    {
                        key: tuple(
                            tuple(pair) for pair in values
                        )  # Each pair becomes a tuple
                        for key, values in getattr(self, name).items()  # For every entry
                    }
                ),
            )
        if self.lane_indices is not None:  # None marks metadata without lane indices
            object.__setattr__(  # Frozen dataclass, so set through object
                self,
                "lane_indices",
                MappingProxyType(dict(self.lane_indices)),  # Read-only copy
            )
        forward, reverse = build_road_mappings(
            self.lane_mapping
        )  # Road mappings both ways
        object.__setattr__(  # Frozen dataclass, so set through object
            self,  # On this metadata
            "roads_by_scenic",  # Scenic road -> METS-R roads
            MappingProxyType(
                {key: frozenset(values) for key, values in forward.items()}
            ),  # Read-only
        )
        object.__setattr__(  # Frozen dataclass, so set through object
            self,  # On this metadata
            "scenic_roads_by_native",  # METS-R road -> Scenic roads
            MappingProxyType(
                {key: tuple(values) for key, values in reverse.items()}
            ),  # Read-only
        )
        lane_keys = {}  # SUMO lane -> Scenic lane keys, being built
        for carla_key, native_lanes in self.lane_mapping.items():  # Each Scenic lane key
            for lane in native_lanes:  # Each SUMO lane it maps to
                lane_keys.setdefault(str(lane), set()).add(
                    str(carla_key)
                )  # Record the reverse link
        object.__setattr__(  # Frozen dataclass, so set through object
            self,  # On this metadata
            "carla_keys_by_lane",  # SUMO lane -> Scenic lane keys
            MappingProxyType(  # As a read-only view
                {
                    key: frozenset(values) for key, values in lane_keys.items()
                }  # Sets become frozensets
            ),
        )

    def __reduce__(self):
        # Mapping proxies are immutable but cannot be pickled directly. Rebuild
        # from source mappings so deserialization also recreates derived indexes.
        return type(self), (  # Recreate through the constructor
            dict(self.lane_mapping),  # From the lane mapping
            (
                None if self.lane_indices is None else dict(self.lane_indices)
            ),  # The lane indices
            dict(self.internal_lane_connections),  # The junction lane pairs
            dict(self.internal_edge_connections),  # The junction edge pairs
            dict(self.signal_mapping),  # And the signal mapping
        )


def load_network_metadata(xml_path):
    """Parse one SUMO XML file into the mappings used by METS-R integration.

    Raw SUMO lane suffixes and connection indices differ from METS-R's compact
    lane indices: shoulders are removed before the remaining lanes are sorted.
    Internal edges are resolved from their XML membership, not their ID syntax.
    """
    root = ET.parse(xml_path).getroot()  # Root element of the SUMO map
    lane_mapping = {}  # Scenic lane key -> SUMO lanes
    lane_indices = {}  # SUMO lane -> METS-R lane index
    internal_lane_connections = {}  # Junction lane -> lane pairs
    internal_edge_connections = {}  # Junction edge -> lane pairs
    signal_mapping = {}  # Signal link -> SUMO lanes
    lane_by_road_and_index = {}  # (road, raw SUMO index) -> SUMO lane
    internal_edge_by_lane = {}  # Junction lane -> its junction edge

    for edge in root.iterfind("edge"):  # Every SUMO edge (road or junction edge)
        road_id = edge.get("id")  # Its ID
        lanes = edge.findall("lane")  # Its lanes
        for lane in lanes:  # Each lane
            lane_id = lane.get("id")  # Its SUMO ID
            for param in lane.findall("param"):  # Its parameters
                if param.get("key") == "origId":  # The Scenic lanes it came from
                    for original_id in param.get(
                        "value", ""
                    ).split():  # Each Scenic lane key
                        lane_mapping.setdefault(original_id, []).append(
                            lane_id
                        )  # Map it to this lane
            if (
                road_id and road_id.startswith(":") and lane_id
            ):  # A lane of a junction edge
                internal_edge_by_lane[lane_id] = (
                    road_id  # Remember which edge it belongs to
                )

        edge_type = (edge.get("type") or "").lower()  # Edge type, lower case
        if (
            edge.get("function") or ""
        ).lower() == "internal" or not any(  # Skip junction edges
            marker in edge_type
            for marker in ("highway", "driving")  # and non-driving edges
        ):
            continue  # Only driving roads get lane indices
        driving_lanes = []  # (raw suffix, lane ID) of driving lanes
        for lane in lanes:  # Each lane of the road
            lane_type = lane.get("type")  # Its type, if given
            if (
                lane_type is not None and lane_type.lower() != "driving"
            ):  # Shoulders and the like
                continue  # Are not counted
            lane_id = lane.get("id")  # Its SUMO ID
            if not lane_id:  # Without an ID
                continue  # It cannot be indexed
            try:  # The suffix after the last "_" is SUMO's lane number
                suffix = int(lane_id.rsplit("_", 1)[1])  # As an integer
            except (IndexError, ValueError):  # No usable suffix
                continue  # Skip the lane
            driving_lanes.append((suffix, lane_id))  # Keep it for sorting
        for lane_index, (_, lane_id) in enumerate(sorted(driving_lanes)):  # In SUMO order
            lane_indices[lane_id] = lane_index  # METS-R's compact index

        if road_id and not road_id.startswith(":"):  # An ordinary road
            for lane in lanes:  # Each lane
                lane_id, raw_index = lane.get("id"), lane.get(
                    "index"
                )  # ID and raw SUMO index
                if (
                    lane_id in lane_indices and raw_index is not None
                ):  # A driving lane with an index
                    lane_by_road_and_index[road_id, raw_index] = (
                        lane_id  # For connection lookups
                    )

    for connection in root.iterfind("connection"):  # Every SUMO connection
        source, target, via = (  # Its incoming road, outgoing road and junction lane
            connection.get("from"),  # Incoming road
            connection.get("to"),  # Outgoing road
            connection.get("via"),  # Junction lane between them
        )
        if (  # Keep only connections between two ordinary roads through a junction lane
            not source  # Missing incoming road
            or not target  # Missing outgoing road
            or not via  # No junction lane
            or source.startswith(":")  # Incoming side is a junction edge
            or target.startswith(":")  # Outgoing side is a junction edge
        ):
            continue  # Skip it
        source_lane = lane_by_road_and_index.get(
            (source, connection.get("fromLane"))
        )  # Incoming lane
        target_lane = lane_by_road_and_index.get(
            (target, connection.get("toLane"))
        )  # Outgoing lane
        if source_lane is None or target_lane is None:  # Not both driving lanes
            continue  # Skip it
        pair = source_lane, target_lane  # The lane pair this junction lane connects
        via_pairs = internal_lane_connections.setdefault(
            via, []
        )  # Pairs of this junction lane
        if pair not in via_pairs:  # Not recorded yet
            via_pairs.append(pair)  # Record it
        internal_edge = internal_edge_by_lane.get(
            via
        )  # Junction edge of this junction lane
        if internal_edge is not None:  # Known edge
            edge_pairs = internal_edge_connections.setdefault(
                internal_edge, []
            )  # Pairs of the edge
            if pair not in edge_pairs:  # Not recorded yet
                edge_pairs.append(pair)  # Record it

    for signal in root.findall(".//tlLogic"):  # Every traffic-light program
        for param in signal.findall("param"):  # Its parameters
            key = param.get("key", "")  # Parameter name
            if key.startswith("linkSignalID:"):  # A signal link
                signal_key = f"{signal.get('id')}_{key.split(':')[1]}"  # "<light>_<link>"
                signal_mapping[signal_key] = param.get(
                    "value", ""
                ).split()  # Its SUMO lanes
    return NetworkMetadata(  # Freeze everything into the metadata
        lane_mapping=lane_mapping,  # Scenic lane key -> SUMO lanes
        lane_indices=lane_indices,  # SUMO lane -> METS-R lane index
        internal_lane_connections=internal_lane_connections,  # Junction lane -> lane pairs
        internal_edge_connections=internal_edge_connections,  # Junction edge -> lane pairs
        signal_mapping=signal_mapping,  # Signal link -> SUMO lanes
    )


def build_road_mappings(lane_mapping):
    """Index road IDs in both directions without interpreting their contents."""
    roads_by_scenic = {}  # Scenic road -> METS-R roads
    scenic_roads_by_native = {}  # METS-R road -> Scenic roads
    for scenic_lane, native_lanes in lane_mapping.items():  # Each Scenic lane key
        scenic_road = scenic_lane.rsplit("_", 1)[0]  # Its road ("43_-1" -> "43")
        mapped_roads = roads_by_scenic.setdefault(
            scenic_road, set()
        )  # METS-R roads seen so far
        for native_lane in native_lanes:  # Each SUMO lane it maps to
            native_road = native_lane.rsplit("_", 1)[0]  # Its road ("-43_0" -> "-43")
            if native_road not in mapped_roads:  # First link between these two roads
                mapped_roads.add(native_road)  # Record it forwards
                scenic_roads_by_native.setdefault(native_road, []).append(
                    scenic_road
                )  # And backwards
    return roads_by_scenic, scenic_roads_by_native  # Both directions


def map_scenic_to_metsr_road(metadata, road):
    """Return METS-R roads represented by one Scenic road."""
    road_id = str(road.id)  # Scenic road ID as a string key
    mapped = metadata.roads_by_scenic.get(road_id)  # Its METS-R roads
    assert (
        mapped is not None
    ), f"Error identifying associated ID for {road_id}"  # Every road maps
    return mapped  # METS-R road IDs


def map_scenic_to_metsr_lanes(metadata, lane):
    """Return native road IDs represented by one Scenic lane section."""
    lanes = metadata.lane_mapping.get(
        f"{lane.road.id}_{lane.id}"
    )  # SUMO lanes of this lane
    if lanes is None:  # Not mapped
        return None  # Nothing to return
    return {lane_id.rsplit("_", 1)[0] for lane_id in lanes}  # Their METS-R roads


def generate_metsr_trajectory(metadata, trajectory):
    """Translate a Scenic lane sequence to the corresponding native road sequence."""
    roads = []  # METS-R roads, in order
    for lane in trajectory:  # Each Scenic lane of the trajectory
        mapped = map_scenic_to_metsr_lanes(metadata, lane)  # Its METS-R roads
        if mapped:  # Mapped
            if len(mapped) > 1:  # Ambiguous mapping
                print(
                    f"What do you even do in this case: {mapped} "
                )  # Warn, as METSR2 does
            roads.append(mapped.pop())  # Use one of them
        else:  # Not mapped
            print(
                f"Skipped non existing mapping for laneSection: {lane.road.id}_{lane.id}"  # Warn
            )
    # METS-R finds the way through intersections, and rejects routes which include them.
    return [road for road in roads if not road.startswith(":")]  # SUMO's junction IDs


def getMetsrRoad(
    lane_map: LaneMap, element: LinearElement | int, role: str
) -> str | None:
    """Get the METS-R road of a car's origin or destination.

    Args:
        lane_map: The `LaneMap` of METS-R's map.
        element: A road or lane of the Scenic network, or -1 for any road.
        role: "origin" or "destination", for error messages.

    Returns:
        The ID of the METS-R road, or `None` for -1.
    """
    if isinstance(element, LinearElement):
        road = lane_map.roadOf(element)
        if road not in lane_map.roads:  # Not in METS-R's map, or a connector
            raise METSRError(f"METS-R's map has no road for {role} {element}")
        return road
    if element == -1:
        return None
    raise METSRError(f"a background car's {role} must be a road, a lane or -1")


def getRemainingLanes(obj: Object) -> list[Lane]:
    """Get the lanes of a car's trajectory which it has not passed yet.

    Args:
        obj: A car which has a trajectory.

    Returns:
        The lanes from the one the car is on, or all of them if it is on none.
    """
    lanes = obj.trajectory
    start = next(
        (i for i, lane in enumerate(lanes) if lane.containsPoint(obj.position)),
        0,  # On none of them: keep the whole trajectory
    )
    return lanes[start:]


def getCarlaPath(
    client: METSRClient, planner: GlobalRoutePlanner, obj: Object
) -> list[carla.Location]:
    """Get the path CARLA's autopilot follows for a car.

    Queries METS-R for the end of the car's route if the car has no trajectory.

    Args:
        client: The client of METS-R.
        planner: Finds routes on CARLA's map.
        obj: A car which CARLA drives.

    Returns:
        The end of each lane of the car's trajectory from the one it is on, if it has
        a trajectory; otherwise points along the route METS-R chose for it.
    """
    if obj.trajectory:
        return [
            scenicToCarlaLocation(lane.centerline[-1]) for lane in getRemainingLanes(obj)
        ]
    return generate_carla_trajectory(client, planner, route=obj.route, obj=obj)


def generate_carla_trajectory(
    client: METSRClient, planner: GlobalRoutePlanner, route: list[str], obj: Object
) -> list[carla.Location]:
    """
    Docstring for generate_carla_trajaectory

    Given a sequence of SUMO roads generate a sequence of CARLA waypoints
    for CARLA autopilot to follow

    :param client: The client of METS-R
    :type client: METSRClient
    :param planner: Finds routes on CARLA's map
    :type planner: GlobalRoutePlanner
    :param route: List of SUMO road IDs
    :type route: List[str]
    """
    end = route[-1]
    (record,) = client.query_centerline([end], 0)  # Lane 0 of last road
    target_end = record["centerline"][-1]  # End of that lane

    target_start = carla.Location(
        obj.position.x, -obj.position.y, 0
    )  # convert METS-R points to CARLA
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


def repair_mapping(metadata, road_ids, bubble_road_ids, scenic_roads_by_id):
    """Include Scenic road fragments represented by the same native bubble road."""
    repaired = []  # Scenic roads to add to the bubble
    for road_id in bubble_road_ids:  # Each METS-R road in the bubble
        connected = metadata.scenic_roads_by_native.get(
            road_id, ()
        )  # Scenic roads it represents
        if len(connected) > 1:  # Split across several Scenic roads
            repaired.extend(  # Add the missing pieces
                scenic_roads_by_id[scenic_id]  # As Scenic roads
                for scenic_id in connected  # Of every piece
                if scenic_id not in road_ids
                and scenic_id in scenic_roads_by_id  # Not yet included
            )
    return repaired  # Scenic roads to add
