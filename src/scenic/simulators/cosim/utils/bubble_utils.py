"""Precomputed CARLA co-simulation bubbles: road topology, selection and storage."""  # Ported from METSR2's cosim/bubble_utils.py

from collections.abc import Mapping  # Read-only mapping type for the topology fields
from dataclasses import dataclass  # Frozen containers for topology and bubbles
import hashlib  # Hash of the map files, for the cache key
import math  # Check that the bubble size is finite
import pathlib  # Paths of the maps and the stored folder
import pickle  # File format of the stored bubbles
import shutil  # Delete the stored folder
from types import MappingProxyType  # Read-only views of the topology indexes

import carla  # CARLA waypoint lookup for the anchor road
import shapely  # WKB encoding and decoding of polygons
import shapely.geometry  # Search box around the anchor road

from scenic.core.regions import PolygonalRegion  # Type of the bubble region
from scenic.core.simulators import (
    SimulationCreationError,  # Error when the ego has no road
)
from scenic.core.vectors import VectorField  # Orientation of a rebuilt region
from scenic.domains.driving.roads import (  # Network element types
    Intersection,
    Network,
    Road,
)
from scenic.simulators.carla.utils.utils import (
    scenicToCarlaLocation,  # Scenic -> CARLA position
)
from scenic.simulators.cosim.utils import network_utils  # Scenic -> METS-R road mapping


@dataclass(frozen=True)  # Built once per network, then only read
class BubbleTopology:
    """Static Scenic road indexes reused across bubble selections."""

    network: Network  # The Scenic road network
    roads: tuple[Road, ...]  # All roads, including connecting roads
    intersections: tuple[Intersection, ...]  # All intersections
    roads_by_id: Mapping[str, Road]  # Road ID -> road
    adjacency: Mapping[str, frozenset[str]]  # Road ID -> IDs of roads linked by lanes
    intersection_indices_by_road: Mapping[
        str, tuple[int, ...]
    ]  # Road ID -> attached intersections

    @classmethod
    def from_network(cls, network):
        roads = tuple(network.allRoads)  # Ordinary and connecting roads
        roads_by_id = {str(road.id): road for road in roads}  # Index by road ID
        adjacency = {
            road_id: set() for road_id in roads_by_id
        }  # Linked roads, being built
        for road in roads:  # Each road
            road_id = str(road.id)  # Its ID
            for lane in road.lanes:  # Each of its lanes
                for neighbor in (
                    lane._predecessor,
                    lane._successor,
                ):  # Lanes before and after it
                    neighbor_road = getattr(
                        neighbor, "road", None
                    )  # The road of that lane
                    if neighbor_road is None:  # No linked lane
                        continue  # Nothing to record
                    neighbor_id = str(neighbor_road.id)  # Linked road's ID
                    if neighbor_id in adjacency:  # A known road
                        adjacency[road_id].add(neighbor_id)  # Link both ways
                        adjacency[neighbor_id].add(road_id)  # (undirected)
        intersections = tuple(network.intersections)  # All intersections
        intersection_indices = {
            road_id: [] for road_id in roads_by_id
        }  # Road -> intersections
        for index, intersection in enumerate(intersections):  # Each intersection
            attached = list(intersection.roads)  # Roads entering or leaving it
            attached.extend(  # Plus the connecting roads inside it
                maneuver.connectingLane.road  # The road of each maneuver's connecting lane
                for maneuver in intersection.maneuvers  # For every maneuver
                if maneuver.connectingLane is not None  # That has one
            )
            for road_id in {
                str(road.id) for road in attached
            }:  # Each attached road, once
                if road_id in intersection_indices:  # A known road
                    intersection_indices[road_id].append(
                        index
                    )  # Attach this intersection
        return cls(  # Freeze the indexes
            network=network,  # The network they describe
            roads=roads,  # All roads
            intersections=intersections,  # All intersections
            roads_by_id=MappingProxyType(roads_by_id),  # Read-only
            adjacency=MappingProxyType(  # Read-only
                {
                    road_id: frozenset(neighbors)  # Linked roads, frozen
                    for road_id, neighbors in adjacency.items()  # For every road
                }
            ),
            intersection_indices_by_road=MappingProxyType(  # Read-only
                {
                    key: tuple(indices) for key, indices in intersection_indices.items()
                }  # Frozen
            ),
        )


@dataclass(frozen=True)  # One per anchor road, shared by every step
class Bubble:
    """The precomputed bubble around one anchor road."""

    roads: tuple[Road, ...]  # Selected Scenic roads, after mapping repair
    native_road_ids: tuple[str, ...]  # METS-R roads to co-simulate
    intersections: tuple[Intersection, ...]  # Intersections attached to the roads
    region: PolygonalRegion  # Union of the roads and intersections (ego.bubble)


@dataclass(frozen=True)  # Result of one step's selection
class BubbleRoadSelection:
    """Scenic and native bubble selection, before ownership changes are committed."""

    roads: tuple[Road, ...]  # Selected Scenic roads
    native_road_ids: frozenset[str]  # METS-R roads in the bubble
    entering: tuple[str, ...]  # METS-R roads to take over
    leaving: tuple[str, ...]  # METS-R roads to release


def _connected_candidates(topology, candidates, anchor_road_id):
    """Restrict preselected roads without rescanning the network geometry."""
    if anchor_road_id is None:  # No anchor
        return candidates  # Keep every candidate
    candidate_ids = {str(road.id) for road in candidates}  # IDs of the nearby roads
    selected = set()  # Roads reached so far
    pending = [str(anchor_road_id)]  # Roads to visit, starting at the anchor
    while pending:  # Until nothing is left to visit
        road_id = pending.pop()  # Next road
        if road_id in selected or road_id not in candidate_ids:  # Visited, or not nearby
            continue  # Do not walk through it
        selected.add(road_id)  # Reached
        pending.extend(topology.adjacency[road_id] - selected)  # Visit its linked roads
    return [
        road for road in candidates if str(road.id) in selected
    ]  # Reached roads, in order


def intersections_for_roads(topology, roads):
    """Include every intersection attached to the selected road component."""
    indices = {  # Indices of attached intersections
        index  # Each index
        for road in roads  # Of every selected road
        for index in topology.intersection_indices_by_road.get(
            str(road.id), ()
        )  # Attached to it
    }
    return [
        topology.intersections[index] for index in sorted(indices)
    ]  # In network order


def nearby_roads(topology, roads_by_uid, anchor, bubble_dist):
    """Return whole roads within ``bubble_dist`` of the anchor road's polygon.

    Ported from METSR2's ``Network.getBubbleMap``, without its cache. Results
    follow ``allRoads`` order and include connecting roads.
    """
    network = topology.network  # The network whose R-tree is searched
    candidates = {}  # Road uid -> road, for roads within the distance
    polygon = anchor.polygons  # The anchor road's polygon
    if not polygon.is_empty:  # An empty road has no nearby roads
        minx, miny, maxx, maxy = polygon.bounds  # Its bounding box
        query = shapely.geometry.box(  # The box grown by the distance
            minx - bubble_dist,  # Left
            miny - bubble_dist,  # Bottom
            maxx + bubble_dist,  # Right
            maxy + bubble_dist,  # Top
        )
        for index in network._rtree.query(query):  # Network elements overlapping the box
            element = network.elements[
                network._uidForIndex[int(index)]
            ]  # The element itself
            if (
                isinstance(element, Road)  # A road
                and roads_by_uid.get(element.uid) is element  # That is in allRoads
                and element.uid not in candidates  # Not yet found
                and element.polygons.distance(polygon)
                <= bubble_dist  # Within the distance
            ):
                candidates[element.uid] = element  # Keep it
    return tuple(
        road for uid, road in roads_by_uid.items() if uid in candidates
    )  # allRoads order


def compute_bubbles(topology, metadata, bubble_size):
    """Compute the bubble of every road as anchor, as plain data for storage."""
    roads_by_uid = {}  # Road uid -> road, in allRoads order
    for road in topology.roads:  # Every road
        roads_by_uid.setdefault(road.uid, road)  # First occurrence wins, as in METSR2
    records = {}  # Anchor road ID -> stored bubble
    for anchor_id, anchor in topology.roads_by_id.items():  # Every road as anchor
        candidates = nearby_roads(
            topology, roads_by_uid, anchor, bubble_size
        )  # Nearby roads
        roads = _connected_candidates(
            topology, candidates, anchor_id
        )  # Linked to the anchor
        if not roads:  # Nothing selected
            records[anchor_id] = None  # Stored empty; an error only if the ego gets here
            continue  # Next anchor
        road_ids = [str(road.id) for road in roads]  # Their Scenic IDs
        native_ids = tuple(  # Their METS-R roads
            dict.fromkeys(  # Without duplicates, in order
                native_id  # Each METS-R road
                for road in roads  # Of every selected road
                for native_id in network_utils.map_scenic_to_metsr_road(
                    metadata, road
                )  # It maps to
            )
        )
        repaired = network_utils.repair_mapping(  # Scenic pieces of the same METS-R roads
            metadata, road_ids, native_ids, topology.roads_by_id  # Not yet selected
        )
        selected = tuple(  # Selected and repaired roads
            {
                str(road.id): road for road in (*roads, *repaired)
            }.values()  # Without duplicates
        )
        intersections = intersections_for_roads(
            topology, selected
        )  # Attached intersections
        regions = tuple(  # Pieces of the bubble region
            region  # Each road or intersection
            for region in (*selected, *intersections)  # Among all of them
            if not region.polygons.is_empty  # That has area
        )
        records[anchor_id] = {  # Plain data only, no Scenic objects
            "roads": tuple(str(road.id) for road in selected),  # Scenic road IDs
            "native_roads": native_ids,  # METS-R road IDs
            "intersections": tuple(i.uid for i in intersections),  # Intersection uids
            "polygon": shapely.to_wkb(
                PolygonalRegion.unionAll(regions).polygons
            ),  # Union, as WKB
        }
    return records  # Anchor road ID -> stored bubble


def _bubble_from_record(record, topology, intersections_by_uid):
    """Rebuild one stored bubble against the live network."""
    if record is None:  # Anchor with no roads
        return None  # Stays empty
    try:  # Every stored ID must exist in this network
        roads = tuple(
            topology.roads_by_id[road_id] for road_id in record["roads"]
        )  # Roads
        intersections = tuple(  # Intersections
            intersections_by_uid[uid] for uid in record["intersections"]  # By uid
        )
    except KeyError as error:  # An ID the network does not have
        raise RuntimeError(  # Stored data does not match the map
            f"Stored co-simulation bubble does not match the road network: {error}"  # Which ID
        ) from error
    regions = tuple(  # Pieces of the region, as in compute_bubbles
        region
        for region in (*roads, *intersections)
        if not region.polygons.is_empty  # With area
    )
    z = next(  # Height of the union, chosen as unionAll does
        (
            r.z for r in regions if isinstance(r, PolygonalRegion) and r.z is not None
        ),  # First set z
        None,  # None if no region has one
    )
    region = PolygonalRegion(  # The stored union, without recomputing it
        polygon=shapely.from_wkb(record["polygon"]),  # Its polygons
        orientation=VectorField.forUnionOf(regions),  # Same orientation as unionAll gives
        z=0 if z is None else z,  # Same height as unionAll gives
    )
    return Bubble(  # The bubble for this anchor
        roads=roads,  # Scenic roads
        native_road_ids=tuple(record["native_roads"]),  # METS-R roads
        intersections=intersections,  # Attached intersections
        region=region,  # ego.bubble
    )


class BubbleStore:
    """Every road's bubble for one map pair and size, stored next to the map.

    The first `load` reads the stored file, or computes and writes it. Later
    calls reuse the bubbles in memory. `remove` deletes the stored folder.
    """

    version = 1  # Format version, part of the cache key

    def __init__(self, map_path, xml_path, bubble_size):
        if not math.isfinite(bubble_size) or bubble_size < 0:  # As METSR2 validates it
            raise ValueError(
                "bubble distance must be finite and nonnegative"
            )  # Invalid size
        map_path = pathlib.Path(map_path)  # The Scenic .xodr map
        self.folder = map_path.with_suffix(".cosim_bubble")  # e.g. Town05.cosim_bubble/
        digest = hashlib.blake2b(digest_size=16)  # Key over both maps, size and version
        digest.update(map_path.read_bytes())  # The .xodr map
        digest.update(pathlib.Path(xml_path).read_bytes())  # The SUMO XML map
        digest.update(
            repr((float(bubble_size), self.version)).encode()
        )  # Size and version
        self.path = self.folder / f"{digest.hexdigest()}.pickle"  # The stored file
        self.bubble_size = bubble_size  # Distance from the anchor road
        self.topology = None  # Road indexes, after the first load
        self.bubbles = None  # Anchor road ID -> Bubble, after the first load

    def load(self, network, metadata):
        """Read, or compute and write, every bubble; only once per simulator."""
        # TODO: handle a simulator reused with a second network (another scenario).
        if self.bubbles is not None:  # Already loaded
            return  # Reuse it
        topology = BubbleTopology.from_network(network)  # Road indexes for this network
        if self.path.exists():  # Stored by an earlier run
            with open(self.path, "rb") as file:  # Read it
                records = pickle.load(file)  # Anchor road ID -> stored bubble
        else:  # Not stored yet
            records = compute_bubbles(topology, metadata, self.bubble_size)  # Compute all
            self.folder.mkdir(exist_ok=True)  # Create the folder next to the map
            with open(self.path, "wb") as file:  # Write the file
                pickle.dump(records, file)  # Plain data only
        if set(records) != set(
            topology.roads_by_id
        ):  # One bubble per road of this network
            raise RuntimeError(
                "Stored co-simulation bubbles do not match the road network"
            )
        intersections_by_uid = {i.uid: i for i in topology.intersections}  # For lookups
        self.bubbles = {  # Rebuilt bubbles
            anchor_id: _bubble_from_record(record, topology, intersections_by_uid)  # Each
            for anchor_id, record in records.items()  # For every anchor road
        }
        self.topology = topology  # Kept for the anchor lookup

    def get_bubble_for_anchor(self, anchor):
        """Return the stored bubble of an anchor road, from `anchor_road`.

        Raises:
            SimulationCreationError: if the road selected no roads when precomputed, as
                METSR2 raises when it reaches such a road.
        """
        bubble = self.bubbles[str(anchor.id)]  # Every road of the network has an entry
        if bubble is None:  # This road selected no roads when precomputed
            raise SimulationCreationError(  # As METSR2 raises
                f"The ego's CARLA road is absent from the Scenic bubble: road={anchor.id}"  # Which
            )
        return bubble  # Its roads, METS-R roads, intersections and region

    def remove(self):
        """Delete the stored folder."""
        if self.folder.exists():  # Created by a load
            shutil.rmtree(self.folder)  # Delete it and its files


def anchor_road(carla_map, obj, topology):
    """Return the Scenic road under a car, from its CARLA waypoint (METSR2's rule)."""
    actor = getattr(obj, "carlaActor", None)  # The car's CARLA actor, if created
    location = (  # Where the car is, in CARLA coordinates
        actor.get_location()  # From CARLA
        if actor is not None  # Once the actor exists
        else scenicToCarlaLocation(obj.position)  # Otherwise from Scenic
    )
    waypoint = carla_map.get_waypoint(  # Nearest driving waypoint
        location,
        project_to_road=True,
        lane_type=carla.LaneType.Driving,  # On a driving lane
    )
    if waypoint is None:  # Not near any road
        raise SimulationCreationError(  # As METSR2 raises
            "Cannot determine the ego's CARLA road for bubble selection"  # Why
        )
    anchor = topology.roads_by_id.get(str(waypoint.road_id))  # The same road in Scenic
    if anchor is None:  # CARLA road missing from Scenic
        raise SimulationCreationError(  # As METSR2 raises
            "The ego's CARLA road is absent from the Scenic network: "  # Why
            f"road={waypoint.road_id}, location={location}"  # Which road and where
        )
    return anchor  # The anchor road


def classify_bubble_roads(bubble, controlled_roads):
    """Return the bubble's roads and the proposed ownership changes."""
    active = frozenset(bubble.native_road_ids)  # METS-R roads in the bubble
    return BubbleRoadSelection(  # The step's selection
        roads=bubble.roads,  # Selected Scenic roads
        native_road_ids=active,  # METS-R roads in the bubble
        entering=tuple(
            road for road in bubble.native_road_ids if road not in controlled_roads
        ),  # Take over
        leaving=tuple(road for road in controlled_roads if road not in active),  # Release
    )
