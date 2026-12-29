"""Precomputed CARLA co-simulation bubbles: road topology, selection and storage."""

from collections.abc import Collection, Mapping, Sequence
from dataclasses import dataclass
import hashlib
import math
from os import PathLike
import pathlib
import pickle
import shutil
from types import MappingProxyType

import carla
import shapely
import shapely.geometry

from scenic.core.object_types import Object
from scenic.core.regions import PolygonalRegion
from scenic.core.simulators import SimulationCreationError
from scenic.core.vectors import VectorField
from scenic.domains.driving.roads import Intersection, Network, Road
from scenic.simulators.carla.utils.utils import scenicToCarlaLocation
from scenic.simulators.cosim.utils import network_utils


@dataclass(frozen=True)
class BubbleTopology:
    """Static Scenic road indexes reused across bubble selections."""

    network: Network
    roads: tuple[Road, ...]  #: All roads, including those inside intersections.
    intersections: tuple[Intersection, ...]
    roads_by_id: Mapping[str, Road]
    adjacency: Mapping[str, frozenset[str]]  #: IDs of the roads linked to each road ID.
    #: Indices in `intersections` of those attached to each road ID.
    intersection_indices_by_road: Mapping[str, tuple[int, ...]]

    @classmethod
    def from_network(cls, network: Network) -> "BubbleTopology":
        """Build the indexes of a network."""
        roads = tuple(network.allRoads)
        roads_by_id = {str(road.id): road for road in roads}
        adjacency = {road_id: set() for road_id in roads_by_id}
        for road in roads:
            road_id = str(road.id)
            for lane in road.lanes:
                for neighbor in (
                    lane._predecessor,
                    lane._successor,
                ):
                    neighbor_road = getattr(neighbor, "road", None)
                    if neighbor_road is None:
                        continue
                    neighbor_id = str(neighbor_road.id)
                    if neighbor_id in adjacency:
                        adjacency[road_id].add(neighbor_id)
                        adjacency[neighbor_id].add(road_id)
        intersections = tuple(network.intersections)
        intersection_indices = {road_id: [] for road_id in roads_by_id}
        for index, intersection in enumerate(intersections):
            # The roads entering or leaving the intersection, and those inside it.
            attached = list(intersection.roads)
            attached.extend(
                maneuver.connectingLane.road
                for maneuver in intersection.maneuvers
                if maneuver.connectingLane is not None
            )
            for road_id in {str(road.id) for road in attached}:
                if road_id in intersection_indices:
                    intersection_indices[road_id].append(index)
        return cls(
            network=network,
            roads=roads,
            intersections=intersections,
            roads_by_id=MappingProxyType(roads_by_id),
            adjacency=MappingProxyType(
                {
                    road_id: frozenset(neighbors)
                    for road_id, neighbors in adjacency.items()
                }
            ),
            intersection_indices_by_road=MappingProxyType(
                {key: tuple(indices) for key, indices in intersection_indices.items()}
            ),
        )


@dataclass(frozen=True)
class Bubble:
    """The precomputed bubble around one anchor road."""

    roads: tuple[Road, ...]
    native_road_ids: tuple[str, ...]  #: METS-R roads to co-simulate.
    intersections: tuple[Intersection, ...]
    region: PolygonalRegion  #: Union of the roads and intersections.


@dataclass(frozen=True)
class BubbleRoadSelection:
    """A bubble's roads, and the changes needed to co-simulate them."""

    roads: tuple[Road, ...]
    native_road_ids: frozenset[str]  #: METS-R roads in the bubble.
    entering: tuple[str, ...]  #: METS-R roads to take over.
    leaving: tuple[str, ...]  #: METS-R roads to release.


def _connected_candidates(
    topology: BubbleTopology, candidates: Sequence[Road], anchor_road_id: str | None
) -> Sequence[Road]:
    """Select the candidates linked to the anchor road through other candidates."""
    if anchor_road_id is None:
        return candidates
    candidate_ids = {str(road.id) for road in candidates}
    selected = set()
    pending = [str(anchor_road_id)]
    while pending:
        road_id = pending.pop()
        if road_id in selected or road_id not in candidate_ids:
            continue
        selected.add(road_id)
        pending.extend(topology.adjacency[road_id] - selected)
    return [road for road in candidates if str(road.id) in selected]


def intersections_for_roads(
    topology: BubbleTopology, roads: Sequence[Road]
) -> list[Intersection]:
    """Get the intersections attached to any of the given roads, in network order."""
    indices = {
        index
        for road in roads
        for index in topology.intersection_indices_by_road.get(str(road.id), ())
    }
    return [topology.intersections[index] for index in sorted(indices)]


def nearby_roads(
    topology: BubbleTopology,
    roads_by_uid: dict[str, Road],
    anchor: Road,
    bubble_dist: float,
) -> tuple[Road, ...]:
    """Get the roads within ``bubble_dist`` meters of a road, in network order."""
    network = topology.network
    candidates = {}
    polygon = anchor.polygons
    if not polygon.is_empty:
        minx, miny, maxx, maxy = polygon.bounds
        query = shapely.geometry.box(
            minx - bubble_dist,
            miny - bubble_dist,
            maxx + bubble_dist,
            maxy + bubble_dist,
        )
        for index in network._rtree.query(query):
            element = network.elements[network._uidForIndex[int(index)]]
            if (
                isinstance(element, Road)
                and roads_by_uid.get(element.uid) is element
                and element.uid not in candidates
                and element.polygons.distance(polygon) <= bubble_dist
            ):
                candidates[element.uid] = element
    return tuple(road for uid, road in roads_by_uid.items() if uid in candidates)


def compute_bubbles(
    topology: BubbleTopology, metadata: network_utils.NetworkMetadata, bubble_size: float
) -> dict[str, dict | None]:
    """Compute the bubble around every road, as plain data for storage.

    The bubble is `None` if no roads were selected, an error only if the ego gets there.
    """
    roads_by_uid = {}
    for road in topology.roads:
        roads_by_uid.setdefault(road.uid, road)
    records = {}
    for anchor_id, anchor in topology.roads_by_id.items():
        candidates = nearby_roads(topology, roads_by_uid, anchor, bubble_size)
        roads = _connected_candidates(topology, candidates, anchor_id)
        if not roads:
            records[anchor_id] = None
            continue
        road_ids = [str(road.id) for road in roads]
        native_ids = tuple(
            dict.fromkeys(
                native_id
                for road in roads
                for native_id in network_utils.map_scenic_to_metsr_road(metadata, road)
            )
        )
        repaired = network_utils.repair_mapping(
            metadata, road_ids, native_ids, topology.roads_by_id
        )
        selected = tuple({str(road.id): road for road in (*roads, *repaired)}.values())
        intersections = intersections_for_roads(topology, selected)
        regions = tuple(
            region
            for region in (*selected, *intersections)
            if not region.polygons.is_empty
        )
        records[anchor_id] = {
            "roads": tuple(str(road.id) for road in selected),
            "native_roads": native_ids,
            "intersections": tuple(i.uid for i in intersections),
            "polygon": shapely.to_wkb(PolygonalRegion.unionAll(regions).polygons),
        }
    return records


def _bubble_from_record(
    record: dict | None,
    topology: BubbleTopology,
    intersections_by_uid: dict[str, Intersection],
) -> Bubble | None:
    """Rebuild a bubble from its data in `compute_bubbles`."""
    if record is None:
        return None
    try:
        roads = tuple(topology.roads_by_id[road_id] for road_id in record["roads"])
        intersections = tuple(
            intersections_by_uid[uid] for uid in record["intersections"]
        )
    except KeyError as error:
        raise RuntimeError(
            f"Stored co-simulation bubble does not match the road network: {error}"
        ) from error
    regions = tuple(
        region for region in (*roads, *intersections) if not region.polygons.is_empty
    )
    # Give the stored union the height and orientation `PolygonalRegion.unionAll` would.
    z = next(
        (r.z for r in regions if isinstance(r, PolygonalRegion) and r.z is not None),
        None,
    )
    region = PolygonalRegion(
        polygon=shapely.from_wkb(record["polygon"]),
        orientation=VectorField.forUnionOf(regions),
        z=0 if z is None else z,
    )
    return Bubble(
        roads=roads,
        native_road_ids=tuple(record["native_roads"]),
        intersections=intersections,
        region=region,
    )


class BubbleStore:
    """The bubble around every road, stored in a folder next to the map.

    Args:
        map_path: Path to the OpenDRIVE map.
        xml_path: Path to the SUMO network which METS-R is using.
        bubble_size: Distance in meters from the anchor road to select roads within.
    """

    version = 1  #: Version of the stored format, part of the name of the file.

    def __init__(
        self, map_path: str | PathLike, xml_path: str | PathLike, bubble_size: float
    ) -> None:
        if not math.isfinite(bubble_size) or bubble_size < 0:
            raise ValueError("bubble distance must be finite and nonnegative")
        map_path = pathlib.Path(map_path)
        self.folder = map_path.with_suffix(".cosim_bubble")
        digest = hashlib.blake2b(digest_size=16)
        digest.update(map_path.read_bytes())
        digest.update(pathlib.Path(xml_path).read_bytes())
        digest.update(repr((float(bubble_size), self.version)).encode())
        self.path = self.folder / f"{digest.hexdigest()}.pickle"
        self.bubble_size = bubble_size
        self.topology = None
        self.bubbles = None

    def load(self, network: Network, metadata: network_utils.NetworkMetadata) -> None:
        """Read the stored bubbles, or compute and store them, unless already loaded."""
        # TODO: handle a simulator reused with a second network (another scenario).
        if self.bubbles is not None:
            return
        topology = BubbleTopology.from_network(network)
        if self.path.exists():
            with open(self.path, "rb") as file:
                records = pickle.load(file)
        else:
            records = compute_bubbles(topology, metadata, self.bubble_size)
            self.folder.mkdir(exist_ok=True)
            with open(self.path, "wb") as file:
                pickle.dump(records, file)
        if set(records) != set(topology.roads_by_id):
            raise RuntimeError(
                "Stored co-simulation bubbles do not match the road network"
            )
        intersections_by_uid = {i.uid: i for i in topology.intersections}
        self.bubbles = {
            anchor_id: _bubble_from_record(record, topology, intersections_by_uid)
            for anchor_id, record in records.items()
        }
        self.topology = topology

    def get_bubble_for_anchor(self, anchor: Road) -> Bubble:
        """Get the bubble around a road, raising an error if it is empty."""
        bubble = self.bubbles[str(anchor.id)]
        if bubble is None:
            raise SimulationCreationError(
                f"The ego's CARLA road is absent from the Scenic bubble: road={anchor.id}"
            )
        return bubble

    def remove(self) -> None:
        """Delete the stored folder."""
        if self.folder.exists():
            shutil.rmtree(self.folder)


def anchor_road(carla_map: carla.Map, obj: Object, topology: BubbleTopology) -> Road:
    """Get the Scenic road under a car, from the closest driving lane in CARLA."""
    actor = getattr(obj, "carlaActor", None)
    location = (
        actor.get_location() if actor is not None else scenicToCarlaLocation(obj.position)
    )
    waypoint = carla_map.get_waypoint(
        location,
        project_to_road=True,
        lane_type=carla.LaneType.Driving,
    )
    if waypoint is None:
        raise SimulationCreationError(
            "Cannot determine the ego's CARLA road for bubble selection"
        )
    anchor = topology.roads_by_id.get(str(waypoint.road_id))
    if anchor is None:
        raise SimulationCreationError(
            "The ego's CARLA road is absent from the Scenic network: "
            f"road={waypoint.road_id}, location={location}"
        )
    return anchor


def classify_bubble_roads(
    bubble: Bubble, controlled_roads: Collection[str]
) -> BubbleRoadSelection:
    """Compare a bubble with the METS-R roads which are co-simulated now."""
    active = frozenset(bubble.native_road_ids)
    return BubbleRoadSelection(
        roads=bubble.roads,
        native_road_ids=active,
        entering=tuple(
            road for road in bubble.native_road_ids if road not in controlled_roads
        ),
        leaving=tuple(road for road in controlled_roads if road not in active),
    )
