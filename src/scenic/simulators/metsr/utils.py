"""Translation of coordinates, roads, and lanes between Scenic and METS-R."""

from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

import shapely
import shapely.geometry

from scenic.core.geometry import normalizeAngle
from scenic.core.object_types import Object
from scenic.core.vectors import Vector
from scenic.simulators.metsr.client import VehicleState


def scenicHeading(bearing):
    """Convert a METS-R bearing, in degrees clockwise from North, to a Scenic heading."""
    return -math.radians(bearing)


def metsrBearing(heading):  # The opposite of scenicHeading
    """Convert a Scenic heading to a METS-R bearing, in degrees clockwise from North."""  # As METS-R expects
    return -math.degrees(
        heading
    )  # Scenic headings are radians counterclockwise from North


def frontOffset(obj):
    """Get the offset from the center of an object to the point METS-R uses as its position.

    This is the middle of its front, at road level. The offset is relative to the object, so it
    stays the same as the object moves and turns.
    """
    return Vector(0, obj.length / 2, -obj.height / 2)


def roadLevelFrontOffset(obj: Object) -> Vector:
    """Get the offset from a car's dynamic position to the point METS-R uses.

    During a simulation, the position is the car's center in x and y, at road level as in
    the CARLA interface. METS-R uses the middle of its front, also at road level.
    """
    return Vector(0, obj.length / 2, 0)


def scenicToMETSR(position, heading, offset):
    """Convert the Scenic position of an object to METS-R's, given its `frontOffset`."""
    return position + offset.rotatedBy(heading)


def metsrToScenic(position, heading, offset):
    """Convert the METS-R position of an object to Scenic's, given its `frontOffset`."""
    return position - offset.rotatedBy(heading)


def getMetsrCenter(state: VehicleState, obj: Object) -> tuple[Vector, float]:
    """Get the Scenic position and heading of a car from its state in METS-R.

    Args:
        state: METS-R's state of the car.
        obj: The car, for its length.

    Returns:
        The center of the car, at road level, and its heading.
    """
    x, y, z = state.position  # Front of the car, in METS-R
    front = Vector(x, y, z if z is not None else 0)  # Road level if z is unknown
    heading = math.radians(-state.bearing)  # As a Scenic heading
    return metsrToScenic(front, heading, roadLevelFrontOffset(obj)), heading


@dataclass(frozen=True)
class METSRLane:
    """A lane of a METS-R road, or a path through an intersection."""

    segment: str  #: METS-R's ID for the one-way road or connector which this is part of.
    index: int  #: Which lane or path of the segment this is.
    in_intersection: bool
    source_road: str  #: The road itself, or the one leading into the intersection.
    target_road: str  #: The road itself, or the one leading out of the intersection.
    source_lane: int  #: Index of the lane of the source road.
    target_lane: int  #: Index of the lane of the target road.
    length: float  #: Length according to METS-R, which can differ from the centerline's.
    centerline: shapely.geometry.LineString


def readRoadIDs(xml_map):
    """Read which METS-R roads correspond to each lane of the OpenDRIVE map.

    Args:
        xml_map: Path to the SUMO network (``.net.xml``) which METS-R is using.

    Returns:
        A dictionary from IDs of the form ``{road}_{lane}``, as in OpenDRIVE, to sets of IDs of
        METS-R roads. There can be several, since long roads may have been split.
    """
    roads = {}
    for edge in ET.parse(xml_map).iterfind("edge"):
        for param in edge.iterfind("lane/param[@key='origId']"):
            for lane in param.get("value").split():
                roads.setdefault(lane, set()).add(edge.get("id"))
    return roads


class LaneMap:
    """The lanes of a METS-R map.

    Args:
        client: The `METSRClient` to get the lanes from.
        xml_map: Path to the SUMO network which METS-R is using. Only needed for `roadOf`.
    """

    # Lanes whose centers are this close to a position are considered to contain it. (Meters)
    LANE_RADIUS = 2

    # If there are none, we use the nearest lane up to this far away. This is needed in
    # intersections, parts of which are not on any METS-R path.
    MAX_DISTANCE = 6

    def __init__(self, client, xml_map=None):
        self.road_ids = readRoadIDs(xml_map) if xml_map else None
        ids = client.query_road()
        self.roads = ids["roadIds"]
        self.lanes = []

        connectors = ids["connectorIds"]
        for record, geometry in zip(
            client.query_road(connectors), client.query_centerline(connectors, 0)
        ):
            for path, centerline in zip(record["paths"], geometry["centerlines"]):
                lane = METSRLane(
                    segment=record["segmentId"],
                    index=path["connectorPathId"],
                    in_intersection=True,
                    source_road=record["sourceRoadId"],
                    target_road=record["targetRoadId"],
                    source_lane=path["sourceLaneIndex"],
                    target_lane=path["targetLaneIndex"],
                    length=path["declaredLength"],
                    centerline=self._makeLine(centerline),
                )
                self.lanes.append(lane)

        # METS-R doesn't say how many lanes a road has, so ask for each one until there
        # aren't any more.
        lengths = {r["segmentId"]: r["length"] for r in client.query_road(self.roads)}
        remaining, index = self.roads, 0
        while remaining:
            records = client.query_centerline(remaining, index)
            records = [record for record in records if record["centerline"]]
            for record in records:
                road = record["segmentId"]
                lane = METSRLane(
                    segment=road,
                    index=index,
                    in_intersection=False,
                    source_road=road,
                    target_road=road,
                    source_lane=index,
                    target_lane=index,
                    length=lengths[road],
                    centerline=self._makeLine(record["centerline"]),
                )
                self.lanes.append(lane)
            remaining, index = [record["segmentId"] for record in records], index + 1

        # Spatial index, so that we don't have to check every lane to find those near a point.
        self.index = shapely.STRtree([lane.centerline for lane in self.lanes])

    def laneAt(self, position, heading):
        """Find the `METSRLane` at a position, or `None` if there is no lane near it.

        Where one lane ends and another starts, pick the one starting. If there are still
        several, as in intersections or when one road passes over another, pick that whose
        direction is closest to the given heading.
        """
        point = shapely.geometry.Point(position.x, position.y)

        def badness(lane):
            distance = lane.centerline.distance(point)
            if distance > self.LANE_RADIUS:
                return (1, distance)
            # Whether the position is at or past the end of the lane, as in `locate`
            ended = lane.centerline.project(point) >= lane.centerline.length
            # How far the lane's direction is from the given heading, in radians
            error = abs(normalizeAngle(self.headingAt(lane, position) - heading))
            # Nearby lanes can have slightly different headings: then use the distance.
            # Paths starting at the same point are equally near: then use the exact heading.
            return (0, ended, round(error / math.radians(30)), distance, error)

        nearby = self.index.query(point, predicate="dwithin", distance=self.MAX_DISTANCE)
        return min((self.lanes[i] for i in sorted(nearby)), key=badness, default=None)

    def headingAt(self, lane, position):
        """Get the Scenic heading of a lane at the point on it closest to a position."""
        line = lane.centerline
        along = line.project(shapely.geometry.Point(position.x, position.y))
        start = line.interpolate(max(0, along - 0.1))
        end = line.interpolate(along + 0.1)
        return -math.atan2(end.x - start.x, end.y - start.y)

    def locate(self, position, lane):
        """Find where a position is on a lane, or on those it leads to if it is past the end.

        Returns:
            A list of pairs of a `METSRLane` and the remaining distance to its end, as measured
            by METS-R. There can be several if the position is in an intersection.
        """
        line = lane.centerline
        along = line.project(shapely.geometry.Point(position.x, position.y))
        if along < line.length:
            return [(lane, (1 - along / line.length) * lane.length)]
        return [
            location
            for following in self.lanesAfter(lane)
            for location in self.locate(position, following)
        ]

    def lanesAfter(self, lane):
        """Get the lanes which a vehicle can continue onto at the end of a lane."""
        end = (lane.target_road, lane.target_lane)
        if lane.in_intersection:
            return [l for l in self.lanes if (l.segment, l.index) == end]
        return [
            l
            for l in self.lanes
            if l.in_intersection and (l.source_road, l.source_lane) == end
        ]

    def roadOf(self, element):
        """Find the METS-R road corresponding to a road, lane, etc. of a Scenic network.

        Returns:
            The ID of the road, or `None` if METS-R doesn't have the road.
        """
        if self.road_ids is None:
            raise ValueError(
                "the xml_map parameter is needed to use roads as destinations"
            )
        # A road can have lanes in both directions: either will do.
        for lane in getattr(element, "lanes", [element]):
            ids = self.road_ids.get(f"{lane.road.id}_{lane.id}", ())
            candidates = [l for l in self.lanes if l.segment in ids]
            if candidates:
                # If the road was split, use the part which has its middle.
                middle = lane.centerline.pointAlongBy(0.5, normalized=True)
                point = shapely.geometry.Point(middle.x, middle.y)
                return min(candidates, key=lambda l: l.centerline.distance(point)).segment
        return None

    @staticmethod
    def _makeLine(points):
        return shapely.geometry.LineString([(x, y) for x, y, _ in points])
