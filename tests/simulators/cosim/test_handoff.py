"""Tests of which METS-R lane is sent for cars driven by CARLA. No simulator is needed."""

import pytest
import shapely

from scenic.simulators.cosim.utils import handoff_utils
from scenic.simulators.metsr.utils import METSRLane


def makeLane(segment, source=None, target=None):
    """Make a lane of a road or, given the roads at its ends, a path of a connector."""
    return METSRLane(
        segment=segment,  # ID of the road or connector
        index=0,  # Not used by these functions
        in_intersection=source is not None,  # Only connectors have other roads
        source_road=source or segment,  # A road is its own source, as in `LaneMap`
        target_road=target or segment,  # And its own target
        source_lane=0,  # Not used by these functions
        target_lane=0,  # Not used by these functions
        length=10,  # Not used by these functions
        centerline=shapely.geometry.LineString([(0, 0), (0, 10)]),  # Not used either
    )


INSIDE = makeLane("in")  # Road given to the co-simulator
OUTSIDE = makeLane("out")  # Road METS-R controls
LEAVING = makeLane("c1", "in", "out")  # Connector out of the region
ENTERING = makeLane("c2", "out", "in")  # Connector into the region
NATIVE = makeLane("c3", "out", "far")  # Connector between two of METS-R's roads


@pytest.mark.parametrize(
    "lane, npc, ego",  # The lane under the car, and what is sent for an NPC and the ego
    [
        (INSIDE, INSIDE, INSIDE),  # Recorded there
        (LEAVING, LEAVING, LEAVING),  # Co-simulated, as its source is
        (ENTERING, ENTERING, ENTERING),  # Co-simulated, as its target is
        (OUTSIDE, OUTSIDE, None),  # Only the NPC is handed back
        (NATIVE, None, None),  # Never handed back on a connector
        (None, None, None),  # Not on a lane
    ],
)
def test_pose_lane(lane, npc, ego):
    assert handoff_utils.pose_lane(lane, {"in"}, is_ego=False) is npc  # An NPC
    assert handoff_utils.pose_lane(lane, {"in"}, is_ego=True) is ego  # The ego


@pytest.mark.parametrize(
    "ids, carla_cars, expected",  # METS-R's answer, CARLA's cars, and the obstacles
    [
        ([], set(), []),  # No cars near an exit
        ([1], set(), ["b"]),  # One of them
        ([2, 0], set(), ["a", "c"]),  # Several, in the order they were created
        ([1, 1], set(), ["b"]),  # Only one obstacle for each car
        ([0, 1], {"a"}, ["b"]),  # CARLA already drives the first
    ],
)
def test_boundary_cars(ids, carla_cars, expected):
    vehicle_ids = {"a": 0, "b": 1, "c": 2}  # Names stand for Scenic's cars
    assert handoff_utils.getBoundaryCars(ids, vehicle_ids, carla_cars) == expected


def test_bubble_segments():
    connectors = {
        "in": ("before", "a"),
        "inside": ("a", "b"),
        "out": ("b", "after"),
        "far": ("after", "end"),
    }
    segments = handoff_utils.getBubbleSegments(connectors, {"a": True, "b": True})
    assert segments == ["a", "b", "before", "in", "inside", "out"]


@pytest.mark.parametrize(
    "half_height, box_center, expected",
    [
        (0.75, 0.75, 0),  # Origin at the bottom of the car
        (0.75, 0, 0.75),  # Origin at the center of the car
        (0.75, 0.5, 0.25),  # Origin in between
    ],
)
def test_resting_height(half_height, box_center, expected):
    height = handoff_utils.getRestingHeight(half_height, box_center)
    assert height == pytest.approx(expected)


class FakeLaneMap:
    """A `LaneMap` with a single lane, which every position is on."""

    def __init__(self, lane):
        self.lane = lane  # The lane, or `None` for no lane

    def laneAt(self, position, heading):
        return self.lane  # Wherever the car is


@pytest.mark.parametrize(
    "lane, segment, expected",  # The lane there, METS-R's record, and the lane to use
    [
        (INSIDE, "in", INSIDE),  # Still on the same road
        (LEAVING, "in", LEAVING),  # Onto a connector, which is no longer ignored
        (OUTSIDE, "c1", OUTSIDE),  # Off the connector, onto the road after it
        (INSIDE, "c1", None),  # Still over the road before the connector
        (INSIDE, None, INSIDE),  # METS-R has no record
        (None, "in", None),  # Not on a lane
    ],
)
def test_metsr_lane_under(lane, segment, expected):
    connectors = {"c1": ("in", "out")}  # Ends of each connector
    lane_map = FakeLaneMap(lane)  # Always finds this lane
    found = handoff_utils.metsr_lane_under(lane_map, connectors, None, 0, segment)
    assert found is expected  # The same object, or `None`
