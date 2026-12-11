"""Simulator interface for METS-R Sim."""

import math
import random

from scenic.core.simulators import Simulation, SimulationCreationError, Simulator
from scenic.core.vectors import Orientation, Vector
from scenic.domains.driving.roads import LinearElement, NetworkElement
from scenic.simulators.metsr.client import METSRClient, METSRError
from scenic.simulators.metsr.utils import (
    LaneMap,
    frontOffset,
    metsrToScenic,
    scenicHeading,
    scenicToMETSR,
)


class METSRSimulator(Simulator):
    """Connection to a METS-R server, which must already be running.

    The map and the length of a tick are set when starting the server. The latter must
    also be given here, as **sim_timestep**. The SUMO network of the map, **xml_map**, is only
    needed if objects have roads as their destinations.
    """

    def __init__(self, host, port, timestep, sim_timestep, xml_map=None, verbose=False):
        super().__init__()
        self.ticks_per_step = round(timestep / sim_timestep)
        if self.ticks_per_step < 1 or not math.isclose(
            self.ticks_per_step * sim_timestep, timestep
        ):
            raise ValueError(
                f"timestep ({timestep}) must be a multiple of simTimestep ({sim_timestep})"
            )
        self.timestep = timestep
        self.client = METSRClient(host, port, verbose=verbose)
        self.lane_map = LaneMap(self.client, xml_map)

    def createSimulation(self, scene, *, timestep, **kwargs):
        if timestep is not None and timestep != self.timestep:
            raise ValueError("the METS-R timestep must be set with 'param timestep'")
        return METSRSimulation(
            scene,
            self.client,
            self.lane_map,
            self.ticks_per_step,
            timestep=self.timestep,
            **kwargs,
        )

    def destroy(self):
        self.client.close()
        super().destroy()


class METSRSimulation(Simulation):
    # How many times to try creating a vehicle if METS-R picks unusable origin roads.
    MAX_TRIP_ATTEMPTS = 20

    def __init__(self, scene, client, lane_map, ticks_per_step, **kwargs):
        self.client = client
        self.lane_map = lane_map
        self.ticks_per_step = ticks_per_step
        self.next_vehicle_id = 0
        self.vehicle_ids = {}  # METS-R ID of each object
        self.front_offsets = {}  # frontOffset of each object
        self.vehicle_states = {}  # latest state of each object which hasn't arrived
        self.arrived = set()
        super().__init__(scene, **kwargs)

    def setup(self):
        self.client.reset()
        super().setup()  # Calls createObjectInSimulator for each object

    def createObjectInSimulator(self, obj):
        self.front_offsets[obj] = frontOffset(obj)
        try:
            if obj.origin is None:
                vehicle_id = self.createAtPosition(obj)
            else:
                vehicle_id = self.createInZone(obj)
        except (METSRError, ValueError) as e:
            raise SimulationCreationError(f"could not create {obj}: {e}") from e
        self.vehicle_ids[obj] = vehicle_id

    def createAtPosition(self, obj):
        offset = self.front_offsets[obj]  # From the center of the car to its front
        _, _, locations = locateFront(self.lane_map, obj, offset)  # Where its front is
        # Make sure there is a route from this position before creating the vehicle.
        lane, remaining, route = findRoute(
            self.client, self.lane_map, locations, obj.destination
        )  # The location to start from, and the roads to follow
        vehicle_id = self.newVehicleID()  # The vehicle's METS-R ID
        startTrip(self.client, vehicle_id, lane, remaining, route, obj.length)
        return vehicle_id

    def createInZone(self, obj):
        if obj.position != Vector(0, 0, 0):
            raise METSRError("a car cannot have both an origin zone and a position")
        if isinstance(obj.destination, NetworkElement):
            raise METSRError(
                "a car starting in a zone must also have a zone as destination"
            )
        for _ in range(self.MAX_TRIP_ATTEMPTS):
            vehicle_id = self.newVehicleID()
            self.client.generate_trip(vehicle_id, obj.origin, obj.destination, obj.length)
            (state,) = self.client.query_vehicle([vehicle_id])
            if not state.stranded:
                return vehicle_id
            # The vehicle will never move, and METS-R won't give it another trip: abandon
            # it and try again with a new one.
        raise METSRError(f"METS-R found no road to depart from in zone {obj.origin}")

    def newVehicleID(self):
        vehicle_id = self.next_vehicle_id
        self.next_vehicle_id += 1
        return vehicle_id

    def step(self):
        self.client.tick(self.ticks_per_step)

    def updateObjects(self):
        active = [obj for obj in self.objects if obj not in self.arrived]
        states = self.client.query_vehicle([self.vehicle_ids[obj] for obj in active])
        self.vehicle_states = dict(zip(active, states))
        super().updateObjects()

    def getProperties(self, obj, properties):
        state = self.vehicle_states.get(obj)
        if state is None:
            return None  # Arrived earlier, so nothing has changed

        speed = state.speed
        if state.arrived:
            # METS-R keeps reporting the speed at which the vehicle arrived.
            speed = 0
            self.arrived.add(obj)

        heading = scenicHeading(state.bearing)
        position = metsrToScenic(
            Vector(*state.position), heading, self.front_offsets[obj]
        )
        orientation = Orientation.fromEuler(heading, 0, 0)
        yaw, pitch, roll = obj.parentOrientation.localAnglesFor(orientation)
        return dict(
            position=position,
            velocity=Vector(0, speed, 0).rotatedBy(heading),
            speed=speed,
            angularSpeed=0,
            angularVelocity=Vector(0, 0, 0),
            yaw=yaw,
            pitch=pitch,
            roll=roll,
        )


def locateFront(lane_map, obj, offset):
    """Find where the front of an object is on METS-R's lanes.

    Args:
        lane_map: The `LaneMap` of the METS-R map.
        obj: The object, which must be on or near a lane.
        offset: The `frontOffset` of the object.

    Returns:
        The Scenic heading of the object's lane, the METS-R position of its front, and the
        lanes the front may be on, with the distances to their ends, as from
        `LaneMap.locate`.
    """
    lane = lane_map.laneAt(obj.position, obj.heading)
    if lane is None:
        raise METSRError(f"METS-R's map has no lane near {obj.position}")
    heading = lane_map.headingAt(lane, obj.position)
    front = scenicToMETSR(obj.position, heading, offset)
    locations = lane_map.locate(front, lane)
    if not locations:
        raise METSRError(f"the front of the car is past the end of road {lane.segment}")
    return heading, front, locations  # Everything needed to create the vehicle there


def findRoute(client, lane_map, locations, destination):
    """Find a route to a destination from one of several locations in METS-R.

    Returns:
        The lane and remaining distance of the location, and the METS-R roads to follow.
    """
    if isinstance(destination, LinearElement):
        road = lane_map.roadOf(destination)
        if road is None:
            raise METSRError(f"METS-R's map does not have {destination}")
        candidates = [road]
    elif destination == -1:
        candidates = random.sample(lane_map.roads, len(lane_map.roads))
    else:
        raise METSRError(
            "a car starting at a position must have a road or -1 as its destination"
        )
    for road in candidates:
        routes = []
        for lane, remaining in locations:
            if destination == -1 and road == lane.target_road:
                continue  # The car would already be there
            segments = client.query_route_between_roads(lane.target_road, road)
            if segments:
                roads = [s for s in segments if s in lane_map.roads]
                routes.append((lane, remaining, roads))
        if routes:
            return min(routes, key=lambda route: len(route[2]))
    start = locations[0][0].source_road
    raise METSRError(f"METS-R has no route from road {start} to {destination}")


def startTrip(client, vehicle_id, lane, remaining, route, length):
    """Create a private vehicle for METS-R to drive, at a location from `findRoute`."""
    client.generate_trip_between_roads(vehicle_id, lane.source_road, route[-1], length)
    # METS-R always starts trips at the beginning of a road, so move the vehicle along it.
    client.teleport_digital_twin_vehicle(
        vehicle_id,
        lane.segment,
        distance_to_segment_end=remaining,
        **{"connector_path_id" if lane.in_intersection else "lane_index": lane.index},
    )
    if not lane.in_intersection:
        # In an intersection, METS-R has already routed the vehicle via the target road,
        # and doesn't allow changing its route.
        client.update_vehicle_route(vehicle_id, route)
