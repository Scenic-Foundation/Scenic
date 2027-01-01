"""Simulator interface for METS-R Sim."""

import math
from os import PathLike
import random
from typing import Any

from scenic.core.object_types import Object
from scenic.core.scenarios import Scene
from scenic.core.simulators import Simulation, SimulationCreationError, Simulator
from scenic.core.vectors import Orientation, Vector
from scenic.domains.driving.roads import LinearElement, NetworkElement
from scenic.simulators.metsr.client import METSRClient, METSRError
from scenic.simulators.metsr.utils import (
    LaneMap,
    METSRLane,
    frontOffset,
    metsrToScenic,
    scenicHeading,
    scenicToMETSR,
)
from scenic.simulators.metsr.visualization import getViewerURL


class METSRSimulator(Simulator):
    """Connection to a METS-R server, which must already be running.

    Args:
        host: Host the server is running on.
        port: Port the server is listening on.
        timestep: Seconds per Scenic step.
        sim_timestep: Seconds per METS-R tick, as set when starting the server.
        xml_map: Path to the SUMO network of the map. Only needed if objects have roads as
            their destinations.
        verbose: Whether to print every message sent and received.
        render: Whether to stream the traffic to METS-R Vis, a map viewer in the browser.
            A link to it is printed. Frames are sent once per simulated second, or once per
            step if steps are longer.
        viz_port: Port for the viewer to connect to.
        map_name: Name of the map's files, to select the map in the viewer.
    """

    def __init__(
        self,
        host: str,
        port: int,
        timestep: float,
        sim_timestep: float,
        xml_map: str | PathLike | None = None,
        verbose: bool = False,
        render: bool = False,
        viz_port: int = 8080,
        map_name: str | None = None,
    ) -> None:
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
        self.render_interval = max(1, round(1 / timestep)) if render else None
        if render:
            stream_url = self.client.start_viz(
                viz_port,
                tick_interval=self.render_interval * self.ticks_per_step,
                step_size=sim_timestep,
            )
            print(f"METS-R Vis: {getViewerURL(stream_url, map_name)}")

    def createSimulation(
        self, scene: Scene, *, timestep: float | None, **kwargs: Any
    ) -> "METSRSimulation":
        if timestep is not None and timestep != self.timestep:
            raise ValueError("the METS-R timestep must be set with 'param timestep'")
        return METSRSimulation(
            scene,
            self.client,
            self.lane_map,
            self.ticks_per_step,
            self.render_interval,
            timestep=self.timestep,
            **kwargs,
        )

    def destroy(self) -> None:
        self.client.close()
        super().destroy()


class METSRSimulation(Simulation):
    # How many times to try creating a vehicle if METS-R picks unusable origin roads.
    MAX_TRIP_ATTEMPTS = 20

    providesOrientation = True

    def __init__(
        self,
        scene: Scene,
        client: METSRClient,
        lane_map: LaneMap,
        ticks_per_step: int,
        render_interval: int | None,
        **kwargs: Any,
    ) -> None:
        self.client = client
        self.lane_map = lane_map
        self.ticks_per_step = ticks_per_step
        self.render_interval = render_interval  # Steps between frames, if rendering
        self.next_vehicle_id = 0
        self.vehicle_ids = {}  # METS-R ID of each object
        self.front_offsets = {}  # frontOffset of each object
        self.vehicle_states = {}  # latest state of each object which hasn't arrived
        self.arrived = set()
        super().__init__(scene, **kwargs)

    def setup(self) -> None:
        self.client.reset()
        super().setup()

    def createObjectInSimulator(self, obj: Object) -> None:
        self.front_offsets[obj] = frontOffset(obj)
        try:
            if obj.origin is None:
                vehicle_id = self.createAtPosition(obj)
            else:
                vehicle_id = self.createInZone(obj)
        except (METSRError, ValueError) as e:
            raise SimulationCreationError(f"could not create {obj}: {e}") from e
        self.vehicle_ids[obj] = vehicle_id

    def createAtPosition(self, obj: Object) -> int:
        """Create a car at its Scenic position, returning its METS-R ID."""
        offset = self.front_offsets[obj]
        _, _, locations = locateFront(self.lane_map, obj, offset)
        # Make sure there is a route from this position before creating the vehicle.
        lane, remaining, route = findRoute(
            self.client, self.lane_map, locations, obj.destination
        )
        vehicle_id = self.newVehicleID()
        startTrip(self.client, vehicle_id, lane, remaining, route, obj.length)
        return vehicle_id

    def createInZone(self, obj: Object) -> int:
        """Create a car on a road METS-R picks in its zone, returning its METS-R ID."""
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

    def newVehicleID(self) -> int:
        vehicle_id = self.next_vehicle_id
        self.next_vehicle_id += 1
        return vehicle_id

    def step(self) -> None:
        self.client.tick(self.ticks_per_step)
        if self.render_interval and self.currentTime % self.render_interval == 0:
            self.client.render()

    def updateObjects(self) -> None:
        active = [obj for obj in self.objects if obj not in self.arrived]
        states = self.client.query_vehicle([self.vehicle_ids[obj] for obj in active])
        self.vehicle_states = dict(zip(active, states))
        super().updateObjects()

    def getProperties(self, obj: Object, properties: set[str]) -> dict[str, Any] | None:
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
        return dict(
            position=position,
            velocity=Vector(0, speed, 0).rotatedBy(heading),
            speed=speed,
            angularSpeed=0,
            angularVelocity=Vector(0, 0, 0),
            orientation=Orientation._fromHeading(heading),
        )


def locateFront(
    lane_map: LaneMap, obj: Object, offset: Vector
) -> tuple[float, Vector, list[tuple[METSRLane, float]]]:
    """Find where the front of an object is on METS-R's lanes, given its `frontOffset`.

    Returns:
        The Scenic heading of the object's lane, the METS-R position of its front, and the
        locations of the front from `LaneMap.locate`.
    """
    lane = lane_map.laneAt(obj.position, obj.heading)
    if lane is None:
        raise METSRError(f"METS-R's map has no lane near {obj.position}")
    heading = lane_map.headingAt(lane, obj.position)
    front = scenicToMETSR(obj.position, heading, offset)
    locations = lane_map.locate(front, lane)
    if not locations:
        raise METSRError(f"the front of the car is past the end of road {lane.segment}")
    return heading, front, locations


def findRoute(
    client: METSRClient,
    lane_map: LaneMap,
    locations: list[tuple[METSRLane, float | None]],
    destination: LinearElement | int,
) -> tuple[METSRLane, float | None, list[str]]:
    """Find a route to a destination from one of several locations in METS-R.

    Args:
        client: The client of METS-R.
        lane_map: The `LaneMap` of METS-R's map.
        locations: Lanes to start on, with the distances to their ends.
        destination: A road or lane of a Scenic network, or -1 for a random road.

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


def startTrip(
    client: METSRClient,
    vehicle_id: int,
    lane: METSRLane,
    remaining: float,
    route: list[str],
    length: float | None,
) -> None:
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
