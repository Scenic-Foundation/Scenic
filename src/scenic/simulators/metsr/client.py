"""Small client for the METS-R SIM WebSocket protocol.

This is the only module which knows the names of the fields METS-R sends and receives. Its
methods have the same names as in the full METS-R client.
"""

from dataclasses import dataclass
import json
import time
from typing import Any

from websockets.exceptions import ConnectionClosed, InvalidHandshake
from websockets.sync.client import ClientConnection, connect

from scenic.simulators.metsr.visualization import ViewerStream

# Vehicle state METS-R uses for a private vehicle which has no trip.
_NO_TRIP = -1


class METSRError(RuntimeError):
    """METS-R rejected a request, stopped responding, or could not be reached."""


@dataclass(frozen=True)
class VehicleState:
    """State of one private vehicle."""

    id: int
    position: tuple[float, float, float]  #: Middle of the front bumper, at road level.
    bearing: float  #: Degrees clockwise from North (+Y).
    speed: float  #: Meters per second.
    on_road: bool  #: Whether the vehicle is in traffic, on a road or a connector.
    queued_road: str | None  #: Road the vehicle is waiting to enter, if any.
    has_trip: bool  #: False once the vehicle has reached its destination.
    segment: str | None  #: Road or connector the vehicle is on, if it is in traffic.
    cosim_controlled: bool  #: Whether the co-simulator drives the vehicle, not METS-R.
    destination: str | None  #: Road the vehicle is travelling to, if it has a trip.

    @property
    def arrived(self) -> bool:
        return not self.has_trip and not self.on_road

    @property
    def stranded(self) -> bool:
        """Whether the vehicle has a trip but will never move.

        METS-R can pick an origin road which vehicles cannot depart from, without
        reporting an error.
        """
        return self.has_trip and not self.on_road and self.queued_road is None


@dataclass(frozen=True)
class CoSimPose:
    """Pose of a private vehicle which the co-simulator drives, to send to METS-R."""

    id: int  #: METS-R ID of the vehicle.
    position: tuple[float, float, float]  #: Middle of the front bumper, at road level.
    bearing: float  #: Degrees clockwise from North (+Y).
    speed: float  #: Meters per second.
    segment: str | None = None  #: Road or connector the vehicle is on, if known.


class METSRClient:
    """Connection to a METS-R server running in synchronized mode.

    METS-R accepts a single client at a time. All coordinates are those of the map file.

    Args:
        host: Host the server is running on.
        port: Port the server is listening on.
        connect_timeout: Seconds to keep trying to connect.
        timeout: Seconds to wait for a reply, or for the simulation to advance.
        verbose: Whether to print every message sent and received.
    """

    # How long to wait for a step to be announced before asking for the current tick.
    _POLL_INTERVAL = 0.1

    def __init__(
        self,
        host: str,
        port: int,
        connect_timeout: float = 30,
        timeout: float = 60,
        verbose: bool = False,
    ) -> None:
        self.timeout = timeout
        self.verbose = verbose
        self.current_tick = None  #: Number of ticks since the simulation was last reset.
        self._viewer_stream = None
        self._viewer_roads = []  # Roads which had vehicles in the last frame
        self._socket = self._connect(f"ws://{host}:{port}", connect_timeout)
        try:
            # METS-R does not always greet a client which reconnects, so rather than wait
            # for a greeting we ask for the tick, which is negative until METS-R is ready.
            deadline = time.monotonic() + timeout
            while (tick := self._request("tick")["tick"]) < 0:
                if time.monotonic() > deadline:
                    raise METSRError("METS-R did not finish starting")
                time.sleep(self._POLL_INTERVAL)
            self.current_tick = tick
        except BaseException:
            self.close()
            raise

    def close(self) -> None:
        self.stop_viz()
        self._socket.close()

    def reset(self) -> None:
        """Return to tick 0, removing all vehicles."""
        self.current_tick = self._request("reset")["tick"]

    def tick(self, step_num: int = 1) -> None:
        """Advance the simulation, returning once all the ticks have finished."""
        target = self._request("step", tick=self.current_tick, tickCount=step_num)[
            "targetTick"
        ]
        deadline = time.monotonic() + self.timeout
        while self.current_tick != target:
            message = self._receive(self._POLL_INTERVAL)
            if message is None:
                # METS-R stops announcing steps to us if another client tries to connect,
                # although the simulation still advances.
                tick = self._request("tick")["tick"]
            elif self._is_announcement(message):
                tick = message["tick"]
            else:
                continue
            if self.current_tick < tick <= target:
                self.current_tick = tick
                deadline = time.monotonic() + self.timeout
            elif time.monotonic() > deadline:
                self.close()
                raise METSRError(
                    f"METS-R stopped at tick {self.current_tick} (expected {target})"
                )

    def query_road(self, id: list[str] | None = None) -> dict | list[dict]:
        """Query the records of the given roads and connectors, in order.

        Connectors are METS-R's name for the ways through an intersection from one road to
        another. Without any IDs, returns a record with all ``roadIds`` and ``connectorIds``.
        """
        if id is None:
            return self._request("road")
        return self._request("road", data=id)["data"]

    def query_centerline(self, id: list[str], lane_index: int) -> list[dict]:
        """Query the centerlines of the given roads and connectors, in order.

        Records of roads have the ``centerline`` of the given lane, empty if there is no
        such lane. Those of connectors have the ``centerlines`` of all their paths.
        """
        query = [
            dict(segmentId=segment, laneIndex=lane_index, transformCoordinates=True)
            for segment in id
        ]
        return self._request("centerLine", data=query)["data"]

    def query_route_between_roads(
        self, orig_road: str, dest_road: str
    ) -> list[str] | None:
        """Query the segments on the shortest route between two roads, if there is one."""
        query = dict(
            originRoadId=orig_road,
            destinationRoadId=dest_road,
            accessCategory="private_ev",  # The kind of vehicle that METS-R creates for trips
        )
        (record,) = self._request("routesBwRoads", data=[query])["data"]
        return record.get("segmentIds")

    def generate_trip(
        self, vehID: int, origin: int, destination: int, length: float
    ) -> None:
        """Create a private vehicle travelling between two zones.

        METS-R picks the roads within the zones; it also picks the zone if the ID is not
        positive. The vehicle may be unable to depart: see `VehicleState.stranded`.
        """
        self._control(
            "generateTrip",
            f"create a trip from zone {origin} to zone {destination}",
            vehicleId=vehID,
            originZoneId=origin,
            destinationZoneId=destination,
            vehicleLength=length,
        )

    def generate_trip_between_roads(
        self, vehID: int, origin: str, destination: str, length: float | None
    ) -> None:
        """Create a private vehicle travelling between two roads.

        METS-R uses its default length if it is `None`.
        """
        self._control(
            "generateTripsByRoad",
            f"create a trip from road {origin} to road {destination}",
            vehicleId=vehID,
            originRoadId=origin,
            destinationRoadId=destination,
            vehicleLength=length,
        )

    def teleport_digital_twin_vehicle(
        self,
        vehID: int,
        segment_id: str,
        distance_to_segment_end: float,
        lane_index: int | None = None,
        connector_path_id: int | None = None,
    ) -> None:
        """Move the front of a private vehicle to a point on a road or connector.

        The lane index is required for roads, and the path ID for connectors. METS-R doesn't
        check whether there is already a vehicle at that point.
        """
        self._control(
            "teleportDigitalTwinVeh",
            f"place a vehicle on {segment_id}",
            vehicleId=vehID,
            isPrivate=True,
            positionType="segment",
            segmentId=segment_id,
            distanceToSegmentEnd=distance_to_segment_end,
            laneIndex=lane_index,
            connectorPathId=connector_path_id,
        )

    def update_vehicle_route(self, vehID: int, route: list[str]) -> None:
        """Set the roads a private vehicle will follow, starting with its current one."""
        self._control(
            "updateVehicleRoute",
            f"set the route of a vehicle to {route}",
            vehicleId=vehID,
            isPrivate=True,
            routeRoadIds=route,
        )

    def query_vehicle(self, id: list[int]) -> list[VehicleState]:
        """Query the `VehicleState` of each of the given private vehicles, in order."""
        if not id:
            return []
        query = [
            dict(vehicleId=vehicle, isPrivate=True, transformCoordinates=True)
            for vehicle in id
        ]
        records = self._request("vehicle", data=query)["data"]
        # Only the records of missing vehicles have a status.
        missing = [r["vehicleId"] for r in records if r.get("status", "ok") != "ok"]
        if missing:
            raise METSRError(f"METS-R has no private vehicles with IDs {missing}")
        states = {record["vehicleId"]: self._parse_vehicle(record) for record in records}
        return [states[vehicle] for vehicle in id]

    def query_boundary_vehicle(self, boundary_dist: float) -> list[int]:
        """Query the IDs of private vehicles METS-R drives just past co-simulated roads.

        Their fronts are less than ``boundary_dist`` meters along a road which starts at
        the end of a co-simulated connector.
        """
        reply = self._request("boundaryVehicle", boundaryDist=boundary_dist)
        records = reply["data"]
        return [r["vehicleId"] for r in records if r["isPrivate"]]

    def query_on_road_vehicles(self, id: list[str]) -> list[int]:
        """Query the IDs of the private vehicles on the given roads and connectors."""
        if not id:
            return []
        records = self._request("onRoadVehicles", data=list(id))["data"]
        missing = [r["segmentId"] for r in records if r["status"] != "ok"]
        if missing:
            raise METSRError(f"METS-R has no roads or connectors with IDs {missing}")
        return [vehicle for r in records for vehicle in r["privateVehicleIds"]]

    def query_cosim_vehicle(self) -> list[int]:
        """Query the IDs of private vehicles on co-simulated roads and connectors."""
        reply = self._request("coSimVehicle")
        records = reply["data"]
        return [r["vehicleId"] for r in records if r["isPrivate"]]

    def set_cosim_road(self, id: list[str]) -> list[str]:
        """Hand roads over to the co-simulator, along with the connectors touching them.

        Returns:
            The roads METS-R cannot hand over yet, for example because a vehicle is
            entering one. They can be requested again on a later tick.
        """
        return self._control_roads("setCoSimRoad", "hand over", id)

    def release_cosim_road(self, id: list[str]) -> list[str]:
        """Give roads back to METS-R from the co-simulator.

        Returns:
            The roads METS-R cannot take back yet. They can be released again on a later
            tick.
        """
        return self._control_roads("releaseCoSimRoad", "take back", id)

    def initialize_cosim_vehicle(
        self,
        vehID: int,
        position: tuple[float, float, float],
        bearing: float,
        speed: float,
        destination: str,
        length: float | None,
    ) -> None:
        """Create a private vehicle on a road or connector given to the co-simulator.

        METS-R picks the lane from the position and bearing, which are as in
        `VehicleState`. It rejects a position where the vehicle overlaps another, and a
        destination road without a zone. It uses its default length if it is `None`.
        """
        x, y, z = position
        self._control(
            "initializeCoSimVeh",
            f"create a vehicle at {position}",
            vehicleId=vehID,
            isPrivate=True,
            x=x,
            y=y,
            z=z,
            bearing=bearing,
            speed=speed,
            transformCoordinates=True,
            destinationRoadId=destination,
            vehicleLength=length,
        )

    def teleport_cosim_vehicle(self, poses: list[CoSimPose]) -> list[bool]:
        """Update METS-R's record of vehicles which the co-simulator drives.

        The segment of each `CoSimPose` decides what METS-R does with the vehicle:

        * `None`: it keeps the vehicle on the road or connector it has on record.
        * A road or connector the co-simulator controls: it moves the vehicle there.
        * A road METS-R controls: it takes the vehicle back, and drives it from then on.

        Vehicles which METS-R drives are rejected unless the segment is one of its roads.

        Returns:
            For each pose, in order, whether METS-R took the vehicle back.
        """
        records = [
            dict(
                vehicleId=pose.id,
                isPrivate=True,
                x=pose.position[0],
                y=pose.position[1],
                z=pose.position[2],
                bearing=pose.bearing,
                speed=pose.speed,
                transformCoordinates=True,
                segmentId=pose.segment,
            )
            for pose in poses
        ]
        ids = [pose.id for pose in poses]
        results = self._control_vehicles("teleportCoSimVeh", "update", ids, records)
        # METS-R's "controlMode" only repeats the request, so check the release itself.
        return [result["releasedFromCoSim"] for result in results]

    def reach_dest(self, id: list[int]) -> None:
        """Tell METS-R that private vehicles have reached their destinations.

        METS-R cannot see vehicles arrive on roads which the co-simulator controls.
        """
        records = [dict(vehicleId=vehicle, isPrivate=True) for vehicle in id]
        self._control_vehicles("reachDest", "end the trips of", id, records)

    def control_vehicle(self, vehID: list[int], acc: list[float]) -> None:
        """Set the accelerations of private vehicles for the next tick, in m/s².

        This overrides METS-R's car-following model for that tick.
        """
        records = [
            dict(vehicleId=vehicle, isPrivate=True, acceleration=value)
            for vehicle, value in zip(vehID, acc)
        ]
        self._control_vehicles("controlVeh", "set the acceleration of", vehID, records)

    def start_viz(
        self,
        server_port: int,
        host: str = "127.0.0.1",
        tick_interval: int = 1,
        step_size: float = 0.1,
    ) -> str:
        """Start a stream which METS-R Vis can show, returning its address.

        Frames are only sent by `render`.

        Args:
            server_port: Port for the viewer to connect to.
            host: Host for the viewer to connect to.
            tick_interval: Ticks between calls to `render`.
            step_size: Seconds per tick.
        """
        self.stop_viz()
        roads = sorted(self.query_road()["roadIds"])
        self._viewer_stream = ViewerStream(
            host, server_port, roads, tick_interval, step_size
        )
        return self._viewer_stream.url

    def render(self) -> None:
        """Send all vehicles, and the roads they are on, to the viewers.

        If no viewer is connected, this does nothing.
        """
        if self._viewer_stream is None or not self._viewer_stream.hasViewers():
            return
        fleet = self._request("onRoadVehicles")
        private = set(fleet["privateVehicleIds"])
        public = set(fleet["publicVehicleIds"])
        # METS-R may not list the vehicles which the co-simulator drives as on a road.
        for record in self._request("coSimVehicle")["data"]:
            (private if record["isPrivate"] else public).add(record["vehicleId"])
        # The viewer uses METS-R's internal coordinates, not those of the map file.
        query = [
            dict(vehicleId=vehicle, isPrivate=is_private, transformCoordinates=False)
            for vehicles, is_private in ((private, True), (public, False))
            for vehicle in sorted(vehicles)
        ]
        vehicles = self._request("vehicle", data=query)["data"]

        active = [
            record["segmentId"]
            for record in self._request("activeRoads")["data"]
            if record["segmentType"] == "road"
        ]
        # Include roads which have just emptied, so that the viewer clears them.
        roads = sorted({*active, *self._viewer_roads})
        self._viewer_roads = active
        records = self.query_road(roads) if roads else []
        self._viewer_stream.send(self.current_tick, vehicles, records)

    def stop_viz(self) -> None:
        """Stop the stream, if there is one."""
        if self._viewer_stream is not None:
            self._viewer_stream.close()
            self._viewer_stream = None

    @staticmethod
    def _parse_vehicle(record: dict) -> VehicleState:
        # METS-R leaves out the fields read with `get` when they don't apply.
        return VehicleState(
            id=record["vehicleId"],
            position=(record["x"], record["y"], record["z"]),
            bearing=record["bearing"],
            speed=record["speed"],
            on_road=record["onRoad"] or record["onConnector"],
            queued_road=record.get("queuedRoadId"),
            has_trip=record["state"] != _NO_TRIP,
            segment=record.get("segmentId"),
            cosim_controlled=record.get("controlMode") == "cosim",
            destination=record.get("destinationRoadId"),
        )

    @staticmethod
    def _connect(uri: str, timeout: float) -> ClientConnection:
        deadline = time.monotonic() + timeout
        while True:
            try:
                # Pongs can be late when METS-R is busy; we have our own timeouts instead.
                return connect(uri, max_size=None, ping_timeout=None)
            except (OSError, EOFError, InvalidHandshake) as e:
                if time.monotonic() > deadline:
                    raise METSRError(f"could not connect to METS-R at {uri}: {e}") from e
                time.sleep(0.5)

    @staticmethod
    def _is_announcement(message: dict) -> bool:
        """Whether a message announces a finished step, instead of replying to a request."""
        return (
            message["messageType"] == "step"
            and message["status"] == "ok"
            and "targetTick" not in message
        )

    def _control(self, message_type: str, description: str, **record: Any) -> None:
        """Send a request with a single record, raising an error if it fails."""
        (result,) = self._request(message_type, data=[record])["data"]
        if result["status"] != "ok":
            reason = result.get("message", "no reason given; see the METS-R log")
            raise METSRError(f"METS-R could not {description}: {reason}")

    def _control_roads(
        self, message_type: str, action: str, roads: list[str]
    ) -> list[str]:
        """Send a request about roads, returning those which METS-R refused for now."""
        records = self._request(message_type, data=list(roads))["data"]
        blocked = []
        for record in records:
            road = record["roadId"]
            if record["status"] == "ok":
                continue
            if record.get("retryable", False):
                blocked.append(road)
                continue
            # METS-R will never accept this road, for example if it doesn't exist.
            reason = record.get("message", "no reason given; see the METS-R log")
            raise METSRError(f"METS-R could not {action} road {road}: {reason}")
        return blocked

    def _control_vehicles(
        self, message_type: str, description: str, ids: list[int], records: list[dict]
    ) -> list[dict]:
        """Send a request with a record per vehicle, raising an error if any fail.

        METS-R still applies the records which didn't fail.
        """
        # METS-R rejects some requests which have no records.
        if not records:
            return []
        results = self._request(message_type, data=records)["data"]
        # Results are in the order of the request, and may not name the vehicle.
        failed = {
            vehicle: result.get("message", "no reason given; see the METS-R log")
            for vehicle, result in zip(ids, results)
            if result["status"] != "ok"
        }
        if failed:
            raise METSRError(f"METS-R could not {description} vehicles: {failed}")
        return results

    def _request(self, message_type: str, **fields: Any) -> dict:
        """Send a request and return its reply, which may have failures in its records."""
        request = json.dumps({"messageType": message_type, **fields})
        if self.verbose:
            print(f"METS-R < {request}")
        try:
            self._socket.send(request)
        except ConnectionClosed as e:
            raise self._closed_error(e) from e

        deadline = time.monotonic() + self.timeout
        while True:
            reply = self._receive(max(0, deadline - time.monotonic()))
            if reply is None:
                # Close, so that a late reply can't be mistaken for that of a later request.
                self.close()
                raise METSRError(f"METS-R did not reply to '{message_type}'")
            if self._is_announcement(reply):
                continue
            if reply["messageType"] in (message_type, "error"):
                break
        if reply["status"] == "error" and "data" not in reply:
            reason = reply.get("message", "no reason given; see the METS-R log")
            raise METSRError(f"METS-R rejected '{message_type}': {reason}")
        return reply

    def _receive(self, timeout: float) -> dict | None:
        """Get the next message, or `None` if there isn't one in time."""
        try:
            text = self._socket.recv(timeout=timeout)
        except TimeoutError:
            return None
        except ConnectionClosed as e:
            raise self._closed_error(e) from e
        if self.verbose:
            print(f"METS-R > {text}")
        return json.loads(text)

    @staticmethod
    def _closed_error(error: ConnectionClosed) -> METSRError:
        reason = error.rcvd.reason if error.rcvd else ""
        return METSRError(f"METS-R connection closed: {reason or error}")
