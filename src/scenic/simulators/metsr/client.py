"""Small client for the METS-R SIM WebSocket protocol.

This is the only module which knows the names of the fields METS-R sends and receives.
It covers just what the Scenic interface needs, using the same method names as the full
METS-R client, and supports only the current protocol
(messages with ``messageType`` and lower-case ``status`` fields).
"""

from dataclasses import dataclass
import json
import time
from typing import Optional, Tuple

from websockets.exceptions import ConnectionClosed, InvalidHandshake
from websockets.sync.client import connect

# Vehicle state METS-R uses for a private vehicle which has no trip.
_NO_TRIP = -1


class METSRError(RuntimeError):
    """METS-R rejected a request, stopped responding, or could not be reached."""


@dataclass(frozen=True)
class VehicleState:
    """State of one private vehicle."""

    id: int
    position: Tuple[float, float, float]  #: Middle of the front bumper, at road level.
    bearing: float  #: Degrees clockwise from North (+Y).
    speed: float  #: Meters per second.
    on_road: bool  #: Whether the vehicle is in traffic, on a road or a connector.
    queued_road: Optional[str]  #: Road the vehicle is waiting to enter, if any.
    has_trip: bool  #: False once the vehicle has reached its destination.
    segment: Optional[str]  #: Road or connector the vehicle is on, if it is in traffic.
    cosim_controlled: bool  #: Whether the co-simulator drives the vehicle, not METS-R.
    destination: Optional[str]  #: Road the vehicle is travelling to, if it has a trip.

    @property
    def arrived(self):
        return not self.has_trip and not self.on_road

    @property
    def stranded(self):
        """Whether the vehicle has a trip but is neither in traffic nor waiting to enter.

        METS-R reports success for a trip even if it picked an origin road which vehicles
        cannot depart from. Such a vehicle never moves.
        """
        return self.has_trip and not self.on_road and self.queued_road is None


@dataclass(frozen=True)
class CoSimPose:
    """Pose of a private vehicle which the co-simulator drives, to send to METS-R."""

    id: int  #: METS-R ID of the vehicle.
    position: Tuple[float, float, float]  #: Middle of the front bumper, at road level.
    bearing: float  #: Degrees clockwise from North (+Y).
    speed: float  #: Meters per second.
    segment: Optional[str] = None  #: Road or connector the vehicle is on, if known.


class METSRClient:
    """Connection to a METS-R server running in synchronized mode.

    METS-R accepts a single client at a time. All coordinates are those of the map file.

    Args:
        host: Host the server is running on.
        port: Port the server is listening on.
        connect_timeout: Seconds to keep trying to connect, as the server may be starting.
        timeout: Seconds to wait for a reply, or for the simulation to advance, before
            giving up and closing the connection.
        verbose: Whether to print every message sent and received.
    """

    # How long to wait for a step to be announced before asking for the current tick.
    _POLL_INTERVAL = 0.1

    def __init__(self, host, port, connect_timeout=30, timeout=60, verbose=False):
        self.timeout = timeout
        self.verbose = verbose
        self.current_tick = None  #: Number of ticks since the simulation was last reset.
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

    def close(self):
        self._socket.close()

    def reset(self):
        """Return to tick 0, removing all vehicles."""
        self.current_tick = self._request("reset")["tick"]

    def tick(self, step_num=1):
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

    def query_road(self, id=None):
        """Get the records of the given roads and connectors, in order.

        Connectors are METS-R's name for the ways through an intersection from one road to
        another. Without any IDs, returns a record with all ``roadIds`` and ``connectorIds``.
        """
        if id is None:
            return self._request("road")
        return self._request("road", data=id)["data"]

    def query_centerline(self, id, lane_index):
        """Get the records of the centerlines of the given roads and connectors, in order.

        For roads, ``centerline`` is that of the given lane, and is empty if there is no such
        lane. For connectors, ``centerlines`` has those of all their paths.
        """
        query = [
            dict(segmentId=segment, laneIndex=lane_index, transformCoordinates=True)
            for segment in id
        ]
        return self._request("centerLine", data=query)["data"]

    def query_route_between_roads(self, orig_road, dest_road):
        """Get the IDs of the roads and connectors on the shortest route between two roads.

        Returns `None` if there is no route.
        """
        query = dict(
            originRoadId=orig_road,
            destinationRoadId=dest_road,
            accessCategory="private_ev",  # The kind of vehicle that METS-R creates for trips
        )
        (record,) = self._request("routesBwRoads", data=[query])["data"]
        return record.get("segmentIds")

    def generate_trip(self, vehID, origin, destination, length):
        """Create a private vehicle travelling between two zones.

        METS-R picks the roads within the zones; it also picks the zone if the ID is not
        positive. It may pick a road which vehicles cannot depart from, without reporting an
        error: see `VehicleState.stranded`.
        """
        self._control(
            "generateTrip",
            f"create a trip from zone {origin} to zone {destination}",
            vehicleId=vehID,
            originZoneId=origin,
            destinationZoneId=destination,
            vehicleLength=length,
        )

    def generate_trip_between_roads(self, vehID, origin, destination, length):
        """Create a private vehicle travelling between two roads."""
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
        vehID,
        segment_id,
        distance_to_segment_end,
        lane_index=None,
        connector_path_id=None,
    ):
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

    def update_vehicle_route(self, vehID, route):
        """Set the roads a private vehicle will follow, starting with its current one."""
        self._control(
            "updateVehicleRoute",
            f"set the route of a vehicle to {route}",
            vehicleId=vehID,
            isPrivate=True,
            routeRoadIds=route,
        )

    def query_vehicle(self, id):
        """Get the `VehicleState` of each of the given private vehicles, in order."""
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

    def query_boundary_vehicle(self, boundary_dist):
        """Get the IDs of private vehicles METS-R drives just past the co-simulated region.

        These are on roads METS-R controls which start at the end of a co-simulated connector,
        with their fronts less than ``boundary_dist`` meters from the start of their lane.
        """
        reply = self._request("boundaryVehicle", boundaryDist=boundary_dist)  # Or raise
        records = reply["data"]  # One per car; empty if there are none
        return [r["vehicleId"] for r in records if r["isPrivate"]]  # No taxis or buses

    def query_on_road_vehicles(self, id):
        """Get the IDs of the private vehicles on the given roads and connectors."""
        if not id:
            return []
        records = self._request("onRoadVehicles", data=list(id))["data"]
        missing = [r["segmentId"] for r in records if r["status"] != "ok"]
        if missing:
            raise METSRError(f"METS-R has no roads or connectors with IDs {missing}")
        return [vehicle for r in records for vehicle in r["privateVehicleIds"]]

    def query_cosim_vehicle(self):
        """Get the IDs of private vehicles on the roads and connectors of the co-simulator.

        These are on roads handed over with `set_cosim_road`, or still on a connector
        touching one, so METS-R no longer drives them.
        """
        reply = self._request("coSimVehicle")
        records = reply["data"]
        return [r["vehicleId"] for r in records if r["isPrivate"]]

    def set_cosim_road(self, id):
        """Hand roads over to the co-simulator, along with the connectors touching them.

        Returns:
            The IDs of the roads which METS-R cannot hand over yet, for example because a
            vehicle is entering one. They can be requested again on a later tick.
        """
        return self._control_roads("setCoSimRoad", "hand over", id)  # See _control_roads

    def release_cosim_road(self, id):
        """Give roads back to METS-R from the co-simulator.

        Returns:
            The IDs of the roads which METS-R cannot take back yet. They can be released
            again on a later tick.
        """
        return self._control_roads("releaseCoSimRoad", "take back", id)  # Same replies

    def initialize_cosim_vehicle(
        self, vehID, position, bearing, speed, destination, length
    ):
        """Create a private vehicle on a road or connector given to the co-simulator.

        METS-R picks the lane from the position, which is the middle of the front bumper,
        and from the bearing. It rejects a position where the vehicle overlaps another.
        """
        x, y, z = position  # Map coordinates, as in `VehicleState`
        self._control(
            "initializeCoSimVeh",  # Creates the vehicle already under co-simulation
            f"create a vehicle at {position}",  # Completes the error message
            vehicleId=vehID,  # A new ID: METS-R rejects one which is in use
            isPrivate=True,  # METS-R creates only private vehicles this way
            x=x,  # Front of the vehicle, as for all METS-R positions
            y=y,  # Front of the vehicle, as for all METS-R positions
            z=z,  # Height of the road; METS-R uses 0 if it is missing
            bearing=bearing,  # Degrees clockwise from North
            speed=speed,  # Meters per second; METS-R rejects negative speeds
            transformCoordinates=True,  # Positions are in map coordinates, as elsewhere
            destinationRoadId=destination,  # Must be a road with a METS-R zone
            vehicleLength=length,  # Meters, as for trips
        )

    def teleport_cosim_vehicle(self, poses):
        """Update METS-R's record of vehicles which the co-simulator drives.

        The segment of each `CoSimPose` decides what METS-R does with the vehicle:

        * `None`: it keeps the vehicle on the road or connector it has on record.
        * A road or connector the co-simulator controls: it moves the vehicle there.
        * A road METS-R controls: it takes the vehicle back, and drives it from then on.

        Vehicles which METS-R drives are rejected unless the segment is one of its roads.

        Returns:
            For each pose, in order, whether METS-R took the vehicle back.
        """
        records = [  # One record per vehicle, in the order of the poses
            dict(
                vehicleId=pose.id,  # Vehicle created by this client
                isPrivate=True,  # Scenic creates only private vehicles
                x=pose.position[0],  # Front of the vehicle, as for all METS-R positions
                y=pose.position[1],  # Front of the vehicle, as for all METS-R positions
                z=pose.position[2],  # Height of the road
                bearing=pose.bearing,  # Degrees clockwise from North
                speed=pose.speed,  # Meters per second; kept when METS-R takes it back
                transformCoordinates=True,  # Positions are in map coordinates
                segmentId=pose.segment,  # Sent as null if `None`, which METS-R ignores
            )
            for pose in poses  # Every vehicle is updated in a single request
        ]
        ids = [pose.id for pose in poses]  # To name the vehicles in errors
        # Raises an error if METS-R rejects any pose, for example for a vehicle it drives.
        results = self._control_vehicles("teleportCoSimVeh", "update", ids, records)
        # METS-R's "controlMode" only repeats the request, so check the release itself.
        return [result["releasedFromCoSim"] for result in results]

    def reach_dest(self, id):
        """Tell METS-R that private vehicles have reached their destinations.

        METS-R cannot see vehicles arrive on roads which the co-simulator controls.
        """
        records = [dict(vehicleId=vehicle, isPrivate=True) for vehicle in id]  # One each
        self._control_vehicles("reachDest", "end the trips of", id, records)  # Or raise

    def control_vehicle(self, vehID, acc):
        """Set the accelerations of private vehicles for the next tick, in m/s².

        This overrides METS-R's car-following model for that tick.
        """
        records = [
            dict(vehicleId=vehicle, isPrivate=True, acceleration=value)
            for vehicle, value in zip(vehID, acc)
        ]
        self._control_vehicles("controlVeh", "set the acceleration of", vehID, records)

    @staticmethod
    def _parse_vehicle(record):
        return VehicleState(
            id=record["vehicleId"],
            position=(record["x"], record["y"], record["z"]),
            bearing=record["bearing"],
            speed=record["speed"],
            on_road=record["onRoad"] or record["onConnector"],
            queued_road=record.get("queuedRoadId"),
            has_trip=record["state"] != _NO_TRIP,
            segment=record.get("segmentId"),  # Missing unless on a road or connector
            cosim_controlled=record.get("controlMode") == "cosim",  # Missing if queued
            destination=record.get("destinationRoadId"),  # None if there is no trip
        )

    @staticmethod
    def _connect(uri, timeout):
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
    def _is_announcement(message):
        """Whether a message announces a finished step, instead of replying to a request."""
        return (
            message["messageType"] == "step"
            and message["status"] == "ok"
            and "targetTick" not in message
        )

    def _control(self, message_type, description, **record):
        """Send a request with a single record, raising an error if it fails."""
        (result,) = self._request(message_type, data=[record])["data"]
        if result["status"] != "ok":
            reason = result.get("message", "no reason given; see the METS-R log")
            raise METSRError(f"METS-R could not {description}: {reason}")

    def _control_roads(self, message_type, action, roads):
        """Send a request about roads, returning those which METS-R refused for now."""
        records = self._request(message_type, data=list(roads))["data"]  # One per road
        blocked = []  # Roads to request again on a later tick
        for record in records:  # Every record names its road
            road = record["roadId"]  # Present whether the record succeeded or not
            if record["status"] == "ok":  # Handed over or taken back
                continue  # Nothing more to do for this road
            if record.get("retryable", False):  # For example, a vehicle is entering it
                blocked.append(road)  # The caller decides when to ask again
                continue  # Not an error
            # METS-R will never accept this road, for example if it doesn't exist.
            reason = record.get("message", "no reason given; see the METS-R log")
            raise METSRError(f"METS-R could not {action} road {road}: {reason}")  # Stop
        return blocked  # Empty if METS-R accepted every road

    def _control_vehicles(self, message_type, description, ids, records):
        """Send a request with a record per vehicle, raising an error if any fail."""
        if not records:  # METS-R rejects some requests which have no records
            return []  # There is nothing to do or to report
        results = self._request(message_type, data=records)["data"]  # In request order
        failed = {  # Reason for each vehicle whose record failed
            # Failed records give the reason in "message", like those of `_control`.
            vehicle: result.get("message", "no reason given; see the METS-R log")
            for vehicle, result in zip(ids, results)  # Successes may not name the vehicle
            if result["status"] != "ok"  # Failures have the status "error"
        }
        if failed:  # METS-R has still applied the other records
            raise METSRError(f"METS-R could not {description} vehicles: {failed}")  # Stop
        return results  # So that callers can read other fields

    def _request(self, message_type, **fields):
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

    def _receive(self, timeout):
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
    def _closed_error(error):
        reason = error.rcvd.reason if error.rcvd else ""
        return METSRError(f"METS-R connection closed: {reason or error}")
