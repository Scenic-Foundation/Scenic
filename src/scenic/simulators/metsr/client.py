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
