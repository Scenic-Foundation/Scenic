"""Live stream of METS-R's traffic to METS-R Vis, a map viewer which runs in a browser.

The viewer connects to a WebSocket server in the Scenic process, which sends it a manifest
and then one frame at a time. Both use version 8 of METS-R's binary trajectory format, the
latest which the hosted viewer accepts.
"""

import json
import logging
import struct
import threading
from typing import Any
import urllib.parse

from websockets.exceptions import ConnectionClosed
from websockets.sync.server import ServerConnection, serve

VIEWER_URL = "https://engineering.purdue.edu/HSEES/METSRVis/"

#: The viewer's ID of each map, by the name of its files.
VIEWER_MAPS = {
    "Town01": 4,
    "Town02": 5,
    "Town03": 6,
    "Town04": 7,
    "Town05": 8,
    "Town06": 9,
    "Town07": 10,
    "Town10": 11,
    "Town12": 14,
}

_MAGIC = b"MRTB"
_VERSION = 8

# Positions are sent as integers, in units of 1e-7 degrees (about 1 cm).
_COORD_SCALE = 10_000_000

# Type ID of each group of vehicles, in the order in which frames have them.
_VEHICLE_GROUPS = {
    "vehicle": 0,
    "ev_private": 1,
    "ev_occupied": 2,
    "ev_relocation": 3,
    "ev_charging": 4,
    "ev_attack": 6,
    "bus": 5,
}

# Browsers may first connect without a request, to ask the user for permission. Only the
# library's log would show it, as an error.
_logger = logging.getLogger(__name__)
_logger.setLevel(logging.CRITICAL)

# METS-R's vehicle classes and states.
_GAS_CAR, _TAXI, _BUS, _ELECTRIC_CAR = range(4)
_OCCUPIED, _CHARGING = 1, 4

_TRIP_COUNTS = (
    "matchedRequests",
    "matchedPassengers",
    "pickupRequests",
    "pickupPassengers",
    "dropoffRequests",
    "dropoffPassengers",
)


class ViewerStream:
    """WebSocket server which sends frames to every viewer connected to it.

    Args:
        host: Host to listen on.
        port: Port to listen on.
        roads: IDs of all METS-R's roads, sorted.
        tick_interval: METS-R ticks between frames.
        step_size: Seconds per METS-R tick.
    """

    def __init__(
        self, host: str, port: int, roads: list[str], tick_interval: int, step_size: float
    ) -> None:
        self.url = f"ws://{host}:{port}"
        self._tick_interval = tick_interval
        self._road_indices = {road: index for index, road in enumerate(roads)}
        self._manifest = json.dumps(
            {
                "type": "manifest",
                "manifest": buildManifest(roads, tick_interval, step_size),
            }
        )
        self._last_tick = -1
        self._viewers = []
        self._lock = threading.Lock()  # Each viewer has a thread, which updates the list
        self._server = serve(self._serveViewer, host, port, logger=_logger)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()

    def hasViewers(self) -> bool:
        with self._lock:
            return bool(self._viewers)

    def send(self, tick: int, vehicles: list[dict], roads: list[dict]) -> None:
        """Send every viewer a frame with the given METS-R records."""
        chunk = {
            "file": f"stream-{tick}.bin",
            "firstTick": tick,
            "lastTick": tick,
            "tickCount": 1,
            "vehicleCount": len(vehicles),
            "closed": True,
        }
        messages = [
            json.dumps({"type": "chunkMeta", "chunk": chunk}),
            encodeFrame(tick, self._tick_interval, vehicles, roads, self._road_indices),
        ]
        if tick < self._last_tick:  # A new simulation has started
            messages = [json.dumps({"type": "reset"}), self._manifest, *messages]
        self._last_tick = tick

        with self._lock:
            viewers = list(self._viewers)
        for viewer in viewers:
            try:
                for message in messages:
                    viewer.send(message)
            except ConnectionClosed:
                pass  # Its thread removes it from the list

    def close(self) -> None:
        self._server.shutdown()
        with self._lock:
            viewers = list(self._viewers)
        for viewer in viewers:
            viewer.close()

    def _serveViewer(self, viewer: ServerConnection) -> None:
        """Keep a viewer in the list until it disconnects."""
        try:
            viewer.send(self._manifest)
            with self._lock:
                self._viewers.append(viewer)
            for _ in viewer:
                pass  # Viewers have nothing to tell us
        except ConnectionClosed:
            pass
        finally:
            with self._lock:
                if viewer in self._viewers:
                    self._viewers.remove(viewer)


def getViewerURL(
    stream_url: str, map_name: str | None = None, vehicle_id: int | None = None
) -> str:
    """Get the address at which the hosted viewer shows a stream.

    Args:
        stream_url: Address of the `ViewerStream`.
        map_name: Name of the map's files. The viewer does not have every map.
        vehicle_id: METS-R ID of a private vehicle to select, if any.
    """
    query = {"StreamURL": stream_url}
    if map_name in VIEWER_MAPS:
        query["Map"] = VIEWER_MAPS[map_name]
    if vehicle_id is not None:
        query["VehicleID"] = vehicle_id
        query["VehicleType"] = _VEHICLE_GROUPS["ev_private"]
    return f"{VIEWER_URL}?{urllib.parse.urlencode(query)}"


def buildManifest(
    roads: list[str], tick_interval: int, step_size: float
) -> dict[str, Any]:
    """Build the description of the stream which viewers need before the first frame."""
    return {
        "format": "metsr-trajectory-binary",
        "version": _VERSION,
        "byteOrder": "bigEndian",
        "chunkMagic": _MAGIC.decode("ascii"),
        "coordScale": _COORD_SCALE,
        "initialX": 0.0,
        "initialY": 0.0,
        "stepSize": step_size,
        "tickInterval": tick_interval,
        "linkSnapshotInterval": 1,
        "chunkTickLimit": 1,
        "chunks": [],
        "activeChunk": None,
        "roadIdDictionary": roads,
        "zoneDictionary": [],
        "chargingStationDictionary": [],
        "busRouteDictionary": [],
        "vehicleTypes": _VEHICLE_GROUPS,
        "frameGroups": [*_VEHICLE_GROUPS, "link", "zone", "chargingStation"],
        "sparseFrameGroups": ["zone", "chargingStation"],
        "sparseFrameGroupMode": "initialFullFrameThenChangedRecordsAndRemovedIds",
    }


def encodeFrame(
    tick: int,
    tick_interval: int,
    vehicles: list[dict],
    roads: list[dict],
    road_indices: dict[str, int],
) -> bytes:
    """Encode the state of METS-R at one tick.

    Args:
        tick: The tick.
        tick_interval: METS-R ticks between frames.
        vehicles: METS-R's records of the vehicles, in its internal coordinates.
        roads: METS-R's records of the roads.
        road_indices: Position of each road in the manifest's dictionary.
    """
    groups = {group: [] for group in _VEHICLE_GROUPS}
    energy = {_GAS_CAR: 0, _TAXI: 0, _BUS: 0, _ELECTRIC_CAR: 0}
    for vehicle in vehicles:
        groups[_vehicleGroup(vehicle)].append(vehicle)
        energy[vehicle["vehicleClass"]] += _get(vehicle, "totalEnergyConsumed")
    speeds = [vehicle["speed"] for vehicle in vehicles]
    electric = (energy[_ELECTRIC_CAR], energy[_TAXI], energy[_BUS])

    data = bytearray(_MAGIC)
    data += struct.pack(">2i2d", _VERSION, _COORD_SCALE, 0, 0)
    data += struct.pack(">3i", tick_interval, 1, tick)
    for name in (*_TRIP_COUNTS, "leftRequests", "leftPassengers"):
        data += struct.pack(">i", sum(_get(vehicle, name) for vehicle in vehicles))
    mean_speed = sum(speeds) / len(speeds) if speeds else 0
    data += struct.pack(">fi4f", sum(electric), len(vehicles), mean_speed, *electric)

    for group, members in groups.items():
        data += struct.pack(">i", len(members))
        for vehicle in members:
            data += _encodeVehicle(group, vehicle)

    data += struct.pack(">i", len(roads))
    for road in roads:
        data += struct.pack(
            ">2ififii",
            road_indices[road["segmentId"]],
            road["vehicleCount"],
            road["speed"],
            road["flow"],
            road["energyConsumed"],
            road["parkingCapacity"],
            road["parkedVehicleCount"],
        )

    # No zones or charging stations, either changed or removed.
    data += struct.pack(">4i", 0, 0, 0, 0)
    return bytes(data)


def _vehicleGroup(vehicle: dict) -> str:
    """Get the group which a vehicle belongs to in a frame."""
    vehicle_class, state = vehicle["vehicleClass"], vehicle["state"]
    if vehicle_class == _GAS_CAR:
        return "vehicle"
    if vehicle_class == _BUS:
        return "bus"
    if state == _CHARGING:
        return "ev_charging"
    if vehicle_class == _ELECTRIC_CAR:
        return "ev_private"
    return "ev_occupied" if state == _OCCUPIED else "ev_relocation"


def _encodeVehicle(group: str, vehicle: dict) -> bytes:
    """Encode a vehicle, whose fields depend on its group."""
    data = struct.pack(">i", vehicle["vehicleId"])
    if group == "bus":
        data += struct.pack(">i", _get(vehicle, "routeId", -1))
    data += _encodePoints(vehicle, "prevX", "prevY", "x", "y")
    data += struct.pack(">2f", vehicle["bearing"], vehicle["speed"])
    if group == "vehicle":
        data += _encodePoints(vehicle, "originX", "originY", "destX", "destY")
        return data + struct.pack(">i", vehicle["vehicleClass"])

    if group != "bus":
        origin = _get(vehicle, "originZoneId", -1)
        destination = _get(vehicle, "destinationZoneId", -1)
        data += struct.pack(">2i", origin, destination)
    energy = _get(vehicle, "totalEnergyConsumed")
    data += struct.pack(">2f", _get(vehicle, "battery"), energy)
    if group == "ev_private":
        return data + struct.pack(">i", _get(vehicle, "tripNumber"))

    data += struct.pack(">6i", *(_get(vehicle, name) for name in _TRIP_COUNTS))
    if group == "bus":
        stops = _get(vehicle, "stopZoneIds", [])
        data += struct.pack(f">{len(stops) + 1}i", len(stops), *stops)
    return data


def _encodePoints(vehicle: dict, *names: str) -> bytes:
    """Encode coordinates of a vehicle, using its position for those METS-R leaves out."""
    values = [_get(vehicle, name, vehicle[name[-1].lower()]) for name in names]
    return struct.pack(f">{len(values)}i", *(round(v * _COORD_SCALE) for v in values))


def _get(record: dict, name: str, default: Any = 0) -> Any:
    """Get a field of a record, which METS-R may leave out or set to null."""
    value = record.get(name)
    return default if value is None else value
