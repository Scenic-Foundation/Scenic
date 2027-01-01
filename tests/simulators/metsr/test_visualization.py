"""Tests of the stream to METS-R Vis which do not need a METS-R server."""

from collections.abc import Iterator
import json
import socket
import struct
import urllib.parse

import pytest

try:
    from websockets.sync.client import ClientConnection, connect

    from scenic.simulators.metsr.visualization import (
        ViewerStream,
        encodeFrame,
        getViewerURL,
    )
except ModuleNotFoundError:
    pytest.skip("websockets package not installed", allow_module_level=True)

ROADS = ["-0", "1"]

# The fields of METS-R's records which frames use, for a private car and its road.
CAR = {
    "vehicleId": 7,
    "vehicleClass": 3,
    "state": 8,
    "x": 0.001,
    "y": -0.002,
    "prevX": 0.0009,
    "prevY": -0.002,
    "bearing": 90.0,
    "speed": 12.5,
    "originZoneId": 3,
    "destinationZoneId": 4,
    "battery": 40.0,
    "totalEnergyConsumed": 0.5,
    "tripNumber": 2,
}
ROAD = {
    "segmentId": "1",
    "vehicleCount": 1,
    "speed": 12.5,
    "flow": 3,
    "energyConsumed": 0.25,
    "parkingCapacity": 0,
    "parkedVehicleCount": 0,
}


@pytest.fixture
def stream() -> Iterator[ViewerStream]:
    with socket.create_server(("127.0.0.1", 0)) as server:
        port = server.getsockname()[1]  # Free once this is closed
    stream = ViewerStream("127.0.0.1", port, ROADS, tick_interval=10, step_size=0.1)
    yield stream
    stream.close()


def receiveFrame(viewer: ClientConnection) -> tuple[list[str], int]:
    """Receive a frame, returning the types of the messages before it and its tick."""
    types = []
    while isinstance(message := viewer.recv(timeout=5), str):
        types.append(json.loads(message)["type"])
    return types, struct.unpack_from(">i", message, 36)[0]


def test_frame_layout() -> None:
    frame = encodeFrame(20, 10, [CAR], [ROAD], {"-0": 0, "1": 1})
    header = struct.unpack_from(">4s2i2d3i", frame)
    assert header == (b"MRTB", 8, 10_000_000, 0, 0, 10, 1, 20)
    # The groups follow the totals. The first one, of gas cars, is empty.
    offset = struct.calcsize(">4s2i2d3i") + struct.calcsize(">8ififfff")
    assert struct.unpack_from(">2i", frame, offset) == (0, 1)
    car = struct.unpack_from(">5i2f2i2fi", frame, offset + 8)
    assert car == (7, 9000, -20000, 10000, -20000, 90, 12.5, 3, 4, 40, 0.5, 2)
    # Five empty groups, one road, and no changes to zones or charging stations.
    end = struct.unpack(">6i2ififii4i", frame[offset + 8 + struct.calcsize(">12i") :])
    assert end == (0, 0, 0, 0, 0, 1, 1, 1, 12.5, 3, 0.25, 0, 0, 0, 0, 0, 0)


def test_empty_frame() -> None:
    encodeFrame(0, 10, [], [], {})


def test_stream(stream: ViewerStream) -> None:
    assert not stream.hasViewers()
    with connect(stream.url) as viewer:
        manifest = json.loads(viewer.recv(timeout=5))["manifest"]
        assert manifest["roadIdDictionary"] == ROADS
        assert manifest["tickInterval"] == 10
        while not stream.hasViewers():
            pass
        stream.send(20, [CAR], [ROAD])
        assert receiveFrame(viewer) == (["chunkMeta"], 20)
        stream.send(10, [CAR], [ROAD])  # A new simulation
        assert receiveFrame(viewer) == (["reset", "manifest", "chunkMeta"], 10)
    while stream.hasViewers():
        pass
    stream.send(20, [CAR], [ROAD])  # Nobody is listening


@pytest.mark.parametrize("map_name, expected", (("Town05", ["8"]), ("Unknown", None)))
def test_viewer_url(map_name: str, expected: list[str] | None) -> None:
    url = getViewerURL("ws://127.0.0.1:8080", map_name, vehicle_id=3)
    query = urllib.parse.parse_qs(urllib.parse.urlsplit(url).query)
    assert query["StreamURL"] == ["ws://127.0.0.1:8080"]
    assert query["VehicleID"] == ["3"]
    assert query.get("Map") == expected
