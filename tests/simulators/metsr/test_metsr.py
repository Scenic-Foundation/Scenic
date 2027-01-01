import json
import math
import os
import socket
import struct

import pytest

try:
    from websockets.sync.client import connect

    from scenic.simulators.metsr.simulator import METSRSimulator
except ModuleNotFoundError:
    pytest.skip("websockets package not installed", allow_module_level=True)

from scenic.core.simulators import SimulationCreationError
from scenic.core.vectors import Vector
from scenic.simulators.metsr.client import CoSimPose, METSRClient, METSRError
from tests.utils import compileScenic, pickle_test, sampleScene, tryPickling


def test_basic(loadLocalScenario):
    scenario = loadLocalScenario("basic.scenic")
    scenario.generate(maxIterations=1)


def test_driving(loadLocalScenario):
    scenario = loadLocalScenario("driving.scenic")
    scenario.generate(maxIterations=1000)


@pickle_test
def test_pickle(loadLocalScenario):
    scenario = tryPickling(loadLocalScenario("basic.scenic"))
    tryPickling(sampleScene(scenario, maxIterations=1))


# The tests below need a METS-R server for Town05 with 0.1 s ticks. They reset the simulation,
# so to avoid disturbing one that's in use, the server's port must be given explicitly.


@pytest.fixture(scope="module")
def simulator(getAssetPath):
    port = os.environ.get("METSR_PORT")
    if not port:
        pytest.skip("METSR_PORT env variable not set.")
    mapPath = getAssetPath("maps/CARLA/Town05.xodr")
    xmlPath = getAssetPath("maps/CARLA/Town05.net.xml")
    code = f"""
        param map = r'{mapPath}'
        param use2DMap = True
        param metsrPort = {int(port)}
        param xml_map = r'{xmlPath}'
        model scenic.simulators.metsr.model
    """
    simulator = compileScenic(code).getSimulator()
    yield simulator
    simulator.destroy()


@pytest.fixture
def simulate(simulator, getAssetPath):
    mapPath = getAssetPath("maps/CARLA/Town05.xodr")

    def run(code, scenario=None, **kwargs):
        header = f"""
param map = r'{mapPath}'
param use2DMap = True
param startTime = 0
model scenic.simulators.metsr.model
"""
        compiled = compileScenic(
            header + code, removeIndentation=False, scenario=scenario
        )
        scene = sampleScene(compiled, maxIterations=1000)
        return simulator.simulate(scene, **kwargs)

    return run


@pytest.mark.parametrize(
    "position, heading, destination",
    (
        ((155.06, -43.91), 0, (155, 40)),  # On a road
        ((155.03, -14.91), 0, (155, 40)),  # With the front of the car in an intersection
        ((155.03, -5), 0, (155, 40)),  # In an intersection
        ((155.01, 13.5), 0, (155, 40)),  # With the front of the car past an intersection
        ((74.22, -191.44), 90, (155, 40)),  # On the middle lane of a road
    ),
)
def test_position(simulate, position, heading, destination):
    """The center of the car should be at its Scenic position."""
    simulation = simulate(
        f"""
end = network.laneAt({destination})
ego = new PrivateCar at {position}, facing {heading} deg, with destination end
record initial ego.position as Position
record initial ego.heading as Heading
""",
        maxSteps=1,
    )
    x, y, _ = simulation.result.records["Position"]
    assert (x, y) == pytest.approx(position, abs=0.1)
    actual = simulation.result.records["Heading"]
    assert actual == pytest.approx(math.radians(heading), abs=0.02)


def test_movement(simulate):
    simulation = simulate(
        """
ego = new PrivateCar at (155.1, -100), facing 0 deg
record ego.position as Position
record ego.velocity as Velocity
""",
        maxSteps=5,
    )
    positions = [position for _, position in simulation.result.records["Position"]]
    assert positions[-1].y > positions[0].y + 5
    _, velocity = simulation.result.records["Velocity"][-1]
    assert velocity.y > 1
    assert velocity.x == pytest.approx(0, abs=0.1)


@pytest.mark.parametrize("road", (5, 32))  # Road 32 is less than 1 m long
def test_destination(simulate, road):
    simulation = simulate(
        f"""
end, = [r for r in network.roads if r.id == {road}]
ego = new PrivateCar at (155.06, -43.91), facing 0 deg, with destination end
record final (distance from ego to end) as Distance
record final ego.speed as Speed
""",
        maxSteps=600,
    )
    assert simulation.arrived == {simulation.objects[0]}
    # The front of the car is on the road, but its center may not be.
    assert simulation.result.records["Distance"] < 4.5 / 2 + 0.1
    assert simulation.result.records["Speed"] == 0


def test_zones(simulate):
    simulation = simulate(
        """
for i in range(20):
    new PrivateCar with origin -1
""",
        maxSteps=60,
    )
    trajectory = simulation.result.trajectory
    moved = [a.distanceTo(b) > 5 for a, b in zip(trajectory[1], trajectory[-1])]
    assert any(moved)


def test_traffic_streams(simulate):
    simulation = simulate(
        """
scenario Main():
    compose:
        do ConstantTrafficStream(network.roads[0], -1, 43200), \\
            NormalTrafficStream(-1, -1, 4, 10, 4), \\
            CommuterTrafficStream(-1, -1, 4, 5, 15, 4) for 20 seconds
""",
        scenario="Main",
    )
    assert len(simulation.objects) > 3


@pytest.mark.parametrize(
    "car, error",
    (
        ("at (-500, 900)", "no lane near"),
        ("at (155, -44), with destination 3", "must have a road or -1"),
        ("at (155, -44), with destination network.intersections[0]", "must have a road"),
        ("at (155, -44), with destination network.connectingRoads[0]", "does not have"),
        ("at (155, -44), with origin -1", "both an origin zone and a position"),
        ("with origin -1, with destination network.roads[0]", "must also have a zone"),
        ("with origin 1000", "could not create a trip"),
    ),
)
def test_invalid_car(simulate, car, error):
    with pytest.raises(SimulationCreationError, match=error):
        simulate(f"ego = new PrivateCar {car}", maxSteps=1)


def test_missing_xml_map(simulate, simulator, monkeypatch):
    monkeypatch.setattr(simulator.lane_map, "road_ids", None)
    with pytest.raises(SimulationCreationError, match="xml_map"):
        simulate("ego = new PrivateCar at (155, -44), with destination network.roads[0]")


def test_connection_failure():
    with pytest.raises(METSRError, match="could not connect"):
        METSRClient("localhost", 1, connect_timeout=0)


def test_verbose(simulate, simulator, monkeypatch, capsys):
    monkeypatch.setattr(simulator.client, "verbose", True)
    simulate("ego = new PrivateCar at (155, -44)", maxSteps=1)
    output = capsys.readouterr().out
    assert "METS-R < " in output and "METS-R > " in output


def test_changed_timestep(simulate):
    with pytest.raises(ValueError, match="param timestep"):
        simulate("ego = new PrivateCar at (155, -44)", maxSteps=1, timestep=2)


def test_invalid_timestep():
    with pytest.raises(ValueError, match="multiple of simTimestep"):
        METSRSimulator(host="localhost", port=1, timestep=0.25, sim_timestep=0.1)


# The tests below use the client directly to check the requests which co-simulation needs.
# They need the same METS-R server as those above.


@pytest.fixture
def client(simulator):
    simulator.client.reset()  # No vehicles, and METS-R controls every road
    yield simulator.client  # The simulator's own client, since METS-R accepts only one
    simulator.client.reset()  # Leave no co-simulated roads or vehicles for later tests


def laneAt(simulator, x, y):
    """Get the METS-R lane at a point, for a vehicle heading North."""
    return simulator.lane_map.laneAt(Vector(x, y, 0), 0)  # Heading 0 is North


def test_cosim_roads(client, simulator):
    road = laneAt(simulator, 155.06, -43.91).segment  # Empty, as nothing was created
    assert client.set_cosim_road([road]) == []  # Handed over at once
    assert client.release_cosim_road([road]) == []  # Taken back at once
    with pytest.raises(METSRError, match="could not hand over road no_such_road"):
        client.set_cosim_road(["no_such_road"])  # Not retryable, so an error


def route(simulator):
    """Get the lanes of a route North through a junction: road, path, next road."""
    road = laneAt(simulator, 155.06, -43.91)  # Lane heading North, before the junction
    end = laneAt(simulator, 155, 40).segment  # Road heading North, after the junction
    lanes = simulator.lane_map.lanesAfter(road)  # Paths through the junction from it
    (path,) = [lane for lane in lanes if lane.target_road == end]  # The straight one
    (after,) = simulator.lane_map.lanesAfter(path)  # Lane which the path leads onto
    return road, path, after


def poseOn(simulator, lane, fraction, segment=None):
    """Get a `CoSimPose` for vehicle 0, part of the way along a lane, heading along."""
    point = lane.centerline.interpolate(fraction, normalized=True)  # Front of vehicle
    heading = simulator.lane_map.headingAt(lane, point)  # Scenic heading of the lane
    return CoSimPose(0, (point.x, point.y, 0), -math.degrees(heading), 5, segment)


def startOn(client, simulator, lane, destination):
    """Hand over a lane's road, then create vehicle 0 halfway along the lane."""
    assert client.set_cosim_road([lane.segment]) == []  # Vehicles start in co-simulation
    pose = poseOn(simulator, lane, 0.5)  # Where the vehicle starts
    client.initialize_cosim_vehicle(0, pose.position, pose.bearing, 5, destination, 4.5)


def test_cosim_vehicle_created(client, simulator):
    road, path, after = route(simulator)  # Lanes of the route the vehicle will take
    startOn(client, simulator, road, after.segment)  # Travelling to the road after
    (state,) = client.query_vehicle([0])  # METS-R's record of the new vehicle
    assert state.cosim_controlled and state.segment == road.segment  # On the road given
    assert state.destination == after.segment  # Travelling where we asked


def test_cosim_vehicle_moved(client, simulator):
    road, path, after = route(simulator)  # Lanes of the route the vehicle will take
    startOn(client, simulator, road, after.segment)  # Halfway along the road
    pose = poseOn(simulator, road, 0.75)  # Further along the same road, with no segment
    assert client.teleport_cosim_vehicle([pose]) == [False]  # Moved, still co-simulated
    (state,) = client.query_vehicle([0])  # METS-R's updated record
    assert state.cosim_controlled and state.segment == road.segment  # Segment unchanged
    assert state.position == pytest.approx(pose.position)  # Where we put it


def test_cosim_vehicle_handback(client, simulator):
    road, path, after = route(simulator)  # Lanes of the route the vehicle will take
    startOn(client, simulator, road, after.segment)  # Halfway along the road
    pose = poseOn(simulator, path, 0.5, path.segment)  # In the junction
    assert client.teleport_cosim_vehicle([pose]) == [False]  # As co-simulated as the road
    (state,) = client.query_vehicle([0])  # METS-R's record in the junction
    assert state.cosim_controlled and state.segment == path.segment  # Path given to us

    pose = poseOn(simulator, after, 0.5, after.segment)  # On a road which METS-R controls
    assert client.teleport_cosim_vehicle([pose]) == [True]  # So METS-R takes it back
    (state,) = client.query_vehicle([0])  # METS-R's record after the handback
    assert not state.cosim_controlled and state.segment == after.segment  # Native


def test_cosim_vehicle_followed(client, simulator):
    road, path, after = route(simulator)  # Lanes of the route the vehicle will take
    startOn(client, simulator, road, after.segment)  # Halfway along the first road
    assert client.set_cosim_road([after.segment]) == []  # So it is never handed back
    for lane in (road, path, after):  # Through the junction, all of it co-simulated
        pose = poseOn(simulator, lane, 0.5, lane.segment)  # Halfway along this lane
        assert client.teleport_cosim_vehicle([pose]) == [False]  # Still co-simulated
        (state,) = client.query_vehicle([0])  # METS-R's updated record
        assert state.cosim_controlled and state.segment == lane.segment  # Followed it


def test_native_vehicle(client, simulator):
    road, path, after = route(simulator)  # Lanes of the route the vehicle will take
    startOn(client, simulator, road, after.segment)  # Halfway along the road
    pose = poseOn(simulator, after, 0.5, after.segment)  # On a road which METS-R controls
    assert client.teleport_cosim_vehicle([pose]) == [True]  # Handed back to METS-R
    client.control_vehicle([0], [1])  # METS-R accepts accelerations for cars it drives
    pose = poseOn(simulator, after, 0.75)  # No segment, so not a handback
    with pytest.raises(METSRError, match="could not update vehicles"):
        client.teleport_cosim_vehicle([pose])  # METS-R drives it, so the pose is rejected


def test_reach_dest(client, simulator):
    start = laneAt(simulator, 155.06, -43.91).segment  # Road with a lane heading North
    assert client.set_cosim_road([start]) == []  # Where the vehicle will arrive
    client.initialize_cosim_vehicle(0, (155.06, -43.91, 0), 0, 0, start, 4.5)  # Stopped
    client.reach_dest([0])  # Arrived, which METS-R cannot see on a co-simulated road
    with pytest.raises(METSRError, match="could not end the trips of vehicles"):
        client.reach_dest([1])  # No vehicle has this ID
    assert client.teleport_cosim_vehicle([]) == []  # Nothing is sent without poses


def test_render(client: METSRClient, simulator: METSRSimulator) -> None:
    """A viewer should get a frame with the vehicles and the roads they are on."""
    with socket.create_server(("127.0.0.1", 0)) as server:
        port = server.getsockname()[1]  # Free once this is closed
    lane = laneAt(simulator, 155.06, -43.91)
    client.generate_trip_between_roads(0, lane.source_road, "-0", 4.5)
    client.tick()
    url = client.start_viz(port)
    client.render()  # Does nothing yet
    with connect(url) as viewer:
        manifest = json.loads(viewer.recv(timeout=5))["manifest"]
        assert manifest["roadIdDictionary"] == sorted(client.query_road()["roadIds"])
        while not client._viewer_stream.hasViewers():
            pass
        client.render()
        assert json.loads(viewer.recv(timeout=5))["chunk"]["vehicleCount"] == 1
        frame = viewer.recv(timeout=5)
        assert struct.unpack_from(">i", frame, 36)[0] == client.current_tick
    client.stop_viz()
