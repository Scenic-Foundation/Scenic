"""Tests of the co-simulation interface which need CARLA and METS-R running.

Neither server is started by the tests: they are skipped unless both can be reached. METS-R
must serve Town05 with 0.05 s ticks, and its port must be given in ``METSR_PORT``, since the
tests reset its simulation. CARLA is used on port 2000, or on ``CARLA_PORT`` if it is set.
"""

from collections.abc import Callable, Iterator
import json
import os
import socket

import pytest

try:
    import carla
    from websockets.sync.client import connect

    from scenic.simulators.cosim.simulator import CosimSimulator
    from scenic.simulators.metsr.client import METSRClient, METSRError
except ModuleNotFoundError:
    pytest.skip("carla or websockets package not installed", allow_module_level=True)

from scenic.core.errors import InvalidScenarioError
from scenic.core.simulators import Simulation, SimulationCreationError
from tests.utils import compileScenic, sampleScene

HOST = "127.0.0.1"

# Seconds per step, and per tick of both simulators.
TIMESTEP = 0.05

# On a straight road heading North, as in the METS-R tests.
EGO_START = "(155.06, -43.91), facing 0 deg"

# On the same road, about 26 m behind the ego: inside its bubble.
NEAR_START = "(155.1, -70), facing 0 deg"

# On a road about 240 m from the ego, heading away from it: outside its bubble.
FAR_START = "(-78.64, -87.98), facing 90 deg"

# Program lines shared by the background car tests: their lanes, and METS-R's view of a car.
BACKGROUND = """
from scenic.domains.driving.model import network

def follow(lane, *roads):
    lanes = [lane]
    for road in roads:
        turns = [m for m in lanes[-1].maneuvers if m.endLane.road.id == road]
        lanes += [turns[0].connectingLane, turns[0].endLane]
    return lanes

# Roads 20 and 48 are inside the bubble; roads 39 and 0 are outside it.
route = follow(network.laneAt(155.06 @ -43.91), 48, 39, 0)

def metsrState(car):
    sim = simulation()
    return sim.metsr_client.query_vehicle([sim.getMetsrPrivateVehId(car)])[0]

def metsrRoad(car):
    segment = metsrState(car).segment
    return segment if segment in simulation().valid_metsr_roads else None

def driver(car):
    sim = simulation()
    state = metsrState(car)
    ends = sim.metsr_connectors.get(state.segment, (state.segment,))
    return {
        "inBubble": any(road in sim.carla_control_roads for road in ends),
        "metsr": state.on_road and not state.cosim_controlled,
        "carla": car.carla_actor_flag,
    }

def backgroundRoads():
    sim = simulation()
    cars = [o for o in sim.objects if isinstance(o, BackgroundCar)]
    ids = [sim.getMetsrPrivateVehId(c) for c in cars]
    states = sim.metsr_client.query_vehicle(ids)
    return {
        i: s.queued_road or (s.segment if s.segment in sim.valid_metsr_roads else None)
        for i, s in zip(ids, states)
    }
"""


def isCarlaReachable(port: int) -> bool:
    """Get whether a CARLA server answers on a port."""
    client = carla.Client(HOST, port)
    client.set_timeout(10.0)
    try:
        client.get_server_version()
    except RuntimeError:
        return False
    return True


def isMetsrReachable(port: int) -> bool:
    """Get whether a METS-R server completes a connection on a port."""
    try:
        client = METSRClient(HOST, port, connect_timeout=5, timeout=10)
    except METSRError:
        return False
    client.close()  # METS-R accepts a single client at a time
    return True


def visitedRoads(records: list) -> list:
    """Get the METS-R roads in a car's ``(step, road)`` records, in order, without repeats."""
    roads = []
    for _, road in records:
        if road is not None and (not roads or roads[-1] != road):
            roads.append(road)
    return roads


@pytest.fixture(scope="module")
def header(getAssetPath: Callable[[str], str]) -> str:
    """Get the lines every program in these tests starts with, skipping if a server is down."""
    metsr_port = os.environ.get("METSR_PORT")
    if not metsr_port:
        pytest.skip("METSR_PORT env variable not set.")
    carla_port = int(os.environ.get("CARLA_PORT", 2000))
    if not isCarlaReachable(carla_port):
        pytest.skip(f"CARLA cannot be reached on port {carla_port}.")
    if not isMetsrReachable(int(metsr_port)):
        pytest.skip(f"METS-R cannot be reached on port {metsr_port}.")
    map_path = getAssetPath("maps/CARLA/Town05.xodr")
    xml_path = getAssetPath("maps/CARLA/Town05.net.xml")
    return f"""
param map = r'{map_path}'
param xml_map = r'{xml_path}'
param address = '{HOST}'
param carla_port = {carla_port}
param metsr_port = {int(metsr_port)}
param timestep = {TIMESTEP}
param simTimestep = {TIMESTEP}
param render = False
model scenic.simulators.cosim.model
"""


@pytest.fixture(scope="module")
def simulator(header: str) -> Iterator[CosimSimulator]:
    code = header + f"ego = new EgoCar at {EGO_START}"
    simulator = compileScenic(code, removeIndentation=False, mode2D=True).getSimulator()
    yield simulator
    simulator.destroy()


@pytest.fixture
def simulate(header: str, simulator: CosimSimulator) -> Callable[..., Simulation]:
    def run(code: str, **kwargs) -> Simulation:
        scenario = compileScenic(header + code, removeIndentation=False, mode2D=True)
        scene = sampleScene(scenario, maxIterations=1000)
        return simulator.simulate(scene, **kwargs)

    return run


def test_throttle(simulate: Callable[..., Simulation]) -> None:
    simulation = simulate(
        f"""
behavior DriveWithThrottle():
    while True:
        take SetThrottleAction(1)

ego = new EgoCar at {EGO_START}, with behavior DriveWithThrottle
record ego.speed as CarSpeed
terminate after 40 steps
"""
    )
    speeds = simulation.result.records["CarSpeed"]
    assert speeds[len(speeds) // 2][1] < speeds[-1][1]


def test_brake(simulate: Callable[..., Simulation]) -> None:
    simulation = simulate(
        f"""
behavior DriveWithThrottle():
    while True:
        take SetThrottleAction(1)

behavior Brake():
    while True:
        take SetThrottleAction(0), SetBrakeAction(1)

behavior DriveThenBrake():
    do DriveWithThrottle() for 4 steps
    do Brake() for 36 steps

ego = new EgoCar at {EGO_START}, with behavior DriveThenBrake
record final ego.speed as CarSpeed
terminate after 40 steps
"""
    )
    assert simulation.result.records["CarSpeed"] == pytest.approx(0.0, abs=1e-1)


def test_steer(simulate: Callable[..., Simulation]) -> None:
    simulation = simulate(
        f"""
behavior TurnRight():
    while True:
        take SetThrottleAction(0.5), SetSteerAction(1)

ego = new EgoCar at {EGO_START}, with behavior TurnRight
record initial ego.heading as InitialHeading
record final ego.heading as FinalHeading
terminate after 40 steps
"""
    )
    records = simulation.result.records
    assert (
        records["InitialHeading"] > records["FinalHeading"]
    ), "Positive steer should turn right (heading must decrease)."


def test_changed_timestep(simulate: Callable[..., Simulation]) -> None:
    with pytest.raises(RuntimeError, match="cannot customize timestep"):
        simulate(f"ego = new EgoCar at {EGO_START}", timestep=0.1)


def test_autopilot_outside_bubble(simulate: Callable[..., Simulation]) -> None:
    """A car on autopilot far from the ego should be driven by METS-R, and move."""
    simulation = simulate(
        f"""
ego = new EgoCar at {EGO_START}, with behavior WaitBehavior
npc = new NPCCar at {FAR_START}
record initial npc.position as InitialPosition
record final npc.position as FinalPosition
record final npc.carla_actor_flag as InCarla
terminate after 60 steps
"""
    )
    records = simulation.result.records
    assert not records["InCarla"]
    assert records["InitialPosition"].distanceTo(records["FinalPosition"]) > 2


def test_autopilot_inside_bubble(simulate: Callable[..., Simulation]) -> None:
    """A car on autopilot near the ego should be driven by CARLA, and move."""
    simulation = simulate(
        f"""
ego = new EgoCar at {EGO_START}
npc = new NPCCar at {NEAR_START}
record initial npc.position as InitialPosition
record final npc.position as FinalPosition
record final npc.carla_actor_flag as InCarla
terminate after 60 steps
"""
    )
    records = simulation.result.records
    assert records["InCarla"]
    assert records["InitialPosition"].distanceTo(records["FinalPosition"]) > 2


def test_steering_outside_bubble(simulate: Callable[..., Simulation]) -> None:
    """Steering a car which METS-R drives should be an invalid action."""
    with pytest.raises(InvalidScenarioError, match="incompatible action"):
        simulate(
            f"""
behavior DriveWithThrottle():
    while True:
        take SetThrottleAction(1)

ego = new EgoCar at {EGO_START}, with behavior WaitBehavior
new NPCCar at {FAR_START}, with behavior DriveWithThrottle
terminate after 3 steps
"""
        )


def test_trajectory_leaving_bubble(simulate: Callable[..., Simulation]) -> None:
    """METS-R should take the rest of a trajectory given to a car inside the bubble."""
    simulation = simulate(
        f"""
from scenic.domains.driving.model import network

def follow(lane, *roads):
    lanes = [lane]
    for road in roads:
        turns = [m for m in lanes[-1].maneuvers if m.endLane.road.id == road]
        lanes += [turns[0].connectingLane, turns[0].endLane]
    return lanes

# Roads 20 and 48 are inside the bubble; roads 39 and 0 are outside it.
route = follow(network.laneAt(155.06 @ -43.91), 48, 39, 0)

behavior FollowRouteOnceInside():
    while self.getDrivingSimulator() is not DrivenBy.CARLA:
        wait
    take FollowTrajectory(route), SetAutopilotAction(True, ignore_lights_percentage=100)
    while True:
        wait

behavior Stay():
    while True:
        take SetBrakeAction(1)

ego = new EgoCar at {EGO_START}, with behavior Stay
start = route[2].centerline.start.position  # On road 48, so it has passed road 20
npc = new NPCCar at start offset along route[2].orientation by 0 @ 8,
    with behavior FollowRouteOnceInside
record npc.getDrivingSimulator().name as DrivenBy
record final npc.trajectory_is_active as InMetsr
terminate after 400 steps
"""
    )
    records = simulation.result.records
    drivers = [driver for _, driver in records["DrivenBy"]]
    assert "CARLA" in drivers  # It entered the bubble
    assert drivers[-1] == "METSR"  # It left the bubble
    assert records["InMetsr"]  # METS-R accepted the route, or the run would have failed


def test_background_car_random_origin(simulate: Callable[..., Simulation]) -> None:
    """A car with origin -1 should start outside the bubble, driven by METS-R."""
    simulation = simulate(
        BACKGROUND
        + f"""
ego = new EgoCar at {EGO_START}, with behavior WaitBehavior
bg = new BackgroundCar
record initial set(simulation().carla_control_roads) as CosimRoads
record initial bg.route as Route
record initial metsrState(bg).destination as MetsrDestination
record initial bg.getDrivingSimulator().name as InitialDriver
record initial bg.position as InitialPosition
record final bg.position as FinalPosition
record metsrRoad(bg) as Road
terminate after 60 steps
"""
    )
    records = simulation.result.records
    visited = visitedRoads(records["Road"])
    assert records["Route"] == [records["MetsrDestination"]]
    assert visited and visited[0] not in records["CosimRoads"]
    assert records["InitialDriver"] == "METSR"
    assert records["InitialPosition"] != (0, 0, 0)
    assert records["InitialPosition"].distanceTo(records["FinalPosition"]) > 2


def test_background_car_given_trip(simulate: Callable[..., Simulation]) -> None:
    """A car with a given origin and destination should drive between their roads."""
    simulation = simulate(
        BACKGROUND
        + f"""
ego = new EgoCar at {EGO_START}, with behavior WaitBehavior
bg = new BackgroundCar with origin route[4], with destination route[6]
record initial simulation().lane_map.roadOf(route[4]) as Origin
record initial simulation().lane_map.roadOf(route[6]) as Destination
record initial metsrState(bg).destination as MetsrDestination
record metsrRoad(bg) as Road
record final not metsrState(bg).has_trip as Arrived
terminate when not metsrState(bg).has_trip
terminate after 1200 steps
"""
    )
    records = simulation.result.records
    visited = visitedRoads(records["Road"])
    assert visited and visited[0] == records["Origin"]
    assert records["MetsrDestination"] == records["Destination"]
    assert records["Arrived"]


def test_background_car_cosimulated_origin(simulate: Callable[..., Simulation]) -> None:
    """A given origin inside the bubble should end the creation of the car."""
    with pytest.raises(SimulationCreationError, match="co-simulated"):
        simulate(
            BACKGROUND
            + f"""
ego = new EgoCar at {EGO_START}, with behavior WaitBehavior
new BackgroundCar with origin route[0]
terminate after 1 steps
"""
        )


def test_background_car_same_origin_destination(
    simulate: Callable[..., Simulation],
) -> None:
    """An origin on the destination road should end the creation of the car."""
    with pytest.raises(SimulationCreationError, match="both road"):
        simulate(
            BACKGROUND
            + f"""
ego = new EgoCar at {EGO_START}, with behavior WaitBehavior
new BackgroundCar with origin route[4], with destination route[4]
terminate after 1 steps
"""
        )


@pytest.mark.parametrize(
    "origin, message",
    [("2", "must be a road, a lane or -1"), ("route[1]", "has no road")],
)
def test_background_car_bad_origin(
    simulate: Callable[..., Simulation], origin: str, message: str
) -> None:
    """A zone number or a connector as origin should end the creation of the car."""
    with pytest.raises(SimulationCreationError, match=message):
        simulate(
            BACKGROUND
            + f"""
ego = new EgoCar at {EGO_START}, with behavior WaitBehavior
new BackgroundCar with origin {origin}
terminate after 1 steps
"""
        )


def test_background_car_enters_bubble(simulate: Callable[..., Simulation]) -> None:
    """Once a car enters the bubble, only CARLA should drive it there."""
    simulation = simulate(
        BACKGROUND
        + f"""
ego = new EgoCar at {EGO_START}, with behavior WaitBehavior
# Outside the bubble, with all of its exits inside
origin = network.elements["road39_lane2"]
bg = new BackgroundCar with origin origin, with destination route[0]
record driver(bg) as Driver
terminate when bg in simulation().completed_route
terminate after 1200 steps
"""
    )
    states = [state for _, state in simulation.result.records["Driver"]]
    assert not states[0]["inBubble"]
    assert any(state["inBubble"] for state in states)
    for previous, state in zip(states, states[1:]):
        if state["inBubble"]:
            assert not state["metsr"]
            # CARLA creates the car in the step after it enters.
            assert state["carla"] or not previous["inBubble"]


def test_render(
    simulator: CosimSimulator,
    simulate: Callable[..., Simulation],
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    """A viewer should get the cars of both simulators, and a link selecting the ego."""
    with socket.create_server((HOST, 0)) as server:
        port = server.getsockname()[1]  # Free once this is closed
    url = simulator.metsr_client.start_viz(port)
    monkeypatch.setattr(simulator, "stream_url", url)
    try:
        with connect(url) as viewer:
            assert "manifest" in json.loads(viewer.recv(timeout=5))
            while not simulator.metsr_client._viewer_stream.hasViewers():
                pass
            simulation = simulate(
                f"""
ego = new EgoCar at {EGO_START}
far = new NPCCar at {FAR_START}
record far.getDrivingSimulator().name as DrivenBy
""",
                maxSteps=1,
            )
            chunk = json.loads(viewer.recv(timeout=5))["chunk"]
    finally:
        simulator.metsr_client.stop_viz()
    assert simulation.result.records["DrivenBy"][-1][1] == "METSR"
    assert chunk["vehicleCount"] == 2
    ego_id = simulation.getMetsrPrivateVehId(simulation.ego)
    assert f"VehicleID={ego_id}&" in capsys.readouterr().out


def test_background_car_stream(simulate: Callable[..., Simulation]) -> None:
    """A stream should create background cars mid-run, each starting outside the bubble."""
    simulation = simulate(
        BACKGROUND
        + f"""
scenario Main():
    setup:
        ego = new EgoCar at {EGO_START}, with behavior WaitBehavior
        record set(simulation().carla_control_roads) as CosimRoads
        record backgroundRoads() as Cars
    compose:
        start = globalParameters.startTime
        do ConstantTrafficStream(-1, -1, 20, start, start + 10) for 10 seconds
"""
    )
    records = simulation.result.records
    cosim = dict(records["CosimRoads"])
    seen = {}
    for step, cars in records["Cars"]:
        for vid, road in cars.items():
            if road is not None and vid not in seen:
                seen[vid] = (step, road)
    assert seen
    for step, road in seen.values():
        assert road not in cosim[step]
