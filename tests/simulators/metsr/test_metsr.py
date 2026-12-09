import math
import os

import pytest

try:
    from scenic.simulators.metsr.simulator import METSRSimulator
except ModuleNotFoundError:
    pytest.skip("websockets package not installed", allow_module_level=True)

from scenic.core.simulators import SimulationCreationError
from scenic.simulators.metsr.client import METSRClient, METSRError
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
