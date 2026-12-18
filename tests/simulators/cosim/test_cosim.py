"""Tests of the co-simulation interface which need CARLA and METS-R running.

Neither server is started by the tests: they are skipped unless both can be reached. METS-R
must serve Town05 with 0.1 s ticks, and its port must be given in ``METSR_PORT``, since the
tests reset its simulation. CARLA is used on port 2000, or on ``CARLA_PORT`` if it is set.
"""

from collections.abc import Callable, Iterator
import os

import pytest

try:
    import carla

    from scenic.simulators.cosim.simulator import CosimSimulator
    from scenic.simulators.metsr.client import METSRClient, METSRError
except ModuleNotFoundError:
    pytest.skip("carla or websockets package not installed", allow_module_level=True)

from scenic.core.errors import InvalidScenarioError
from scenic.core.simulators import Simulation
from tests.utils import compileScenic, sampleScene

HOST = "127.0.0.1"

# CosimSimulator requires the timestep to be at most its sim_timestep, 0.05 s by default.
TIMESTEP = 0.05

# On a straight road heading North, as in the METS-R tests.
EGO_START = "(155.06, -43.91), facing 0 deg"

# On the same road, about 26 m behind the ego: inside its bubble.
NEAR_START = "(155.1, -70), facing 0 deg"

# On a road about 240 m from the ego, heading away from it: outside its bubble.
FAR_START = "(-78.64, -87.98), facing 90 deg"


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
