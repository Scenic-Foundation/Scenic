"""Tests of the co-simulation interface which need neither CARLA nor METS-R running."""

from collections.abc import Callable
import math
from types import SimpleNamespace

import pytest

try:
    from scenic.simulators.cosim.simulator import CosimSimulator
    from scenic.simulators.metsr.utils import getMetsrCenter
except ModuleNotFoundError:
    pytest.skip("carla or websockets package not installed", allow_module_level=True)

from scenic.core.scenarios import Scenario
from tests.utils import compileScenic, pickle_test, sampleScene, tryPickling


def cosimHeader(getAssetPath: Callable[[str], str]) -> str:
    """Get the lines every co-simulation program on Town05 starts with."""
    map_path = getAssetPath("maps/CARLA/Town05.xodr")
    xml_path = getAssetPath("maps/CARLA/Town05.net.xml")
    return f"""
        param map = r'{map_path}'
        param xml_map = r'{xml_path}'
        model scenic.simulators.cosim.model
    """


def test_basic(loadLocalScenario: Callable[..., Scenario]) -> None:
    scenario = loadLocalScenario("basic.scenic", mode2D=True)
    scenario.generate(maxIterations=1000)


def test_map_param_parse(getAssetPath: Callable[[str], str]) -> None:
    code = (
        cosimHeader(getAssetPath)
        + """
        ego = new EgoCar
    """
    )
    scenario = compileScenic(code, mode2D=True)
    assert scenario.params["carla_map"] == "Town05"


def test_simulator_import() -> None:
    from scenic.simulators.cosim import CosimSimulator


@pytest.mark.parametrize("length", (4, 5))
@pytest.mark.parametrize(
    "bearing, ahead",  # Degrees clockwise from North, and the direction it points in
    [(0, (0, 1)), (90, (1, 0)), (180, (0, -1))],
)
def test_metsr_center(length: float, bearing: float, ahead: tuple[int, int]) -> None:
    """The center should be half a car behind METS-R's position, which is the front."""
    state = SimpleNamespace(position=(10, 20, 3), bearing=bearing)  # Only what it reads
    car = SimpleNamespace(length=length)  # Only what it reads
    center, heading = getMetsrCenter(state, car)
    expected = (10 - ahead[0] * length / 2, 20 - ahead[1] * length / 2, 3)
    assert tuple(center) == pytest.approx(expected)
    assert heading == pytest.approx(-math.radians(bearing))  # Counterclockwise


def test_consistent_object_type(getAssetPath: Callable[[str], str]) -> None:
    code = (
        cosimHeader(getAssetPath)
        + """
        action = SetAutopilotAction(True)
        ego = new NPCCar
        assert action.canBeTakenBy(ego)
    """
    )
    for _ in range(2):
        compileScenic(code, mode2D=True)


def test_background_car_unplaced(getAssetPath: Callable[[str], str]) -> None:
    """A scene with background cars should sample, with them at no position yet."""
    code = (
        cosimHeader(getAssetPath)
        + """
        ego = new EgoCar
        new BackgroundCar
        new BackgroundCar
    """
    )
    scene = sampleScene(compileScenic(code, mode2D=True), maxIterations=1000)
    ego, *cars = scene.objects
    assert not ego.placedByMetsr
    for car in cars:
        assert car.placedByMetsr and car.position == (0, 0, 0)


@pickle_test
@pytest.mark.slow
def test_pickle(loadLocalScenario: Callable[..., Scenario]) -> None:
    scenario = tryPickling(loadLocalScenario("basic.scenic", mode2D=True))
    tryPickling(sampleScene(scenario, maxIterations=1000))


@pytest.mark.parametrize("timestep", (0.05, 0.15))
def test_bad_timestep(timestep: float) -> None:
    with pytest.raises(ValueError, match="multiple of simTimestep"):
        CosimSimulator(None, "", "", timestep=timestep, sim_timestep=0.1)
