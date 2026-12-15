"""Tests of the co-simulation interface which need neither CARLA nor METS-R running."""

from collections.abc import Callable

import pytest

try:
    from scenic.simulators.cosim.simulator import CosimSimulator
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


@pickle_test
@pytest.mark.slow
def test_pickle(loadLocalScenario: Callable[..., Scenario]) -> None:
    scenario = tryPickling(loadLocalScenario("basic.scenic", mode2D=True))
    tryPickling(sampleScene(scenario, maxIterations=1000))
