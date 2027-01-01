"""Driving a CARLA vehicle with an agent from `PCLA <https://github.com/MasoudJTehrani/PCLA>`_.

PCLA's ``PCLA`` class needs a route file and destroys the vehicle when it is cleaned up;
`PCLADriver` does the same work without either, reusing PCLA's own functions.
"""

import importlib.util
import os
import sys
import time
from types import SimpleNamespace
import warnings

from scenic.core.type_support import toVector
import scenic.simulators.carla.utils.utils as _utils

_agentModules = {}  # agent name -> module; each agent file is imported once
_activeDriver = None  # PCLA's CarlaDataProvider and GameTime are process-wide
_worldRouting = {}  # world id -> (route planner, (lat_ref, lon_ref)); latest world only


def _importPCLA(root):
    if "PCLA" not in sys.modules:
        root = root or os.environ.get("PCLA_ROOT")
        if root is None:
            raise RuntimeError(
                "set the pcla_root global parameter or PCLA_ROOT to PCLA's folder"
            )
        sys.path.insert(0, root)
    import PCLA

    return PCLA


def _loadAgent(PCLA, name):
    # give_path also sets the variant's environment variables, read when the agent is made
    agentPath, configPath = PCLA.give_path(name, os.path.dirname(PCLA.__file__), "")
    if name not in _agentModules:
        # As PCLA.setup_agent: import the file with its own folder first on sys.path
        moduleKey = f"pcla_dynamic_agent.{os.path.basename(agentPath).split('.')[0]}"
        originalPath = list(sys.path)
        sys.path.insert(0, os.path.dirname(agentPath))
        PCLA.clear_agent_modules(moduleKey)
        try:
            spec = importlib.util.spec_from_file_location(moduleKey, agentPath)
            module = importlib.util.module_from_spec(spec)
            sys.modules[moduleKey] = module
            spec.loader.exec_module(module)
        finally:
            sys.path = originalPath
        _agentModules[name] = module
    return _agentModules[name], configPath


def _routing(world):
    """The route planner and lat/lon reference for ``world``, made once per world."""
    if world.id not in _worldRouting:
        from leaderboard_codes.route_manipulation import (
            GlobalRoutePlanner,
            GlobalRoutePlannerDAO,
            _get_latlon_ref,
        )

        planner = GlobalRoutePlanner(GlobalRoutePlannerDAO(world.get_map(), 1.0))
        planner.setup()
        _worldRouting.clear()
        _worldRouting[world.id] = (planner, _get_latlon_ref(world))
    return _worldRouting[world.id]


class PCLADriver:
    """Drives one vehicle with the PCLA agent ``name`` (``<agent>_<variant>[_seed]``).

    A new agent instance is made for each driver; its module is loaded once per process.
    Only one driver can be started at a time.
    """

    def __init__(self, name, root=None):
        self._PCLA = _importPCLA(root)
        module, configPath = _loadAgent(self._PCLA, name)
        self.agent_instance = getattr(module, module.get_entry_point())(configPath)
        self.world = None
        self.vehicle = None

    def start(self, client, vehicle, points):
        """Start driving ``vehicle`` from where it is through ``points``, joined along the roads."""
        global _activeDriver
        if _activeDriver is not None:
            raise RuntimeError("only one car per scene can be driven by a PCLA agent")
        _activeDriver = self
        PCLA = self._PCLA
        self.world = vehicle.get_world()
        self.vehicle = vehicle
        PCLA.CarlaDataProvider.set_client(client)
        PCLA.CarlaDataProvider.set_world(self.world)
        PCLA.GameTime.restart()
        locations = [vehicle.get_location()]
        locations += [_utils.scenicToCarlaLocation(toVector(p)) for p in points]
        # As PCLA's interpolate_trajectory, with the planner's state reset as in a new one
        from leaderboard_codes.local_planner import RoadOption
        from leaderboard_codes.route_manipulation import location_route_to_gps

        planner, (latRef, lonRef) = _routing(self.world)
        planner._previous_decision = RoadOption.VOID
        planner._intersection_end_node = -1
        route = []
        for start, end in zip(locations, locations[1:]):
            route += [(wp.transform, opt) for wp, opt in planner.trace_route(start, end)]
        self.agent_instance.set_global_plan(
            location_route_to_gps(route, latRef, lonRef), route
        )

        def tick():
            time.sleep(0.2)  # else the last sensor attached can miss this tick
            self.world.tick()

        # PCLA's methods use only world, vehicle and agent_instance
        world = SimpleNamespace(
            get_blueprint_library=self.world.get_blueprint_library,
            spawn_actor=self.world.spawn_actor,
            tick=tick,
        )
        PCLA.PCLA.setup_sensors(
            SimpleNamespace(
                world=world, vehicle=vehicle, agent_instance=self.agent_instance
            )
        )

    def act(self):
        """The agent's `carla.VehicleControl` for this step."""
        # PCLA never refreshes its cache of the vehicle's speed and position
        self._PCLA.CarlaDataProvider.on_carla_tick()
        control = self._PCLA.PCLA.get_action(self)
        # Scenic's actions reject values out of range
        control.throttle = min(max(control.throttle, 0.0), 1.0)
        control.steer = min(max(control.steer, -1.0), 1.0)
        control.brake = min(max(control.brake, 0.0), 1.0)
        return control

    def stop(self):
        """Stop the agent and destroy the sensors it attached, but not the vehicle.

        Safe after a `start` that failed part way; does nothing if it never started.
        """
        global _activeDriver
        if _activeDriver is not self:
            return
        _activeDriver = None
        try:
            self.agent_instance.destroy()
        except Exception as e:
            warnings.warn(f"PCLA agent failed to stop: {e!r}")
        try:  # never keep CarlaSimulation.destroy from removing the cars
            for sensor in self.agent_instance.sensor_interface._sensors_objects.values():
                sensor.stop()
                sensor.destroy()
            self._PCLA.CarlaDataProvider.cleanup()
        except Exception as e:
            warnings.warn(f"PCLA sensors failed to stop: {e!r}")
