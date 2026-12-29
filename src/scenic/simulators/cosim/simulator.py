from collections.abc import Collection
import enum
import math
import os
from os import PathLike
import random
from typing import Any

import pygame

from scenic.core.dynamics.actions import Action
from scenic.core.object_types import Object
from scenic.core.regions import PolygonalRegion
from scenic.core.scenarios import Scene
from scenic.core.simulators import (
    ObjectMissingInSimulation,
    Simulation,
    SimulationCreationError,
    Simulator,
)
from scenic.core.vectors import Orientation, Vector
from scenic.domains.driving.roads import Intersection, Road
from scenic.domains.driving.simulators import DrivingSimulation, DrivingSimulator
import scenic.simulators.carla.actions as carla_actions
import scenic.simulators.carla.utils.utils as utils
import scenic.simulators.carla.utils.visuals as visuals
from scenic.simulators.cosim.utils import bubble_utils, handoff_utils, network_utils
import scenic.simulators.cosim.utils.utils as _utils
from scenic.simulators.cosim.utils.utils import *
from scenic.simulators.metsr.client import (
    CoSimPose,
    METSRClient,
    METSRError,
    VehicleState,
)
from scenic.simulators.metsr.simulator import findRoute, locateFront, startTrip
from scenic.simulators.metsr.utils import (
    LaneMap,
    frontOffset,
    getMetsrCenter,
    metsrBearing,
    roadLevelFrontOffset,
    scenicToMETSR,
)
from scenic.syntax.veneer import verbosePrint

from .utils.global_route_planner import GlobalRoutePlanner

try:
    import carla
except ImportError as e:
    raise ModuleNotFoundError('CARLA scenarios require the "carla" Python package') from e


# Steps between updates in Scenic of the METS-R cars away from the bubble.
UPDATE_FREQUENCY = 5


class DrivenBy(enum.Enum):
    """The simulator driving a car in a co-simulation."""

    CARLA = enum.auto()
    METSR = enum.auto()


class CosimSimulator(DrivingSimulator):
    """Connection to METS-R and CARLA servers, which must already be running.

    Args:
        carla_map: Name of the CARLA map to load, or `None` to load `map_path` instead.
        map_path: Path to the OpenDRIVE map.
        xml_map: Path to the SUMO network of the same map.
        bubble_size: Size of the bubble around the ego, in meters.
        address: Host CARLA is running on.
        carla_port: Port CARLA is listening on.
        metsr_host: Host METS-R is running on.
        metsr_port: Port METS-R is listening on.
        timestep: Seconds per Scenic step. ``sim_timestep`` must be a multiple of it.
        sim_timestep: Seconds per tick of METS-R, as set when starting it, and of CARLA.
            At most 0.1.
        traffic_manager_port: Port of CARLA's traffic manager; by default, 6000 above
            ``carla_port``.
        metsr_sim_dir: Not used.
        timeout: Seconds to wait for CARLA to reply.
        verbose: Whether to print every message sent to and received from METS-R.
        render: Whether to show the camera view of the ego.
        record: Folder to save CARLA recordings in, or an empty string not to record.
        metsr_viz_port: Port of the METS-R map view, which is disabled for now.
        metsr_render_freq: Steps between updates of the METS-R map view.
        boundary_dist: Distance past the bubble's exits, in meters, within which the cars
            METS-R drives are shown in CARLA.
    """

    def __init__(
        self,
        carla_map: str | None,
        map_path: str | PathLike,
        xml_map: str | PathLike,
        bubble_size: float = 50,
        address: str = "127.0.0.1",
        carla_port: int = 2000,
        metsr_host: str = "localhost",
        metsr_port: int = 4000,
        timestep: float = 0.1,
        sim_timestep: float = 0.1,
        traffic_manager_port: int | None = None,
        metsr_sim_dir: str | PathLike | None = None,
        timeout: float = 20,
        verbose: bool = False,
        render: bool = True,
        record: str = "",
        metsr_viz_port: int = 8765,
        metsr_render_freq: int = 10,
        boundary_dist: float = 6,
    ) -> None:
        super().__init__()
        # TODO: rename these
        self.timestep = timestep
        self.sim_timestep = sim_timestep

        if self.timestep < self.sim_timestep:
            if self.sim_timestep % self.timestep == 0:
                self.sim_ticks_per_carla = int(self.sim_timestep / self.timestep)
                self.sim_ticks_per_metsr = 1
            else:
                assert (
                    False
                ), f"Cannot correctly identify timestep with metsr tick: {self.sim_timestep} and carla tick: {self.timestep}"
        elif self.timestep == self.sim_timestep:
            self.sim_ticks_per_metsr = self.sim_ticks_per_carla = 1
        else:
            assert (
                False
            ), f"Invalid timestep with METSR: {sim_timestep} and CARLA: {timestep}"

        self.map_path = map_path

        self.bubble_size = bubble_size
        self.boundary_dist = boundary_dist
        self.network_metadata = network_utils.load_network_metadata(xml_map)
        self.bubble_store = bubble_utils.BubbleStore(map_path, xml_map, bubble_size)
        self.render = render
        self.record = record
        self.metsr_sim_dir = metsr_sim_dir
        self.metsr_render_freq = metsr_render_freq

        verbosePrint(f"Connection to CARLA on port {carla_port}")
        self.carla_client = carla.Client(address, carla_port)
        self.carla_client.set_timeout(timeout)
        # TODO: decide how to handle the map paths
        if carla_map is not None:
            try:
                print(f"Loading carla world: {carla_map}")
                self.world = self.carla_client.load_world(carla_map)
            except Exception as e:
                raise RuntimeError(f"CARLA could not load world '{carla_map}'") from e
        else:
            print(f"Loading carla Map: {map_path}")
            if str(map_path).endswith(".xodr"):
                with open(map_path) as odr_file:
                    self.world = self.carla_client.generate_opendrive_world(
                        odr_file.read()
                    )
            else:
                raise RuntimeError("CARLA only supports OpenDrive maps")

        if traffic_manager_port is None:
            traffic_manager_port = carla_port + 6000
            assert (
                traffic_manager_port != metsr_port
            ), f"Specified Traffic manager port {traffic_manager_port} is not available"
        self.tm = self.carla_client.get_trafficmanager(traffic_manager_port)
        self.tm.set_synchronous_mode(True)
        settings = self.world.get_settings()
        settings.synchronous_mode = True
        print(f"Relaxed timestep restriction for testing?")
        assert sim_timestep <= 0.1, f"timestep must be less that 0.1"
        settings.fixed_delta_seconds = sim_timestep
        self.world.apply_settings(settings)
        verbosePrint("Map loaded in simulator.")

        # self.scenario_number = 0
        verbosePrint("Carla was initialized correctly proceeding to Metsr")
        self.metsr_viz_port = metsr_viz_port

        self.metsr_client = METSRClient(host=metsr_host, port=metsr_port, verbose=verbose)
        self.lane_map = LaneMap(self.metsr_client, xml_map)

        # TODO: restore the METS-R map view
        # if self.render:
        #     verbosePrint(f"Starting METS-R visualization server, client will timeout in 30 seconds")
        #     self.metsr_client.start_viz(server_port=self.metsr_viz_port, startup_timeout=60)
        #     print(f"Please connect to METS-R at port: {self.metsr_viz_port}")

        verbosePrint("Clients have successfully been initialized")

    # TODO: fix timestep
    def createSimulation(
        self, scene: Scene, *, timestep: float | None, **kwargs: Any
    ) -> "CosimSimulation":
        if timestep is not None and timestep != self.timestep:
            raise RuntimeError(
                "cannot customize timestep for individual CARLA simulations; "
                "set timestep when creating the CarlaSimulator instead"
            )
        return CosimSimulation(
            scene=scene,
            carla_client=self.carla_client,
            metsr_client=self.metsr_client,
            lane_map=self.lane_map,
            timestep=self.timestep,
            sim_ticks_per_carla=self.sim_ticks_per_carla,
            sim_ticks_per_metsr=self.sim_ticks_per_metsr,
            tm=self.tm,
            bubble_size=self.bubble_size,
            boundary_dist=self.boundary_dist,
            render=self.render,
            record=self.record,
            network_metadata=self.network_metadata,
            bubble_store=self.bubble_store,
            metsr_viz_port=self.metsr_viz_port,
            metsr_render_freq=self.metsr_render_freq,
            **kwargs,
        )

    def destroy(self) -> None:
        self.bubble_store.remove()
        # self.metsr_client.stop_viz()  # TODO: restore the METS-R map view
        self.metsr_client.close()
        super().destroy()
        settings = self.world.get_settings()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        self.world.apply_settings(settings)
        self.tm.set_synchronous_mode(False)


class CosimSimulation(DrivingSimulation):
    """A co-simulation, in which CARLA drives the cars in the bubble and METS-R the rest.

    Every object has a vehicle in METS-R; those in the bubble also have a CARLA actor.
    See `CosimSimulator` for the parameters not listed here.

    Args:
        lane_map: The `LaneMap` of METS-R's map.
        sim_ticks_per_carla: CARLA ticks per step.
        sim_ticks_per_metsr: METS-R ticks per step.
        tm: CARLA's traffic manager.
        network_metadata: The `NetworkMetadata` of METS-R's map.
        bubble_store: The simulator's `BubbleStore`.
    """

    providesOrientation = True

    def __init__(
        self,
        scene: Scene,
        carla_client: carla.Client,
        metsr_client: METSRClient,
        lane_map: LaneMap,
        timestep: float,
        sim_ticks_per_carla: int,
        sim_ticks_per_metsr: int,
        tm: carla.TrafficManager,
        render: bool,
        record: str,
        network_metadata: network_utils.NetworkMetadata,
        bubble_store: bubble_utils.BubbleStore,
        metsr_render_freq: int = 10,
        bubble_size: float = 100,
        metsr_viz_port: int = 8080,
        boundary_dist: float = 6,
        **kwargs: Any,
    ) -> None:
        self.carla_client = carla_client
        self.metsr_client = metsr_client
        self.lane_map = lane_map
        self.timestep = timestep
        self.sim_ticks_per_carla = sim_ticks_per_carla
        self.sim_ticks_per_metsr = sim_ticks_per_metsr
        self.tm = tm
        self.carla_world = self.carla_client.get_world()
        self.map = self.carla_world.get_map()
        self.blueprintLib = self.carla_world.get_blueprint_library()
        self.carla_cameraManager = None
        self.render = render
        self.record = record
        self.cameraManager = None

        self.next_pv_id = 0
        self.pv_id_map = {}  # METS-R ID of each object
        self.network_metadata = network_metadata
        self.bubble_store = bubble_store
        self._client_calls = []
        self.count = 0
        self.metsr_viz_port = metsr_viz_port
        self.metsr_render_freq = metsr_render_freq
        self.stream_url = f"ws://127.0.0.1:{self.metsr_viz_port}"
        self.metsr_lane_cache = {}

        self.bubble_size = bubble_size
        self.boundary_dist = boundary_dist
        self.workspace = scene.workspace
        self.carla_control_roads = {}  # METS-R roads which are co-simulated
        self.bubble_spawn_queue = set({})
        self.frozen_scenic_roads = []
        self.metsr_actors = set()  # Objects METS-R drives, and the ego
        self.carla_actors = set()  # Objects CARLA drives
        self.boundary_actors = {}  # CARLA obstacle of each METS-R car near an exit
        self.boundary_ids = []  # METS-R IDs of those cars, since METS-R last ticked
        self.metsr_road_lines = []
        self.spawn_points = self.carla_world.get_map().get_spawn_points()
        self.completed_route = {}  # Cars which finished their route
        self.new_objects = set()  # Objects created since updateObjects last ran
        self.grp = None
        self.update_frequency = UPDATE_FREQUENCY

        super().__init__(scene, timestep=timestep, **kwargs)

    def setup(self) -> None:
        self.metsr_client.reset()
        verbosePrint(f"Initializing METS-R visualization server")

        self.valid_metsr_roads = self.lane_map.roads
        self.metsr_connectors = handoff_utils.connector_roads(self.lane_map)

        self.bubble_store.load(self.workspace.network, self.network_metadata)

        self.grp = GlobalRoutePlanner(self.map, sampling_resolution=2.0)

        weather = self.scene.params.get("weather")
        if weather is not None:
            if isinstance(weather, str):
                self.carla_world.set_weather(getattr(carla.WeatherParameters, weather))
            elif isinstance(weather, dict):
                self.carla_world.set_weather(carla.WeatherParameters(**weather))

        if self.render:
            self.displayDim = (1280, 720)
            self.displayClock = pygame.time.Clock()
            self.camTransform = 0
            pygame.init()
            pygame.font.init()
            self.hud = visuals.HUD(*self.displayDim)
            self.display = pygame.display.set_mode(
                self.displayDim, pygame.HWSURFACE | pygame.DOUBLEBUF
            )
            self.cameraManager = None

        if self.record:
            print(f"starting recording")
            if not os.path.exists(self.record):
                os.mkdir(self.record)
            name = "{}/scenario{}.log".format(self.record, self.scenario_number)
            # Carla is looking for an absolute path, so convert it if necessary.
            name = os.path.abspath(name)
            self.carla_client.start_recorder(name)

        super().setup()
        # METS-R cars already near an exit; nothing has queried the cars' states yet.
        self.boundary_ids = self.metsr_client.query_boundary_vehicle(self.boundary_dist)
        self.updateBoundaryVehicles(self._collect_metsr_vehicle_data())

        # TODO: map each map to its ID in the METS-R map view
        self.map_id = 12

        world_map_name = self.map.name
        print(f"World map: {world_map_name}")
        # map_keys = {
        #     "Town01": 4,
        #     "Town02": 5,
        #     "Town03": 6,
        #     "Town04": 7,
        #     "Town05": 8,
        #     "Town06": 9
        # }

        # TODO: restore the METS-R map view
        # if self.render:
        #     print(f"Creating METS-R visualization server")
        #     build_metsr_vis_url(
        #         viz_url="https://engineering.purdue.edu/HSEES/METSRVis/",
        #         stream_url=self.stream_url,
        #         map_id=self.map_id,
        #         vehicle_id=self.getMetsrPrivateVehId(self.ego),
        #         vehicle_type=1,
        #     )
        #     print(f"Connect to Server at: {self.stream_url}")

        for obj in self.objects:
            if isinstance(obj.carlaActor, carla.Vehicle):
                obj.carlaActor.apply_control(
                    carla.VehicleControl(manual_gear_shift=False)
                )
        self.carla_world.tick()

        if self.render:
            camIndex = 0
            camPosIndex = 0
            egoActor = self.objects[0].carlaActor
            self.cameraManager = visuals.CameraManager(
                self.carla_world, egoActor, self.hud
            )
            self.cameraManager._transform_index = camPosIndex
            self.cameraManager.set_sensor(camIndex)
            self.cameraManager.set_transform(self.camTransform)

        # Lets the change of manual_gear_shift take effect.
        self.carla_world.tick()

        for obj in self.scene.objects:
            if obj.carla_actor_flag:
                if obj.speed is not None and obj.speed != 0:
                    raise RuntimeError(
                        f"object {obj} cannot have a nonzero initial speed "
                        "(this is not yet possible in CARLA)"
                    )

    def createObjectInMetsr(self, obj: Object) -> None:
        """Create a car in METS-R, driven by whichever simulator controls its lane.

        METS-R treats a lane as co-simulated if its road, or a road at either end of its
        intersection, has been given to the co-simulator.
        """
        offset = frontOffset(obj)
        vehicle_id = self.getMetsrPrivateVehId(obj)
        try:
            heading, front, locations = locateFront(self.lane_map, obj, offset)
            lane, remaining, route = findRoute(
                self.metsr_client, self.lane_map, locations, obj.destination
            )
            ends = {lane.source_road, lane.target_road}
            # No length is given: METS-R's default leaves room between CARLA's cars.
            if ends & self.carla_control_roads.keys():
                self.metsr_client.initialize_cosim_vehicle(
                    vehicle_id,
                    tuple(front),
                    metsrBearing(heading),
                    obj.speed,
                    route[-1],
                    None,
                )
            else:
                startTrip(self.metsr_client, vehicle_id, lane, remaining, route, None)
        except METSRError as e:
            raise SimulationCreationError(f"could not create {obj}: {e}") from e
        obj.route = route

    def createBackgroundCarInMetsr(self, obj: Object) -> None:
        """Create a car for METS-R to place at the start of a road outside the bubble.

        METS-R queues the car there until there is room, then drives it along a route of
        its own. A random origin is one of the roads not co-simulated now.
        """
        vehicle_id = self.getMetsrPrivateVehId(obj)
        try:
            destination = network_utils.getMetsrRoad(
                self.lane_map, obj.destination, "destination"
            )
            origin = network_utils.getMetsrRoad(self.lane_map, obj.origin, "origin")
            if origin is None:
                origins = [
                    road
                    for road in self.valid_metsr_roads
                    if road not in self.carla_control_roads and road != destination
                ]
                origins = random.sample(origins, len(origins))
            elif origin in self.carla_control_roads:
                raise METSRError(f"origin road {origin} is co-simulated")
            elif origin == destination:
                raise METSRError(f"origin and destination are both road {origin}")
            else:
                origins = [origin]
            for origin in origins:
                lane = next(l for l in self.lane_map.lanes if l.segment == origin)
                try:
                    # Only its end is used: METS-R may route differently.
                    _, _, route = findRoute(
                        self.metsr_client, self.lane_map, [(lane, None)], obj.destination
                    )
                except METSRError:
                    continue
                break
            else:
                raise METSRError(
                    f"METS-R has no route to {obj.destination} from those origins"
                )
            self.metsr_client.generate_trip_between_roads(
                vehicle_id, origin, route[-1], None
            )
        except METSRError as e:
            raise SimulationCreationError(f"could not create {obj}: {e}") from e
        # CARLA's path to it is planned once the car is in the bubble.
        obj.route = [route[-1]]

    def createObjectInCarla(self, obj: Object, update_velocity: bool = False) -> bool:
        """Create an object in CARLA where Scenic has it.

        Args:
            obj: The object.
            update_velocity: Whether to also give it its velocity in Scenic.

        Returns:
            Whether CARLA could spawn it. If not, it is added to `bubble_spawn_queue`.
        """
        blueprint = utils.getBlueprint(self.blueprintLib, obj)
        if obj.rolename is not None:
            blueprint.set_attribute("role_name", obj.rolename)

        if blueprint.has_attribute("is_invincible"):
            blueprint.set_attribute("is_invincible", "False")
        loc = utils.scenicToCarlaLocation(
            obj.position,
            world=self.carla_world,
            blueprint=obj.blueprint,
            snapToGround=obj.snapToGround,
        )
        rot = utils.scenicToCarlaRotation(obj.orientation)
        transform = carla.Transform(loc, rot)
        try:
            carlaActor = self.carla_world.spawn_actor(blueprint, transform)
        except Exception as e:
            if obj not in self.bubble_spawn_queue:
                self.bubble_spawn_queue.add(obj)
            return False

        obj.carlaActor = carlaActor
        carlaActor.set_simulate_physics(obj.physics)

        if isinstance(carlaActor, carla.Vehicle):
            # TODO: get dimensions at compile time, not simulation time
            extent = carlaActor.bounding_box.extent
            ex, ey, ez = extent.x, extent.y, extent.z
            # Ensure each extent is positive to work around CARLA issue #5841
            obj.width = ey * 2 if ey > 0 else obj.width
            obj.length = ex * 2 if ex > 0 else obj.length
            obj.height = ez * 2 if ez > 0 else obj.height
            carlaActor.apply_control(carla.VehicleControl(manual_gear_shift=True, gear=1))

        elif isinstance(carlaActor, carla.Walker):
            carlaActor.apply_control(carla.WalkerControl())
            controller_bp = self.blueprintLib.find("controller.ai.walker")
            controller = self.carla_world.try_spawn_actor(
                controller_bp, carla.Transform(), carlaActor
            )
            if controller is None:
                raise SimulationCreationError(
                    f"Unable to spawn carla controller for object {obj}"
                )
            obj.carlaController = controller

        obj.spawn_guard = 2
        obj.carla_actor_flag = True

        if update_velocity:
            velocity = carla.Vector3D(obj.velocity.x, -obj.velocity.y, obj.velocity.z)
            carlaActor.set_target_velocity(velocity)

        return True

    def createObjectInSimulator(self, obj: Object) -> None:
        """Create an object in METS-R and, if it is the ego, in CARLA.

        Other objects enter CARLA in `update_bubble_objects`, once they are in the bubble.
        """
        assert obj.origin, "All objects must have an origin"
        assert obj.destination, "All objects must have an destination"

        assert hasattr(
            obj, "carla_actor_flag"
        ), "All objects must have attribute: carla_actor_flag"
        if obj == self.objects[0]:
            self.ego = obj
            self.spawn_ego(obj)
            self.carla_actors.add(obj)
        else:
            if obj.placedByMetsr:
                self.createBackgroundCarInMetsr(obj)
            else:
                self.createObjectInMetsr(obj)
            if self.count == 0:
                self.metsr_client.tick()
            obj.carla_actor_flag = False
            obj.spawn_guard = 0
        self.metsr_actors.add(obj)
        obj.active_autopilot = False
        self.new_objects.add(obj)

    def spawn_ego(self, obj: Object) -> None:
        """Create the ego in both simulators, after taking over its bubble's roads."""
        _, selection = self._refresh_bubble(obj)
        self.freeze_roads(selection.entering)
        self.metsr_client.tick()

        self.createObjectInMetsr(obj)
        self.metsr_client.tick()

        spawn_success = self.createObjectInCarla(obj)
        assert spawn_success, f"Invalid spawn selection point at : {obj.position}"

    def getCarlaProperties(
        self, obj: Object, properties: Collection[str]
    ) -> dict[str, Any]:
        """Get an object's dynamic properties from its CARLA actor."""
        carlaActor = obj.carlaActor
        currTransform = carlaActor.get_transform()
        currLoc = currTransform.location
        currRot = currTransform.rotation
        currVel = carlaActor.get_velocity()
        currAngVel = carlaActor.get_angular_velocity()

        position = utils.carlaToScenicPosition(currLoc)
        velocity = utils.carlaToScenicPosition(currVel)
        speed = math.hypot(*velocity)
        angularSpeed = utils.carlaToScenicAngularSpeed(currAngVel)
        angularVelocity = utils.carlaToScenicAngularVel(currAngVel)
        orientation = utils.carlaToScenicOrientation(currRot)
        elevation = utils.carlaToScenicElevation(currLoc)

        values = dict(
            position=position,
            velocity=velocity,
            speed=speed,
            angularSpeed=angularSpeed,
            angularVelocity=angularVelocity,
            orientation=orientation,
            elevation=elevation,
        )
        return values

    def getMetsrProperties(
        self, obj: Object, properties: Collection[str]
    ) -> dict[str, Any]:
        """Get an object's dynamic properties from `obj_data_cache`."""
        state = self.obj_data_cache[obj]
        speed = state.speed
        position, bearing = getMetsrCenter(state, obj)
        orientation = Orientation._fromHeading(bearing)
        velocity = Vector(0, speed, 0).rotatedBy(bearing)
        angularSpeed = 0
        angularVelocity = Vector(0, 0, 0)

        values = dict(
            position=position,
            velocity=velocity,
            speed=speed,
            angularSpeed=angularSpeed,
            angularVelocity=angularVelocity,
            orientation=orientation,
            elevation=position.z,
        )
        return values

    def getProperties(self, obj: Object, properties: set[str]) -> dict[str, Any] | None:
        """Get an object's dynamic properties from the simulator driving it.

        Returns:
            The properties, or `None` to keep the current ones if METS-R drives the object
            and its state was not queried at this step.
        """
        assert hasattr(
            obj, "carla_actor_flag"
        ), f"Object is not assigned properly to a simulator instance"
        # The ego's spawn_guard is never counted down, so it always reads from CARLA.
        if (obj.carla_actor_flag and obj.spawn_guard == 0) or obj is self.ego:
            properties = self.getCarlaProperties(obj, properties)
        else:
            if obj in self.obj_data_cache:
                properties = self.getMetsrProperties(obj, properties)
            else:
                properties = None
        return properties

    def getDrivingSimulator(self, obj: Object) -> DrivenBy:
        """Get the simulator driving a car at this step."""
        # The proxy is the same for a car and for Scenic's stand-in for it.
        car = obj._dynamicProxy
        if any(car is actor._dynamicProxy for actor in self.carla_actors):
            return DrivenBy.CARLA
        return DrivenBy.METSR

    def actionsAreCompatible(self, agent: Object, actions: tuple[Action, ...]) -> bool:
        """Check whether an agent can take the given actions at this step.

        Outside the bubble, cars accept only co-simulation actions: see
        `Car.canTakeActions`.
        """
        if not super().actionsAreCompatible(agent, actions):
            return False
        return agent.canTakeActions(actions)

    def updateObjects(self) -> None:
        """Update the objects in Scenic, after setup and after every step.

        Cars in the bubble, on a road leading into it or within `boundary_dist` of an exit
        are updated every time, others every `update_frequency` steps. The next `step`
        reuses the states queried here, as METS-R does not tick in between.
        """
        self.boundary_ids = self.metsr_client.query_boundary_vehicle(self.boundary_dist)
        if self.count % self.update_frequency == 0:
            objects = self.carla_actors | self.metsr_actors
        else:
            bubble_segments = handoff_utils.getBubbleSegments(
                self.metsr_connectors, self.carla_control_roads
            )
            ids = self.metsr_client.query_on_road_vehicles(bubble_segments)
            ids += self.boundary_ids
            nearby = handoff_utils.getBoundaryCars(ids, self.pv_id_map, self.carla_actors)
            objects = self.carla_actors | self.new_objects | set(nearby)
        self.obj_data_cache = self._collect_metsr_vehicle_data(list(objects))
        self.new_objects.clear()
        super().updateObjects()

    def _updateEnteringCars(self, cars: set[Object]) -> None:
        """Update cars in Scenic which entered the bubble after `updateObjects` ran.

        CARLA spawns a car where Scenic has it, so this must come first. The states of the
        cars must be in `obj_data_cache`.
        """
        for car in cars:
            for prop, value in self.getMetsrProperties(car, {}).items():
                setattr(car, prop, value)
            # As in Scenic's updateObjects
            car._invalidateDerivedProperties(self.providesOrientation)
            car._clearCaches()

    def getMetsrPrivateVehId(self, obj: Object) -> int:
        """Get the METS-R ID of an object, assigning a new one if it has none."""
        if obj not in self.pv_id_map:
            self.pv_id_map[obj] = self.next_pv_id
            self.next_pv_id += 1
        return self.pv_id_map[obj]

    def tick_carla(self) -> None:
        """Advance CARLA by one step."""
        for _ in range(self.sim_ticks_per_carla):
            self.carla_world.tick()

    def tick_metsr(self) -> None:
        """Advance METS-R by one step."""
        for _ in range(self.sim_ticks_per_metsr):
            self.metsr_client.tick()

    def _refresh_bubble(
        self, obj: Object
    ) -> tuple[bubble_utils.Bubble, bubble_utils.BubbleRoadSelection]:
        """Get the bubble of an object's road and the roads to take over and release.

        Also sets the object's `bubble` to the region of the bubble.
        """
        anchor = bubble_utils.anchor_road(self.map, obj, self.bubble_store.topology)
        bubble = self.bubble_store.get_bubble_for_anchor(anchor)
        selection = bubble_utils.classify_bubble_roads(bubble, self.carla_control_roads)
        obj.bubble = bubble.region
        return bubble, selection

    def step(self) -> None:
        """Move the bubble with the ego, then advance and synchronize both simulators."""
        _, selection = self._refresh_bubble(self.ego)
        frozen = self.freeze_roads(selection.entering)
        # METS-R has not ticked, so updateObjects' states are current unless roads were
        # taken over or cars created since.
        if frozen or self.count == 0:
            self.obj_data_cache = self._collect_metsr_vehicle_data()
        elif self.new_objects:
            self.obj_data_cache |= self._collect_metsr_vehicle_data(
                list(self.new_objects)
            )
        if frozen or self.count == 0 or self.new_objects:
            self.boundary_ids = self.metsr_client.query_boundary_vehicle(
                self.boundary_dist
            )
        vehicle_data = self.obj_data_cache
        entering = {
            obj
            for obj, state in vehicle_data.items()
            if state.cosim_controlled and obj not in self.carla_actors
        }
        if frozen:
            self._updateEnteringCars(entering)
        # Before spawning cars, so a car taken over loses its obstacle first.
        self.updateBoundaryVehicles(vehicle_data)
        self.update_bubble_objects(vehicle_data, entering)

        self.tick_carla()
        # Before the poses, so a car handed back is moved only once.
        self.tick_metsr()
        # Still current for these cars: METS-R's tick does not move them.
        segments = self.synchronize_clients(vehicle_data)
        released = handoff_utils.releasable_roads(
            selection.leaving, segments, self.metsr_connectors
        )
        # After the poses, as METS-R requires.
        self.release_roads(released)

        if self.render:
            self.cameraManager.render(self.display)
            pygame.display.flip()
            # TODO: restore the METS-R map view
            # if self.count % self.metsr_render_freq == 0:
            #     try:
            #         self.metsr_client.render()
            #     except Exception as e:
            #         if self.count % 100 == 0:
            #             print(f"Warning no registered connection to streaming client")

        self.count += 1

    def synchronize_clients(
        self, vehicle_data: dict[Object, VehicleState]
    ) -> dict[Object, str | None]:
        """Send METS-R the poses of the cars CARLA drives, handing back those which left.

        Cars other than the ego which reach their destination are removed from CARLA.

        Args:
            vehicle_data: METS-R's state of each car, queried before METS-R ticked.

        Returns:
            The road or connector METS-R has each car still in CARLA on.
        """
        updates, segments = self._build_cosim_poses(vehicle_data)
        segments.update(self._apply_cosim_poses(updates, vehicle_data))

        for obj in list(segments):
            if obj is not self.ego and obj in self.completed_route:
                self.remove_bubble_object(obj)
                del segments[obj]
        return segments

    def _build_cosim_poses(
        self, vehicle_data: dict[Object, VehicleState]
    ) -> tuple[list[tuple[Object, CoSimPose, bool]], dict[Object, str | None]]:
        """Build the poses to send to METS-R of the cars CARLA drives.

        Args:
            vehicle_data: METS-R's state of each car, queried before METS-R ticked.

        Returns:
            Each car with its pose and whether the pose hands it back to METS-R, and the
            road or connector METS-R has each car CARLA is still spawning on. Those cars
            get no pose.

        Raises:
            RuntimeError: If CARLA has removed a car it drives, likely in a deadlock.
        """
        updates = []
        spawning = {}
        for obj in list(self.carla_actors):
            if not obj.carlaActor.is_alive:
                raise RuntimeError(f"CARLA actor {obj} is no longer alive")
            transform = obj.carlaActor.get_transform()
            recorded = vehicle_data[obj].segment
            location = transform.location
            # CARLA is still spawning it.
            if (location.x, location.y, location.z) == (0, 0, 0):
                spawning[obj] = recorded
                continue
            heading = utils.carlaToScenicHeading(transform.rotation)
            position = utils.carlaToScenicPosition(location)
            velocity = obj.carlaActor.get_velocity()
            # The point METS-R uses as the vehicle's position, so both agree on its road
            front = scenicToMETSR(position, heading, roadLevelFrontOffset(obj))
            lane = handoff_utils.metsr_lane_under(
                self.lane_map, self.metsr_connectors, front, heading, recorded
            )
            lane = handoff_utils.pose_lane(
                lane, self.carla_control_roads, obj is self.ego
            )
            handback = lane is not None and not handoff_utils.is_cosimulated(
                lane, self.carla_control_roads
            )
            pose = CoSimPose(
                id=self.getMetsrPrivateVehId(obj),
                position=tuple(front),
                bearing=metsrBearing(heading),
                speed=math.hypot(velocity.x, velocity.y, velocity.z),
                segment=lane.segment if lane is not None else None,
            )
            updates.append((obj, pose, handback))
        return updates, spawning

    def _apply_cosim_poses(
        self,
        updates: list[tuple[Object, CoSimPose, bool]],
        vehicle_data: dict[Object, VehicleState],
    ) -> dict[Object, str | None]:
        """Send poses to METS-R, then remove the cars it took back from CARLA.

        Args:
            updates: Cars, poses and handbacks from `_build_cosim_poses`.
            vehicle_data: METS-R's state of each car, queried before METS-R ticked.

        Returns:
            The road or connector METS-R has each car still in CARLA on.

        Raises:
            METSRError: If METS-R did not take back exactly the cars handed back.
        """
        segments = {}
        released = self.metsr_client.teleport_cosim_vehicle(
            [pose for _, pose, _ in updates]
        )
        for (obj, pose, handback), was_released in zip(updates, released):
            veh_data = vehicle_data[obj]
            if was_released != handback:
                action = "hand back" if handback else "update the pose of"
                raise METSRError(f"METS-R did not {action} vehicle {pose.id}")
            if handback:
                self.remove_bubble_object(obj)
                continue
            segment = pose.segment if pose.segment is not None else veh_data.segment
            segments[obj] = segment
            if (
                segment is not None
                and segment == veh_data.destination
                and obj not in self.completed_route
            ):
                if obj is not self.ego:
                    # METS-R cannot see it arrive.
                    self.metsr_client.reach_dest([pose.id])
                self._mark_route_complete(obj)
        return segments

    def _mark_route_complete(self, obj: Object) -> None:
        """Record that a car has finished its route."""
        self.completed_route[obj] = True

    def update_bubble_objects(
        self, vehicle_data: dict[Object, VehicleState], entering: set[Object]
    ) -> None:
        """Create the cars which entered the bubble in CARLA.

        If CARLA has no room for a car, it is tried again on a later step. Cars which are
        neither in traffic nor queued in METS-R are marked as having finished their route.

        Args:
            vehicle_data: METS-R's states of cars; those without one are not checked.
            entering: Cars METS-R has stopped driving which CARLA does not drive yet.
        """
        for obj in self.objects[1:]:
            obj.spawn_guard = max(0, obj.spawn_guard - self.sim_ticks_per_carla)

            if obj in self.completed_route:
                continue
            if obj.carla_actor_flag:
                continue
            veh_data = vehicle_data.get(obj)
            if veh_data is not None and veh_data.segment is None:
                if veh_data.queued_road is None:
                    self._mark_route_complete(obj)
                continue

            if obj in entering:
                success = self.createObjectInCarla(obj, update_velocity=True)
                if success:
                    print(
                        f"creating Obj: {obj} : METS-R properties were: "
                        f"{veh_data.position[:2]} with road: {veh_data.segment} "
                        f"at {self.count}"
                    )
                    self.carla_actors.add(obj)
                    self.metsr_actors.discard(obj)

    def updateBoundaryVehicles(self, vehicle_data: dict[Object, VehicleState]) -> None:
        """Show the cars METS-R drives just past the bubble's exits in CARLA.

        Each car in `boundary_ids` gets an obstacle without physics, which stays where
        METS-R has the car until the next step. METS-R keeps driving the car, so it is not
        added to `carla_actors`.

        Args:
            vehicle_data: METS-R's current state of at least these cars.
        """
        cars = handoff_utils.getBoundaryCars(
            self.boundary_ids, self.pv_id_map, self.carla_actors
        )
        for car in list(self.boundary_actors):
            if car not in cars:
                self._removeBoundaryActor(car)
        for car in cars:
            position, heading = getMetsrCenter(vehicle_data[car], car)
            rotation = utils.scenicToCarlaRotation(Orientation._fromHeading(heading))
            actor = self.boundary_actors.get(car)
            if actor is None or not actor.is_alive:
                actor = self._spawnBoundaryActor(car, position, rotation)
            location = utils.scenicToCarlaLocation(position)
            if car.snapToGround:
                # CARLA's road level, instead of METS-R's.
                location.z = self.map.get_waypoint(location).transform.location.z
            # Without physics it cannot settle onto the road.
            box = actor.bounding_box
            location.z += handoff_utils.getRestingHeight(box.extent.z, box.location.z)
            actor.set_transform(carla.Transform(location, rotation))

    def _spawnBoundaryActor(
        self, car: Object, position: Vector, rotation: carla.Rotation
    ) -> carla.Actor:
        """Create the CARLA obstacle of a car METS-R drives.

        Args:
            car: The car.
            position: Its center, at road level.
            rotation: Its rotation in CARLA.

        Raises:
            SimulationCreationError: If CARLA has no room for it.
        """
        blueprint = utils.getBlueprint(self.blueprintLib, car)
        name = f"metsr_boundary_{self.getMetsrPrivateVehId(car)}"
        blueprint.set_attribute("role_name", name)
        location = utils.scenicToCarlaLocation(
            position,
            world=self.carla_world,
            blueprint=car.blueprint,
            snapToGround=car.snapToGround,
        )
        transform = carla.Transform(location, rotation)
        actor = self.carla_world.try_spawn_actor(blueprint, transform)
        if actor is None:
            raise SimulationCreationError(
                f"CARLA could not show {car}, which METS-R drives, at {location}"
            )
        # At once, so that it is always cleaned up.
        self.boundary_actors[car] = actor
        actor.set_simulate_physics(False)
        return actor

    def _removeBoundaryActor(self, car: Object) -> None:
        """Remove the CARLA obstacle of a car METS-R drives."""
        actor = self.boundary_actors.pop(car)
        if actor.is_alive:
            actor.destroy()

    def freeze_roads(self, keys: Collection[str]) -> list[str]:
        """Take over METS-R roads for co-simulation.

        Returns:
            The roads taken over: those given, except any METS-R does not have.

        Raises:
            METSRError: If METS-R refuses to hand over a road.
        """
        keys = set(keys)
        for key in keys:
            assert (
                key not in self.carla_control_roads
            ), "Attempted to freeze already frozen lane"
        requested = sorted(key for key in keys if key in self.valid_metsr_roads)
        if not requested:
            return []
        blocked = self.metsr_client.set_cosim_road(requested)
        if blocked:
            raise METSRError(f"METS-R refused to hand over roads {blocked}")
        for key in requested:
            self.carla_control_roads[key] = True
        return requested

    def release_roads(self, keys: Collection[str]) -> None:
        """Give co-simulated roads back to METS-R.

        Roads METS-R cannot take back yet stay co-simulated.
        """
        keys = set(keys)
        for key in keys:
            assert key in self.carla_control_roads, "Attempted to release non frozen lane"
        requested = sorted(key for key in keys if key in self.valid_metsr_roads)
        print(f"Freezing roads: {requested}")
        if not requested:
            return
        blocked = self.metsr_client.release_cosim_road(requested)
        for key in requested:
            if key not in blocked:
                del self.carla_control_roads[key]

    def destroy_carla_obj(self, obj: Object) -> None:
        """Destroy the CARLA actor of an object, if it has one."""
        if obj.carlaActor is not None:
            if isinstance(obj.carlaActor, carla.Vehicle):
                obj.carlaActor.set_autopilot(False, self.tm.get_port())
            if isinstance(obj.carlaActor, carla.Walker):
                obj.cralaController.stop()
                obj.carlaController.destroy()
            obj.carlaActor.destroy()
            obj.carlaActor = None

    def remove_bubble_object(self, obj: Object, destroy: bool = True) -> None:
        """Stop driving a car with CARLA.

        Args:
            obj: The car.
            destroy: Whether to also destroy its CARLA actor.
        """
        if obj.isAutopilotRequested() and obj.active_autopilot:
            obj.active_autopilot = not (_utils.disable_carla_autopilot(obj, self.tm))
        if destroy:
            self.destroy_carla_obj(obj)
        obj.carla_actor_flag = False
        self.carla_actors.remove(obj)
        self.metsr_actors.add(obj)

    def destroy(self) -> None:
        # First, in case a later step fails.
        for car in list(self.boundary_actors):
            self._removeBoundaryActor(car)

        verbosePrint(f"Closing METS-R visualization server")

        if self.metsr_client.verbose:
            print("Client Messages Log:")
            print("[")
            for call in self.client._messagesLog:
                print(f"    {call},")
            print("]")

        for obj in self.carla_actors:
            if obj.carlaActor is not None:
                if isinstance(obj.carlaActor, carla.Vehicle):
                    obj.carlaActor.set_autopilot(False, self.tm.get_port())
                if isinstance(obj.carlaActor, carla.Walker):
                    obj.carlaController.stop()
                    obj.carlaController.destroy()
                if hasattr(obj, "pcla"):
                    obj.pcla.cleanup()
                obj.carlaActor.destroy()
        if self.render and self.cameraManager:
            self.cameraManager.destroy_sensor()

        self.carla_client.stop_recorder()

        super().destroy()

    def executeActions(self, allActions: dict[Object, tuple[Action, ...]]) -> None:
        """Send the requests of every agent's actions to the simulator driving it."""
        super().executeActions(allActions)
        accelerations = {}
        for obj in self.agents:
            if self.getDrivingSimulator(obj) is DrivenBy.CARLA:
                self._executeCarlaRequests(obj)
            else:
                self._executeMetsrRequests(obj, accelerations)
        # METS-R rejects requests which have no records.
        if accelerations:
            self.metsr_client.control_vehicle(
                list(accelerations), list(accelerations.values())
            )

    def _executeCarlaRequests(self, obj: Object) -> None:
        """Send CARLA the autopilot change or the controls a car it drives requested."""
        requested = obj.isAutopilotRequested()
        # Turn it off before sending controls, for a smooth change.
        if obj.active_autopilot and not requested:
            obj.active_autopilot = not (_utils.disable_carla_autopilot(obj, self.tm))
        elif requested and not obj.active_autopilot:
            self._enableCarlaAutopilot(obj)
            # Drop this step's controls.
            obj._control = None
        else:
            ctrl = obj._control
            if ctrl is not None:
                obj.carlaActor.apply_control(ctrl)
                obj._control = None

    def _enableCarlaAutopilot(self, obj: Object) -> None:
        """Turn on CARLA's autopilot as a car's last `SetAutopilotAction` requested.

        Traffic manager settings given while METS-R drove the car take effect here.
        """
        request = obj.autopilot_request
        if request.path is None:
            path = network_utils.getCarlaPath(self.metsr_client, self.grp, obj)
            self.tm.set_path(obj.carlaActor, path)
        carla_actions.SetAutopilotAction.applyTo(request, obj, self)
        obj.active_autopilot = True

    def _executeMetsrRequests(self, obj: Object, accelerations: dict[int, float]) -> None:
        """Send the trajectory, and collect the acceleration, of a car METS-R drives.

        Args:
            obj: The car.
            accelerations: Acceleration to send for each METS-R ID, updated in place.
        """
        vehicle_id = self.getMetsrPrivateVehId(obj)
        if obj.trajectory and not obj.trajectory_is_active:
            metsr_trajectory = network_utils.generate_metsr_trajectory(
                self.network_metadata, network_utils.getRemainingLanes(obj)
            )
            if metsr_trajectory:
                self.metsr_client.update_vehicle_route(vehicle_id, metsr_trajectory)
                # Sent once per trajectory.
                obj.trajectory_is_active = True
        if not obj.isAutopilotRequested():
            accelerations[vehicle_id] = obj.target_acceleration

    def _collect_metsr_vehicle_data(
        self, objects: list[Object] | None = None
    ) -> dict[Object, VehicleState]:
        """Query METS-R's state of the given objects, by default all of them."""
        if objects is None:
            objects = self.objects
        obj_veh_ids = [self.getMetsrPrivateVehId(obj) for obj in objects]
        states = self.metsr_client.query_vehicle(obj_veh_ids)
        return dict(zip(objects, states))
