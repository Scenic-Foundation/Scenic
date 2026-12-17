import enum
import math
import os
import random
import warnings

import pygame

from scenic.core.object_types import Object
from scenic.core.regions import PolygonalRegion
from scenic.core.simulators import (
    ObjectMissingInSimulation,
    Simulation,
    SimulationCreationError,
    Simulator,
)
from scenic.core.vectors import Orientation, Vector
from scenic.domains.driving.roads import Intersection, Lane, Road
from scenic.domains.driving.simulators import DrivingSimulation, DrivingSimulator
import scenic.simulators.carla.actions as carla_actions
from scenic.simulators.carla.blueprints import oldBlueprintNames
import scenic.simulators.carla.utils.utils as utils
import scenic.simulators.carla.utils.visuals as visuals
from scenic.simulators.cosim.utils import (  # Map data, bubbles, handoffs
    bubble_utils,
    handoff_utils,
    network_utils,
)
import scenic.simulators.cosim.utils.utils as _utils
from scenic.simulators.cosim.utils.utils import *
from scenic.simulators.metsr.client import (
    CoSimPose,
    METSRClient,
    METSRError,
    VehicleState,
)
from scenic.simulators.metsr.simulator import findRoute, locateFront, startTrip
from scenic.simulators.metsr.utils import (  # metsrBearing added
    LaneMap,
    frontOffset,
    metsrBearing,
    metsrToScenic,
    scenicToMETSR,
)
from scenic.syntax.veneer import verbosePrint

from .utils.global_route_planner import GlobalRoutePlanner

try:
    import carla
except ImportError as e:
    raise ModuleNotFoundError('CARLA scenarios require the "carla" Python package') from e


class DrivenBy(enum.Enum):
    """The simulator driving a car in a co-simulation."""

    CARLA = enum.auto()  # Inside the bubble
    METSR = enum.auto()  # Outside the bubble


def roadLevelFrontOffset(obj: Object) -> Vector:
    """Get the offset from a car's dynamic position to the point METS-R uses.

    During a simulation, the position is the car's center in x and y, at road level as in
    the CARLA interface. METS-R uses the middle of its front, also at road level.
    """
    return Vector(0, obj.length / 2, 0)


def getMetsrCenter(state: VehicleState, obj: Object) -> tuple[Vector, float]:
    """Get the Scenic position and heading of a car from its state in METS-R.

    Args:
        state: METS-R's state of the car.
        obj: The car, for its length.

    Returns:
        The center of the car, at road level, and its heading.
    """
    x, y, z = state.position  # Front of the car, in METS-R
    front = Vector(x, y, z if z is not None else 0)  # Road level if z is unknown
    heading = math.radians(-state.bearing)  # As a Scenic heading
    return metsrToScenic(front, heading, roadLevelFrontOffset(obj)), heading


class CosimSimulator(DrivingSimulator):
    def __init__(
        self,
        carla_map,
        map_path,
        xml_map,
        bubble_size=50,  # Might be good to add some logic for what a minimal bubble size is so users cannot make it too small
        address="127.0.0.1",
        carla_port=2000,
        metsr_host="localhost",  # Not sure what this actually means here
        metsr_port=4000,
        timestep=0.1,  # Not entirely sure what the distinction between timestep and sim_timestep is in metsr
        sim_timestep=0.1,
        traffic_manager_port=None,
        metsr_sim_dir=None,
        timeout=20,
        verbose=False,
        render=True,
        record="",
        metsr_viz_port=8765,
        metsr_render_freq=10,
        boundary_dist=6,  # Meters, from the start of a road leaving the bubble
    ):
        super().__init__()
        # TODO rename these this is terrible
        self.timestep = timestep
        self.sim_timestep = sim_timestep  # This should represent the timestep recorded in the METSR config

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
        self.boundary_dist = boundary_dist  # Given to every simulation
        self.network_metadata = network_utils.load_network_metadata(
            xml_map
        )  # METS-R map data, once
        self.bubble_store = bubble_utils.BubbleStore(
            map_path, xml_map, bubble_size
        )  # Stored bubbles
        self.render = render
        self.record = record
        self.metsr_sim_dir = metsr_sim_dir
        self.metsr_render_freq = metsr_render_freq

        # Setting up the Carla Simulator
        verbosePrint(f"Connection to CARLA on port {carla_port}")
        self.carla_client = carla.Client(address, carla_port)
        self.carla_client.set_timeout(timeout)
        """
        Need to figure out how to handle the map paths for this
        """
        if carla_map is not None:
            try:
                print(f"Loading carla world: {carla_map}")
                self.world = self.carla_client.load_world(carla_map)
            except Exception as e:
                raise RuntimeError(f"CARLA could not load world '{carla_map}'") from e
        else:
            print(f"Loading carla Map: {map_path}")
            # TODO figure out how to properly do the map handling here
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

        # Setting up Metsr simulator
        self.metsr_client = METSRClient(host=metsr_host, port=metsr_port, verbose=verbose)
        self.lane_map = LaneMap(self.metsr_client, xml_map)  # To place cars on its lanes

        # TODO: restore the METS-R map view
        # if self.render:
        #     verbosePrint(f"Starting METS-R visualization server, client will timeout in 30 seconds")
        #     self.metsr_client.start_viz(server_port=self.metsr_viz_port, startup_timeout=60)
        #     print(f"Please connect to METS-R at port: {self.metsr_viz_port}")

        verbosePrint("Clients have successfully been initialized")

    def createSimulation(self, scene, *, timestep, **kwargs):  # TODO: fix timestep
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
            boundary_dist=self.boundary_dist,  # Same distance for every simulation
            render=self.render,
            record=self.record,
            network_metadata=self.network_metadata,  # METS-R map data, shared by simulations
            bubble_store=self.bubble_store,  # Bubbles, loaded once and shared
            metsr_viz_port=self.metsr_viz_port,
            metsr_render_freq=self.metsr_render_freq,
            **kwargs,
        )

    def destroy(self):
        self.bubble_store.remove()  # Delete the stored bubbles once the simulator is done
        # self.metsr_client.stop_viz()  # TODO: restore the METS-R map view
        self.metsr_client.close()
        super().destroy()
        settings = self.world.get_settings()
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        self.world.apply_settings(settings)
        self.tm.set_synchronous_mode(False)


class CosimSimulation(DrivingSimulation):
    providesOrientation = True

    def __init__(
        self,
        scene,
        carla_client,
        metsr_client,
        lane_map,  # The `LaneMap` of METS-R's map
        timestep,
        sim_ticks_per_carla,
        sim_ticks_per_metsr,
        tm,
        render,
        record,
        network_metadata,  # `NetworkMetadata` of METS-R's map
        bubble_store,  # The simulator's `BubbleStore`
        metsr_render_freq=10,
        bubble_size=100,
        metsr_viz_port=8080,
        boundary_dist=6,  # Meters, as in CosimSimulator
        **kwargs,
    ):

        # Carla and metrs simulators
        self.carla_client = carla_client
        self.metsr_client = metsr_client
        self.lane_map = lane_map  # Where METS-R's lanes are, to create cars on them
        self.timestep = timestep  # Timestep for each step
        self.sim_ticks_per_carla = sim_ticks_per_carla
        self.sim_ticks_per_metsr = sim_ticks_per_metsr
        # Initializing CARLA params
        self.tm = tm  # Carla Traffic manager
        self.carla_world = self.carla_client.get_world()
        self.map = self.carla_world.get_map()
        self.blueprintLib = self.carla_world.get_blueprint_library()
        self.carla_cameraManager = None
        self.render = render
        self.record = record
        self.cameraManager = None

        # Initializing METSR params
        self.next_pv_id = 0
        self.pv_id_map = {}
        self.network_metadata = network_metadata  # Scenic <-> METS-R mappings
        self.bubble_store = bubble_store  # Precomputed bubbles of every road
        self._client_calls = []
        self.count = 0
        self.metsr_viz_port = metsr_viz_port
        self.metsr_render_freq = metsr_render_freq
        self.stream_url = f"ws://127.0.0.1:{self.metsr_viz_port}"
        self.metsr_lane_cache = {}

        # CoSim related params
        self.bubble_size = bubble_size
        self.boundary_dist = boundary_dist  # Sent to METS-R with every query
        self.workspace = scene.workspace
        self.carla_control_roads = {}
        self.bubble_spawn_queue = set({})
        self.frozen_scenic_roads = []
        self.metsr_actors = (
            set()
        )  # Objects with a METSR vehicle (every object, including the ego)
        self.carla_actors = set()  # Objects with a CARLA actor
        self.boundary_actors = {}  # CARLA obstacle of each METS-R car near an exit
        self.metsr_road_lines = []
        self.spawn_points = self.carla_world.get_map().get_spawn_points()
        self.completed_route = {}
        self.grp = None

        super().__init__(scene, timestep=timestep, **kwargs)

    def setup(self) -> None:
        """
        Docstring for setup

        Setup the simulation instance
        """
        # Updated version takes no arguements
        self.metsr_client.reset()
        # Start the visualization once
        verbosePrint(f"Initializing METS-R visualization server")

        self.valid_metsr_roads = self.lane_map.roads  # IDs of METS-R's roads
        self.metsr_connectors = handoff_utils.connector_roads(
            self.lane_map
        )  # Ends of its connectors

        self.bubble_store.load(
            self.workspace.network, self.network_metadata
        )  # Read or compute once

        self.grp = GlobalRoutePlanner(self.map, sampling_resolution=2.0)

        weather = self.scene.params.get("weather")
        if weather is not None:
            if isinstance(weather, str):
                self.carla_world.set_weather(getattr(carla.WeatherParameters, weather))
            elif isinstance(weather, dict):
                self.carla_world.set_weather(carla.WeatherParameters(**weather))

        # Setup HUD
        # self.render=False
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

        # Create objects.
        super().setup()
        # METS-R cars already near an exit; nothing has queried the cars' states yet.
        self.updateBoundaryVehicles(self._collect_metsr_vehicle_data())

        # TODO create a dict mapping for maps and IDS
        # Build METSR Visualization url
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

        # Set up camera manager and collision sensor for ego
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

        self.carla_world.tick()  ## allowing manualgearshift to take effect

        for obj in self.scene.objects:
            if obj.carla_actor_flag:
                if obj.speed is not None and obj.speed != 0:
                    raise RuntimeError(
                        f"object {obj} cannot have a nonzero initial speed "
                        "(this is not yet possible in CARLA)"
                    )

    def createObjectInMetsr(self, obj: Object) -> None:
        """Create a car in METS-R, controlled by whichever simulator controls its lane.

        METS-R treats a lane as co-simulated if its road, or a road at either end of its
        intersection, has been given to the co-simulator. Cars there are created under
        co-simulation; cars elsewhere are created for METS-R to drive.
        """
        offset = frontOffset(obj)  # From the center of the car to the point METS-R uses
        vehicle_id = self.getMetsrPrivateVehId(obj)  # The car's METS-R ID
        try:  # Any refusal from METS-R means the car cannot be created
            # The heading of the car's lane, and where its front is.
            heading, front, locations = locateFront(self.lane_map, obj, offset)
            lane, remaining, route = findRoute(
                self.metsr_client, self.lane_map, locations, obj.destination
            )  # The lane its front is on, and the roads to follow from there
            ends = {lane.source_road, lane.target_road}  # Roads deciding who controls it
            if ends & self.carla_control_roads.keys():  # Co-simulated, so CARLA drives it
                self.metsr_client.initialize_cosim_vehicle(
                    vehicle_id,  # The car's METS-R ID
                    tuple(front),  # Position of the front, as METS-R expects
                    metsrBearing(heading),  # Bearing, in degrees clockwise from North
                    obj.speed,  # Initial speed
                    route[-1],  # Destination road
                    None,  # No length: METS-R's default, which leaves room between CARLA's cars
                )
            else:  # METS-R drives it
                startTrip(
                    self.metsr_client, vehicle_id, lane, remaining, route, None  # As above
                )
        except METSRError as e:  # Scenic's error for objects it could not create
            raise SimulationCreationError(f"could not create {obj}: {e}") from e
        obj.route = route  # Roads to follow, for CARLA's autopilot

    def _getBlueprint(self, obj: Object) -> carla.ActorBlueprint:
        """Get the CARLA blueprint of an object, with its color.

        Args:
            obj: The object. If CARLA only has an older version of its blueprint, its
                ``blueprint`` is changed to that one.
        """
        try:
            blueprint = self.blueprintLib.find(obj.blueprint)
        except IndexError as e:
            found = False
            if obj.blueprint in oldBlueprintNames:
                for oldName in oldBlueprintNames[obj.blueprint]:
                    try:
                        blueprint = self.blueprintLib.find(oldName)
                        found = True
                        warnings.warn(
                            f"CARLA blueprint {obj.blueprint} not found; "
                            f"using older version {oldName}"
                        )
                        obj.blueprint = oldName
                        break
                    except IndexError:
                        continue
            if not found:
                raise SimulationCreationError(
                    f"Unable to find blueprint {obj.blueprint}" f" for object {obj}"
                ) from e
        if blueprint.has_attribute("color") and obj.color is not None:
            c = obj.color
            c_str = f"{int(c.r*255)},{int(c.g*255)},{int(c.b*255)}"
            blueprint.set_attribute("color", c_str)
        return blueprint

    def createObjectInCarla(self, obj: Object, update_velocity: bool = False) -> None:
        """
        Docstring for createObjectInCarla

        :param obj: Cosimulation car object
        :type obj: Scenic Object
        """
        blueprint = self._getBlueprint(obj)  # Its model and color
        if obj.rolename is not None:
            blueprint.set_attribute("role_name", obj.rolename)

        # set walker as not invincible
        if blueprint.has_attribute("is_invincible"):
            blueprint.set_attribute("is_invincible", "False")
        # Set up transform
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
                print(f"Exception: {e}")
                print(
                    f"Failed to spawn actor {obj.name} in position: {transform.location}, and Scenic Pos {obj.position} with rot {rot}"
                )
                out, danger_veh = _utils.within_threshold_to(
                    obj, self.carla_actors, verbose=True
                )
                veh_data = self._collect_metsr_vehicle_data([obj, danger_veh])
                if out:
                    print(f"Within thershold to: {out} with danger veh: {danger_veh}")
                    print(
                        f"Failed spawn was: {obj.name}, collision caused by: {danger_veh.name}"
                    )
                    print(f"Displaying Collision veh details")
                    for veh in [obj, danger_veh]:
                        print("Metsr rep ", *veh_data[veh].position[:2])  # Its x and y
                        print(f"Scenic rep: {veh.position}")
                else:
                    print(f"No collision detected")
                    print(veh_data[obj])
                self.bubble_spawn_queue.add(obj)

            assert carlaActor is not None, f"why?"
            return False

        obj.carlaActor = carlaActor
        carlaActor.set_simulate_physics(obj.physics)

        if isinstance(carlaActor, carla.Vehicle):
            # TODO should get dimensions at compile time, not simulation time
            extent = carlaActor.bounding_box.extent
            ex, ey, ez = extent.x, extent.y, extent.z
            # Ensure each extent is positive to work around CARLA issue #5841
            obj.width = ey * 2 if ey > 0 else obj.width
            obj.length = ex * 2 if ex > 0 else obj.length
            obj.height = ez * 2 if ez > 0 else obj.height
            carlaActor.apply_control(carla.VehicleControl(manual_gear_shift=True, gear=1))

        elif isinstance(carlaActor, carla.Walker):
            carlaActor.apply_control(carla.WalkerControl())
            # spawn walker controller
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
        """
        Docstring for createObjectInSimulator

        Spawn the object in the appropriate simulator
            (i) Ego is spawned in both simulators
            (ii)Ticks metsr to allow the vehicle to enter the road if the simulation has not started

        """
        assert obj.origin, "All objects must have an origin"
        assert obj.destination, "All objects must have an destination"

        assert hasattr(
            obj, "carla_actor_flag"
        ), "All objects must have attribute: carla_actor_flag"
        if obj == self.objects[0]:  # Special handling for ego
            self.ego = obj
            self.spawn_ego(obj)
            self.carla_actors.add(obj)  # CARLA drives the ego from the start
        else:
            self.createObjectInMetsr(obj)
            if self.count == 0:
                self.metsr_client.tick()  # allow obj to enter road if possible
            obj.carla_actor_flag = False
            obj.spawn_guard = 0
        self.metsr_actors.add(obj)  # Every object has a METSR vehicle
        obj.active_autopilot = False  # Whether CARLA's autopilot drives it now

    def spawn_ego(self, obj: Object) -> None:
        """
        docstring for spawn_ego

        :param ego: Simulation ego object
        :type ego: EgoCar

        Special handling for spawning the Ego vehicle
            (1) Collect exact spawn location to define bubbble region
            (2) Freeze CoSimulated regions inside METSR
            (3) Create ego in METSR at its spawn location, under co-simulation
            (4) Spawn ego inside CARLA
        """
        _, selection = self._refresh_bubble(
            obj
        )  # Stored bubble of the ego's starting road
        self.freeze_roads(selection.entering)  # Freeze lanes according to Ego Spawn
        self.metsr_client.tick()

        self.createObjectInMetsr(obj)  # Set the METSR vehicle origin to match ego spawn
        self.metsr_client.tick()  # Allow the vehicle to spawn

        spawn_success = self.createObjectInCarla(
            obj
        )  # spawn ego in updated location and update orientation
        assert spawn_success, f"Invalid spawn selection point at : {obj.position}"

    def getCarlaProperties(
        self, obj: Object, properties: dict
    ) -> dict[str, float | Vector | int]:
        """
        Docstring for getCarlaProperties

        :param obj: Cosimulation car object
        :type obj: Scenic Object

        return objects properties from the Carla simulator
        """
        # Extract Carla properties
        carlaActor = obj.carlaActor
        currTransform = carlaActor.get_transform()
        currLoc = currTransform.location
        currRot = currTransform.rotation
        currVel = carlaActor.get_velocity()
        currAngVel = carlaActor.get_angular_velocity()

        # Prepare Scenic object properties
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
        self, obj: object, properties: dict
    ) -> dict[str, float | Vector | int]:
        """
        Docstring for getMetsrProperties

        :param obj: Cosimulation car object
        :type obj: Scenic Object

        return objects properties from the METSR simulator
        """
        state = self.obj_data_cache[obj]  # METS-R's `VehicleState` of the car
        speed = state.speed  # Meters per second
        position, bearing = getMetsrCenter(state, obj)  # Shared with the obstacles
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

    def getProperties(
        self, obj: Object, properties: dict
    ) -> dict[str, float | Vector | int]:
        """
        Docstring for getProperties

        :param obj: Cosimulation car object
        :type obj: Scenic Object

        return objects properties for any CoSim object
        """
        assert hasattr(
            obj, "carla_actor_flag"
        ), f"Object is not assigned properly to a simulator instance"
        # The ego's spawn_guard is never counted down, so it always reads from CARLA.
        if (obj.carla_actor_flag and obj.spawn_guard == 0) or obj is self.ego:
            properties = self.getCarlaProperties(obj, properties)
        else:
            properties = self.getMetsrProperties(obj, properties)
        return properties

    def getDrivingSimulator(self, obj: Object) -> DrivenBy:
        """Get the simulator driving a car at this step.

        Args:
            obj: A car of this simulation.

        Returns:
            `DrivenBy.CARLA` if CARLA drives the car, otherwise `DrivenBy.METSR`.
        """
        car = obj._dynamicProxy  # The same for a car and for Scenic's stand-in for it
        if any(car is actor._dynamicProxy for actor in self.carla_actors):
            return DrivenBy.CARLA
        return DrivenBy.METSR

    def actionsAreCompatible(self, agent: Object, actions: tuple) -> bool:
        """Check whether an agent can take the given actions at this step.

        Each action must accept the agent, as in Scenic, and the car must accept the
        actions: outside the bubble, only co-simulation actions (see `Car.canTakeActions`).

        Args:
            agent: The agent which wants to take the actions.
            actions: The actions it wants to take.

        Returns:
            Whether it can take them. If not, Scenic raises an `InvalidScenarioError`.
        """
        if not super().actionsAreCompatible(agent, actions):
            return False
        return agent.canTakeActions(actions)

    def updateObjects(self) -> None:
        """
        Docstring for updateObjects

        Read every object's METSR state in one query, then update each object in Scenic,
        as METSRSim's METS-R interface:
            (1) Scenic calls this after setup and after every step
            (2) getMetsrProperties reads the states from obj_data_cache
        """
        objects = list(self.metsr_actors | self.carla_actors)  # Every object, each once
        self.obj_data_cache = self._collect_metsr_vehicle_data(
            objects
        )  # One query, after METSR's latest tick
        super().updateObjects()  # Scenic calls getProperties for each object

    def getMetsrPrivateVehId(self, obj: Object) -> int:
        """
        Docstring for getMetsrPrivateVehId

        :param obj: Cosimulation car object
        :type obj: Scenic Object

        Return unique vehicle idea
            Generates a new ID if none exists for vehicle
        """
        if obj not in self.pv_id_map:
            self.pv_id_map[obj] = self.next_pv_id
            self.next_pv_id += 1
        return self.pv_id_map[obj]

    def tick_carla(self) -> None:
        """
        Docstring for tick_carla

        Tick Carla client for a single step
        """
        for _ in range(self.sim_ticks_per_carla):
            self.carla_world.tick()

    def tick_metsr(self) -> None:
        """
        Docstring for tick_metsr

        Tick Metsr client for a single step
        """
        for _ in range(self.sim_ticks_per_metsr):
            self.metsr_client.tick()

    def _refresh_bubble(self, obj):
        """Select the stored bubble of obj's road and the proposed ownership changes."""
        anchor = bubble_utils.anchor_road(
            self.map, obj, self.bubble_store.topology
        )  # Road under the ego
        bubble = self.bubble_store.get_bubble_for_anchor(anchor)  # Its precomputed bubble
        selection = bubble_utils.classify_bubble_roads(
            bubble, self.carla_control_roads
        )  # Changes
        obj.bubble = bubble.region  # The stored union of roads and intersections
        return bubble, selection  # For taking over and releasing roads

    def step(self) -> None:
        """
        Docstring for step

        Step both simulators:
            (1): Update the high fidelity region based on the ego's new locatin
            (2): Spawn and destroy objects according to region changes
            (3): Tick both clients and synchronize states
        """
        # (1): Update the high fidelity region based on the ego's new locatin
        _, selection = self._refresh_bubble(self.ego)  # Stored bubble; sets ego.bubble
        frozen = self.freeze_roads(selection.entering)  # METS-R roads new to the bubble
        if frozen or self.count == 0:  # METS-R's states may have changed
            vehicle_data = self._collect_metsr_vehicle_data()  # Query every object again
        else:  # METS-R has not ticked, so updateObjects' states are still current
            new = [
                obj for obj in self.objects if obj not in self.obj_data_cache
            ]  # Created since then
            vehicle_data = self.obj_data_cache | self._collect_metsr_vehicle_data(
                new
            )  # Query only those
        # Before (2), so a car taken over loses its obstacle before CARLA spawns it
        self.updateBoundaryVehicles(vehicle_data)
        # (2): Spawn objects which METS-R has stopped driving in CARLA
        self.update_bubble_objects(vehicle_data)  # The step's METS-R states

        # (3): Tick both clients and synchronize states
        self.tick_carla()
        self.tick_metsr()  # Before the poses, so a car handed back is moved only once
        segments = self.synchronize_clients(
            vehicle_data
        )  # Still current for these cars: METS-R's tick does not move them
        released = (
            handoff_utils.releasable_roads(  # Old roads no car driven by CARLA is on
                selection.leaving, segments, self.metsr_connectors
            )
        )
        self.release_roads(released)  # Only after the poses, as METS-R requires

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

    def synchronize_clients(self, vehicle_data: dict) -> dict[Object, str]:
        """
        Docstring for synchronize_clients

        :param vehicle_data: METSR's state of each object, queried this step before METSR ticks
        :type vehicle_data: dict[Object, VehicleState]

        Updates all CoSimulated object states in the METSR simulator:
            (1) A pose carries the cosimulated road or connector the vehicle is on, so METSR's record
                follows it, or a METSR road to hand an NPC leaving the region back
            (2) Without a segment, METSR keeps the vehicle on the road or connector it has on record
            (3) Vehicles reaching their destination complete their route

        Returns the road or connector METSR has each vehicle still in CARLA on
        """
        updates, segments = self._build_cosim_poses(
            vehicle_data
        )  # Poses, and segments of cars still spawning
        segments.update(
            self._apply_cosim_poses(updates, vehicle_data)
        )  # Segments of the cars METSR kept in CARLA

        for obj in list(segments):  # Remove completed NPCs from CARLA, as METSR2
            if (
                obj is not self.ego and obj in self.completed_route
            ):  # The ego stays in CARLA
                print(f"Removing obj: {obj.name} after completeing route")  # As before
                self.remove_bubble_object(obj)  # Destroyed in CARLA
                del segments[obj]  # No longer holds its road
        return segments  # For releasing roads

    def _build_cosim_poses(self, vehicle_data: dict) -> tuple[list, dict]:
        """
        Docstring for _build_cosim_poses

        :param vehicle_data: METSR's state of each object, queried this step before METSR ticks
        :type vehicle_data: dict[Object, VehicleState]

        Build the pose of each vehicle CARLA drives, as METSR2:
            (1) Vehicles CARLA has removed, likely in a deadlock, leave the bubble
            (2) Vehicles CARLA is still spawning get no pose and keep the segment METSR has

        Returns the (vehicle, pose, handback) of each vehicle to update, and the segment of each vehicle still spawning
        """
        updates = []  # (vehicle, pose, handback) of each vehicle to update, in order
        spawning = {}  # Segment METSR has each vehicle still spawning in CARLA on
        for obj in list(self.carla_actors):  # Removed vehicles leave self.carla_actors
            try:  # TODO clean up all this special handling as some of these cases are unneccesary
                transform = (
                    obj.carlaActor.get_transform()
                )  # Where CARLA has the vehicle, in one call
            except Exception as e:
                print(f"Caught error {e}")
                warnings.warn(
                    f"Object {obj.name if hasattr(obj,'name') else obj} automatically removed by CARLA likely due to deadlock"
                )
                self.remove_bubble_object(obj, destroy=False)
                print(f"Deadlocked vehicle: {obj.name} was removed")
                continue
                # raise ObjectMissingInSimulation(f"Unable to access object in simulation, if this issue persists try removing CARLA autopilot")
            recorded = vehicle_data[
                obj
            ].segment  # Road or connector METSR has it on, before this update
            location = transform.location  # Its center, in CARLA
            if (location.x, location.y, location.z) == (
                0,
                0,
                0,
            ):  # CARLA is still spawning it
                spawning[obj] = recorded  # Its road is still held until it moves
                continue  # No pose yet
            heading = utils.carlaToScenicHeading(
                transform.rotation
            )  # Its own heading, not its lane's
            position = utils.carlaToScenicPosition(location)  # Its center, in Scenic
            velocity = obj.carlaActor.get_velocity()  # Meters per second
            # The point METS-R uses as the vehicle's position, so both agree on its road
            front = scenicToMETSR(position, heading, roadLevelFrontOffset(obj))
            lane = handoff_utils.metsr_lane_under(  # METSR lane under its front, if any
                self.lane_map,  # METSR's own lanes, not CARLA's
                self.metsr_connectors,
                front,
                heading,
                recorded,
            )  # End of the lookup
            lane = handoff_utils.pose_lane(
                lane, self.carla_control_roads, obj is self.ego
            )  # Its cosimulated lane, a handback lane, or None; METSR picks its own lane
            handback = lane is not None and not handoff_utils.is_cosimulated(
                lane, self.carla_control_roads
            )  # Whether METSR drives the vehicle after this pose
            pose = CoSimPose(  # The client's pose record
                id=self.getMetsrPrivateVehId(obj),  # The vehicle's METSR ID
                position=tuple(front),  # Middle of its front
                bearing=metsrBearing(heading),  # Degrees clockwise from North
                speed=math.hypot(
                    velocity.x, velocity.y, velocity.z
                ),  # Its speed in CARLA
                segment=lane.segment if lane is not None else None,  # As chosen above
            )  # End of the pose
            updates.append((obj, pose, handback))  # Kept together for METSR's answer
        return updates, spawning  # For _apply_cosim_poses, and the held roads

    def _apply_cosim_poses(self, updates: list, vehicle_data: dict) -> dict[Object, str]:
        """
        Docstring for _apply_cosim_poses

        :param updates: (vehicle, pose, handback) of each vehicle to update, from _build_cosim_poses
        :type updates: list[tuple[Object, CoSimPose, bool]]
        :param vehicle_data: METSR's state of each object, queried this step before METSR ticks
        :type vehicle_data: dict[Object, VehicleState]

        Send every pose to METSR in one request and apply its answers, as METSR2:
            (1) METSR must take back exactly the NPCs handed back; any other answer ends the run
            (2) Handed back NPCs leave CARLA
            (3) Vehicles reaching their destination road complete their route

        Returns the segment METSR has each vehicle still in CARLA on
        """
        segments = {}  # Road or connector METSR has each vehicle kept in CARLA on
        released = self.metsr_client.teleport_cosim_vehicle(
            [pose for _, pose, _ in updates]
        )  # All poses in one request
        for (obj, pose, handback), was_released in zip(
            updates, released
        ):  # METSR's answer for each vehicle
            veh_data = vehicle_data[obj]  # Its METSR state, before this update
            if (
                was_released != handback
            ):  # METSR must confirm exactly the handbacks, as METSR2
                action = (
                    "hand back" if handback else "update the pose of"
                )  # For the message
                raise METSRError(
                    f"METS-R did not {action} vehicle {pose.id}"
                )  # Ends the run
            if handback:  # METSR drives it from now on
                self.remove_bubble_object(obj)  # Destroyed in CARLA, back in metsr_actors
                continue  # It no longer holds a cosimulated road
            segment = (
                pose.segment if pose.segment is not None else veh_data.segment
            )  # METSR's record now
            segments[obj] = segment  # Holds this road or connector until it leaves
            # Reaching the destination road completes the route, as METSR2
            if (
                segment is not None
                and segment == veh_data.destination
                and obj not in self.completed_route
            ):  # Arrived now
                if obj is not self.ego:  # The ego is only marked complete, as METSR2
                    self.metsr_client.reach_dest([pose.id])  # METSR cannot see it arrive
                self._mark_route_complete(obj)  # Recorded once
        return segments  # Merged with the spawning vehicles' segments

    def _mark_route_complete(self, obj: Object) -> None:  # As METSR2's _commit_retirement
        """Record that a vehicle has finished its route."""  # Used by both arrival paths
        self.completed_route[obj] = True  # Recorded once

    def update_bubble_objects(self, vehicle_data: dict) -> None:
        """
        Docstring for update_bubble_objects

        :param vehicle_data: METSR's state of each object, queried this step before METSR ticks
        :type vehicle_data: dict[Object, VehicleState]

        Spawn objects in CARLA which METSR has stopped driving, as METSR2:
            (1) METSR stops driving a vehicle once it is on a road or connector given to the cosimulation
            (2) A vehicle not in traffic has completed its route, unless it is waiting in a METSR queue
            (3) Spawning can fail if there is no room; the vehicle is then retried on a later step

        Vehicles leave CARLA in synchronize_clients, once METSR has taken them back
        """
        for obj in self.objects[1:]:
            veh_data = vehicle_data[obj]  # From the step's single query
            obj.spawn_guard = max(
                0, obj.spawn_guard - self.sim_ticks_per_carla
            )  # Total client ticks, always > 0

            if obj in self.completed_route:  # Finished vehicles stay out of traffic
                continue
            if obj.carla_actor_flag:  # CARLA already drives it
                continue
            if veh_data.segment is None:  # Not in traffic
                if (
                    veh_data.queued_road is None
                ):  # Not waiting to enter a road either, as METSR2
                    self._mark_route_complete(obj)  # Recorded once
                continue  # Nothing to spawn

            if veh_data.cosim_controlled:  # METSR no longer drives it, as METSR2
                success = self.createObjectInCarla(obj, update_velocity=True)
                if success:
                    print(
                        f"creating Obj: {obj} : METS-R properties were: "
                        f"{veh_data.position[:2]} with road: {veh_data.segment} "
                        f"at {self.count}"
                    )  # x and y of its front, and its road or connector, in METS-R
                    self.carla_actors.add(obj)  # CARLA drives it from now on
                    self.metsr_actors.discard(obj)  # As before: removed if present

    def updateBoundaryVehicles(self, vehicle_data: dict) -> None:
        """Show the cars METS-R drives just past the bubble's exits in CARLA.

        Queries METS-R for these cars. Each gets an obstacle in CARLA, which has no physics
        and stays where METS-R has the car until the next step. METS-R keeps driving the car,
        so it is not added to `carla_actors`.

        Args:
            vehicle_data: METS-R's state of each car, queried since METS-R last ticked.
        """
        # If METS-R refuses, this raises an error before any obstacle has changed.
        ids = self.metsr_client.query_boundary_vehicle(self.boundary_dist)
        cars = handoff_utils.getBoundaryCars(ids, self.pv_id_map, self.carla_actors)
        for car in list(self.boundary_actors):  # A copy, as removing changes it
            if car not in cars:  # Too far along, out of traffic, or now in the bubble
                self._removeBoundaryActor(car)
        for car in cars:
            position, heading = getMetsrCenter(vehicle_data[car], car)  # As in Scenic
            rotation = utils.scenicToCarlaRotation(Orientation._fromHeading(heading))
            actor = self.boundary_actors.get(car)  # `None` if it is new
            if actor is None or not actor.is_alive:  # Or if CARLA has removed it
                actor = self._spawnBoundaryActor(car, position, rotation)
            location = utils.scenicToCarlaLocation(position)  # At METS-R's road level
            if car.snapToGround:  # Use CARLA's road level instead
                location.z = self.map.get_waypoint(location).transform.location.z
            box = actor.bounding_box  # Without physics it cannot settle onto the road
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
            SimulationCreationError: If CARLA has no room for it, which ends the run.
        """
        blueprint = self._getBlueprint(car)  # Same model and color as the car
        name = f"metsr_boundary_{self.getMetsrPrivateVehId(car)}"  # To tell it apart
        blueprint.set_attribute("role_name", name)
        location = utils.scenicToCarlaLocation(  # Above the road, as for other cars
            position,
            world=self.carla_world,
            blueprint=car.blueprint,
            snapToGround=car.snapToGround,
        )
        transform = carla.Transform(location, rotation)
        actor = self.carla_world.try_spawn_actor(blueprint, transform)
        if actor is None:  # Something is in the way
            raise SimulationCreationError(
                f"CARLA could not show {car}, which METS-R drives, at {location}"
            )
        self.boundary_actors[car] = actor  # At once, so that it is always cleaned up
        actor.set_simulate_physics(False)  # Only moves when we move it
        return actor

    def _removeBoundaryActor(self, car: Object) -> None:
        """Remove the CARLA obstacle of a car METS-R drives."""
        actor = self.boundary_actors.pop(car)
        if actor.is_alive:  # CARLA may have removed it already
            actor.destroy()

    def freeze_roads(self, keys: list[str]) -> list[str]:  # The roads handed over
        """
        Docstring for freeze_roads

        :param keys: RoadIDs for METSR indexed roads
        :type keys: list[str]

        Query Metsr to freeze simulation and control of given lanes, in one request
            Any refusal ends the run
        """
        keys = set(keys)
        for key in keys:
            assert (
                key not in self.carla_control_roads
            ), "Attempted to freeze already frozen lane"
        requested = sorted(
            key for key in keys if key in self.valid_metsr_roads
        )  # Skip roads not recognized by metsr
        if not requested:  # No METSR road to ask for
            return []  # Nothing to hand over
        print(f"Freezing roads: {requested}")  # As before, now one line per request
        blocked = self.metsr_client.set_cosim_road(
            requested
        )  # Roads METSR cannot hand over yet
        if blocked:  # The run cannot continue without them
            raise METSRError(
                f"METS-R refused to hand over roads {blocked}"
            )  # Ends the run
        for key in requested:  # All were handed over
            self.carla_control_roads[key] = True  # Keep track of frozen lanes
        return requested  # METS-R now reports their cars as co-simulated

    def release_roads(self, keys: list[str]) -> None:
        """
        Docstring for release_roads

        :param keys: RoadIDs for METSR indexed roads
        :type keys: list[str]

        Query Metsr to begin re-simulating and control given lanes, in one request
            Roads METSR cannot take back yet stay frozen, and are released again on the next step
        """
        keys = set(keys)
        for key in keys:
            assert key in self.carla_control_roads, "Attempted to release non frozen lane"
        requested = sorted(
            key for key in keys if key in self.valid_metsr_roads
        )  # Skip roads not recognized by metsr
        print(f"Freezing roads: {requested}")  # As before, now one line per request
        if not requested:  # No METSR road to ask for
            return  # Nothing to give back
        blocked = self.metsr_client.release_cosim_road(
            requested
        )  # Roads METSR cannot take back yet
        for key in requested:  # Each road asked for
            if key not in blocked:  # Taken back by METSR
                del self.carla_control_roads[key]  # Remove frozen lane from record

    def destroy_carla_obj(self, obj) -> None:
        """
        Docstring for destroy_carla_obj

        Destroys obj from CARLA simulation

        :param obj: Carla object to be destroyed
        """
        if obj.carlaActor is not None:
            if isinstance(obj.carlaActor, carla.Vehicle):
                obj.carlaActor.set_autopilot(False, self.tm.get_port())
            if isinstance(obj.carlaActor, carla.Walker):
                obj.cralaController.stop()
                obj.carlaController.destroy()
            obj.carlaActor.destroy()
            obj.carlaActor = None  # Set this to None to prevent reaccess of a previously deleted vehicle?

    def remove_bubble_object(self, obj, destroy=True) -> None:
        """
        Docstring for remove_bubble_object

        :param obj: object to be deleted
        :type obj: Car
        """
        # Add a check metsr road == matches the cars current
        if obj.isAutopilotRequested() and obj.active_autopilot:
            obj.active_autopilot = not (_utils.disable_carla_autopilot(obj, self.tm))
        if destroy:
            self.destroy_carla_obj(obj)
        obj.carla_actor_flag = False
        self.carla_actors.remove(obj)  # Raises if absent, as the list did
        self.metsr_actors.add(obj)  # METSR drives it again

    def destroy(self) -> None:
        """
        Docstring for destroy

        Destroy both simulators instances i.e (METSR, CARLA)
        """
        for car in list(self.boundary_actors):  # First, in case a later step fails
            self._removeBoundaryActor(car)

        verbosePrint(f"Closing METS-R visualization server")

        # METSR destroy
        if self.metsr_client.verbose:
            print("Client Messages Log:")
            print("[")
            for call in self.client._messagesLog:
                print(f"    {call},")
            print("]")

        # "CARLA destroy"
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

    def executeActions(self, allActions: dict) -> None:
        """Send the requests of every agent's actions to the simulator driving it.

        Each action first records its request on its agent, as in Scenic. Then CARLA
        receives the autopilot changes and controls of the cars it drives, and METS-R
        receives the accelerations of the cars it drives, in a single request.

        Args:
            allActions: The actions each agent takes at this step.
        """
        super().executeActions(allActions)
        accelerations = {}
        for obj in self.agents:
            if self.getDrivingSimulator(obj) is DrivenBy.CARLA:
                self._executeCarlaRequests(obj)
            else:
                self._executeMetsrRequests(obj, accelerations)
        if accelerations:  # METS-R rejects requests which have no records
            self.metsr_client.control_vehicle(
                list(accelerations), list(accelerations.values())
            )

    def _executeCarlaRequests(self, obj: Object) -> None:
        """Send CARLA the autopilot change or the controls a car it drives requested.

        Args:
            obj: A car which CARLA drives.
        """
        requested = obj.isAutopilotRequested()
        if obj.active_autopilot and not requested:  # Turn off first, for a smooth change
            obj.active_autopilot = not (_utils.disable_carla_autopilot(obj, self.tm))
        elif requested and not obj.active_autopilot:
            self._enableCarlaAutopilot(obj)
            obj._control = None  # Drop this step's controls
        else:
            ctrl = obj._control
            if ctrl is not None:
                obj.carlaActor.apply_control(ctrl)
                obj._control = None

    def _enableCarlaAutopilot(self, obj: Object) -> None:
        """Turn on CARLA's autopilot for a car, with its last SetAutopilotAction's settings.

        Traffic manager settings given while METS-R drove the car take effect here.

        Args:
            obj: A car which CARLA drives and whose last SetAutopilotAction enabled it.
        """
        request = obj.autopilot_request
        if request.path is None:
            self.tm.set_path(obj.carlaActor, self.getCarlaPath(obj))
        carla_actions.SetAutopilotAction.applyTo(request, obj, self)
        obj.active_autopilot = True

    def _executeMetsrRequests(self, obj: Object, accelerations: dict) -> None:
        """Send the trajectory, and collect the acceleration, of a car METS-R drives.

        Args:
            obj: A car which METS-R drives.
            accelerations: METS-R ID and acceleration of each car to control, to update.
        """
        vehicle_id = self.getMetsrPrivateVehId(obj)
        if obj.trajectory and not obj.trajectory_is_active:
            metsr_trajectory = network_utils.generate_metsr_trajectory(
                self.network_metadata, self._getRemainingLanes(obj)
            )
            if metsr_trajectory:
                self.metsr_client.update_vehicle_route(vehicle_id, metsr_trajectory)
                obj.trajectory_is_active = True  # Sent once per trajectory
        if not obj.isAutopilotRequested():
            accelerations[vehicle_id] = obj.target_acceleration

    def _getRemainingLanes(self, obj: Object) -> list[Lane]:
        """Get the lanes of a car's trajectory which it has not passed yet.

        Args:
            obj: A car which has a trajectory.

        Returns:
            The lanes from the one the car is on, or all of them if it is on none.
        """
        lanes = obj.trajectory
        start = next(
            (i for i, lane in enumerate(lanes) if lane.containsPoint(obj.position)),
            0,  # On none of them: keep the whole trajectory
        )
        return lanes[start:]

    def getCarlaPath(self, obj: Object) -> list[carla.Location]:
        """Get the path CARLA's autopilot follows for a car.

        Queries METS-R for the end of the car's route if the car has no trajectory.

        Args:
            obj: A car which CARLA drives.

        Returns:
            The end of each lane of the car's trajectory from the one it is on, if it has
            a trajectory; otherwise points along the route METS-R chose for it.
        """
        if obj.trajectory:
            return [
                utils.scenicToCarlaLocation(lane.centerline[-1])
                for lane in self._getRemainingLanes(obj)
            ]
        return self.generate_carla_trajectory(route=obj.route, obj=obj)

    def generate_carla_trajectory(self, route: list[str], obj: Object) -> list[Lane]:
        """
        Docstring for generate_carla_trajaectory

        Given a sequence of SUMO roads generate a sequence of CARLA waypoints
        for CARLA autopilot to follow

        :param route: List of SUMO road IDs
        :type route: List[str]
        """
        end = route[-1]
        (record,) = self.metsr_client.query_centerline([end], 0)  # Lane 0 of last road
        target_end = record["centerline"][-1]  # End of that lane

        target_start = carla.Location(
            obj.position.x, -obj.position.y, 0
        )  # convert METS-R points to CARLA
        target_end = carla.Location(target_end[0], -target_end[1], 0)

        route = self.grp.trace_route(target_start, target_end)

        locations = [wp.transform.location for wp, _ in route]
        return locations

    def _collect_metsr_vehicle_data(self, objects: list[Object] | None = None):
        """
        Docstring for _collect_metsr_vehicle_data

        :param objects: List of objects which data should be queried
        :rtype objects: Scenic vehicle object

        Query metsr for state infomation on vehicle's default is all vehicles
        """
        if objects is None:  # all objects by defualt
            objects = self.objects
        obj_veh_ids = [self.getMetsrPrivateVehId(obj) for obj in objects]  # METS-R IDs
        states = self.metsr_client.query_vehicle(obj_veh_ids)  # In the same order
        return dict(zip(objects, states))  # The `VehicleState` of each object

    def _save_metsr_state(self, file_name=None) -> None:
        """
        docstring for _save_metsr_state

        Saves metsr state to a file to allow for reproducible replay
        """
        if file_name == None:
            save_file = f"metsr_state_at_{self.count}.bin"
        else:
            save_file = file_name
        self.metsr_client.save(save_file)

    def check_client_synchronization(self, objs=None, expected=None):
        """
        Docstring for synchronize_clients

        :param obj: Cosimulation car object
        :type obj: Scenic Object[s]

        Default : updates all CoSimulated object states in the METSR simulator
            (1) Can choose to specify which objects should be updated with obj arguement
        """
        all_actors = self.objects if not objs else objs
        all_veh_data = self._collect_metsr_vehicle_data()
        for i, obj in enumerate(all_actors):

            veh_data = all_veh_data[obj]
            if expected:
                expected_pos = expected[i]
            else:
                expected_pos = veh_data.position[:2]  # Where METS-R has the car

            if not math.isclose(obj.position.x, expected_pos[0]) or not math.isclose(
                obj.position.y, expected_pos[1]
            ):
                x, y, z = veh_data.position  # Where METS-R has the car
                print(
                    f"Obj: {obj.name} on road: {veh_data.segment} is out of sync "
                    "discrepancy is:"
                )  # Its road or connector in METS-R
                print(
                    f"(METSR : SCENIC) : x: {x, obj.position.x} y: {y, obj.position.y} "
                    f"z {z, obj.position.z}"
                )  # Each coordinate in both
