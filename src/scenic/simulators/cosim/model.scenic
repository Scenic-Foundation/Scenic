"""Scenic world model for co-simulations of METS-R and CARLA.

CARLA drives the cars in a bubble around the ego, and METS-R all the others. The ``map``
and ``xml_map`` global parameters must be the paths to the OpenDRIVE file and the SUMO
network of the map that both simulators are using. For the other parameters, see
`CosimSimulator`.

Nothing is rendered by default. Three global parameters change this:

    * ``render_carla`` opens a window with the view of a camera behind the ego.
    * ``render_metsr`` streams all the traffic to METS-R Vis, a map viewer which runs in the
      browser, and prints a link to it. Simulations do not wait for the viewer.
    * ``render`` turns on both, whatever the values of the other two.
"""

import pathlib
import warnings

# Set before importing CARLA's model, whose defaults (None, 10 and 1) would win
param bubble_size = 50
param timeout = 20
param render = False  # Whether to turn on both of the views below
from scenic.simulators.carla.model import Vehicle, is2DMode

import scenic.simulators.carla.blueprints as blueprints
from scenic.simulators.carla.behaviors import *
from scenic.simulators.carla.behaviors import PCLABehavior as CarlaPCLABehavior
import scenic.simulators.carla.utils.utils as _utils
from scenic.simulators.utils.colors import Color

from .utils.CoSimActions import *

from scenic.simulators.metsr.traffic_flows import *

from scenic.simulators.cosim.simulator import CosimSimulator, DrivenBy
from scenic.simulators.cosim.utils.network_utils import getCarlaPath

map_town = pathlib.Path(globalParameters.map).stem
param xml_path = pathlib.Path(globalParameters.xml_map)
param carla_map = map_town
param metsr_host = "localhost"
param metsr_port = 4000
param address = "10.0.0.122"
param carla_port = 2000
param timestep = 0.1
param simTimestep = 0.1  # Must match the METS-R server
# Meters past an exit of the bubble within which METS-R's cars are shown in CARLA
param boundaryDist = 6
# Whether the result has the states and actions of every step, or only the last ones
param keepHistory = True
param snapToGroundDefault = is2DMode()
# Whether to show the ego's camera, and the traffic in METS-R Vis (on the port given)
param render_carla = False
param render_metsr = False
param metsr_viz_port = 8080
param verbose = False

simulator CosimSimulator(
    metsr_host = globalParameters.metsr_host,
    metsr_port = globalParameters.metsr_port,
    address = globalParameters.address,
    carla_port = globalParameters.carla_port,
    carla_map = map_town,
    xml_map = globalParameters.xml_path,
    map_path = globalParameters.map,
    timestep = globalParameters.timestep,
    sim_timestep = globalParameters.simTimestep,
    bubble_size = globalParameters.bubble_size,
    boundary_dist = globalParameters.boundaryDist,
    keep_history = globalParameters.keepHistory,
    metsr_viz_port = globalParameters.metsr_viz_port,
    render_carla = globalParameters.render or globalParameters.render_carla,
    render_metsr = globalParameters.render or globalParameters.render_metsr,
    record = globalParameters.record,
    timeout = globalParameters.timeout,
    verbose = globalParameters.verbose,
    )

# Default start time is 6:00 AM
param startTime = 6*60*60

_DAY_MOD = 24*60*60

class Car(Vehicle):
    """A car.

    The default ``blueprint`` (see `CarlaActor`) is a uniform distribution over the
    blueprints listed in :obj:`scenic.simulators.carla.blueprints.carModels`.
    """
    blueprint: Uniform(*blueprints.carModels)

    origin: -1
    destination: -1
    placedByMetsr: False  # Whether METS-R picks where the car starts

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.autopilot_request = None  # Last SetAutopilotAction taken
        self.target_acceleration = 0  # m/s², sent to METS-R while autopilot is off
        self.trajectory = None  # Lanes from the last FollowTrajectory
        self.trajectory_is_active = False  # Whether METS-R has the trajectory

    def setAutopilot(self, request):
        """Set the SetAutopilotAction to send to the simulator driving the car."""
        self.autopilot_request = request

    def setAcceleration(self, acceleration):
        """Set the acceleration METS-R gives the car while its autopilot is off."""
        self.target_acceleration = acceleration

    def setTrajectory(self, trajectory):
        """Set the lanes the car follows, in both simulators."""
        self.trajectory = trajectory
        self.trajectory_is_active = False

    def isAutopilotRequested(self):
        """Get whether the car's last SetAutopilotAction enabled the autopilot."""
        request = self.autopilot_request
        return request is not None and request.enabled

    def canTakeActions(self, actions):
        """Check whether the car can take the given actions at this step.

        While METS-R drives the car, it can take only co-simulation actions
        (`CoSimAction`): METS-R cannot steer it, move it or set its lights.
        """
        if self.getDrivingSimulator() is DrivenBy.CARLA:
            return True
        return all(isinstance(action, CoSimAction) for action in actions)

    @property
    def isCar(self):
        return True

    def distanceToClosest(self, type):
        """Get the distance to the closest object of a type among those CARLA drives.

        This is infinity if there are none. For example, one could write
        :scenic:`self.distanceToClosest(Car)` in a behavior.
        """
        objects = simulation().objects
        minDist = float('inf')
        for obj in objects:
            if not isinstance(obj, type):
                continue
            if obj.getDrivingSimulator() is DrivenBy.CARLA:
                d = distance from self to obj
                if 0 < d < minDist:
                    minDist = d
        return minDist

    def getDrivingSimulator(self):
        """Get the simulator driving this car: `DrivenBy.CARLA` or `DrivenBy.METSR`."""
        return simulation().getDrivingSimulator(self)


class EgoCar(Car):
    """The ego car, whose road determines the bubble."""
    carla_actor_flag = True
    behavior: FollowLaneBehavior()


class NPCCar(Car, MetsrDriver):
    """A car other than the ego, which does not affect the bubble."""
    carla_actor_flag = False  # Whether the car is in CARLA: set by the simulator
    behavior: FollowRandomRoute()


class BackgroundCar(NPCCar):
    """An `NPCCar` which METS-R places at the start of a road outside the bubble.

    Once placed, it is driven like any other `NPCCar`, and may enter the bubble.

    Properties:
        origin: A road or lane of a Scenic network to start on, or -1 for a random METS-R
            road which is not co-simulated when the car is created. It cannot be the
            road of the destination.
        destination: A road or lane of a Scenic network, or -1 for a random road which the
            car can reach from its origin.
    """
    placedByMetsr: True
    # It has no position until METS-R places it.
    position: Vector(0, 0, 0)
    regionContainedIn: None
    allowCollisions: True


behavior WaitBehavior():
    while True:
        wait

behavior DisableAutoPilotThenDrive():
    """Disable the autopilot, then follow the lane while avoiding collisions."""
    take SetAutopilotAction(False)
    while True:
        do DriveAvoidingCollisions()

behavior AutopilotBehavior(enabled = True, **kwargs):
    """Use CARLA's autopilot in the bubble, with these settings, and METS-R's outside.

    This replaces the CARLA model's behavior, which takes CARLA's `SetAutopilotAction`.
    """
    take SetAutopilotAction(enabled=enabled, **kwargs)

behavior PCLABehavior(agent, destination=None, route=None):
    """Drive the ego with a PCLA agent, as the CARLA model's behavior does.

    With neither ``destination`` nor ``route``, the agent drives to the end of the ego's
    METS-R trip. Both the ``timestep`` and ``simTimestep`` parameters must be 0.05.
    """
    sim = simulation()
    if self._dynamicProxy is not sim.ego._dynamicProxy:
        raise ValueError("only the ego can use PCLABehavior: other cars can leave CARLA")
    if sim.sim_ticks_per_carla != 1:
        raise ValueError("PCLA agents need one tick per step: set simTimestep to 0.05")
    if destination is None and route is None:
        end = getCarlaPath(sim.metsr_client, sim.grp, self)[-1]
        destination = _utils.carlaToScenicPosition(end)
    do CarlaPCLABehavior(agent, destination=destination, route=route)

behavior SetAutoPilotAndWait(trajectory):
    """Follow the trajectory under autopilot."""
    take FollowTrajectory(trajectory), SetAutopilotAction(True)
    while True:
        wait

behavior DisableAutoPilotThenFollowTrajectory(target_speed, trajectory, turn_speed):
    """Disable the autopilot, then follow the trajectory with Scenic's controllers."""
    take SetAutopilotAction(False)
    do FollowTrajectoryBehavior(target_speed=target_speed, trajectory=trajectory, turn_speed=turn_speed)

behavior SetAndFollowTrajectoryBehavior(target_speed, turn_speed):
    """Follow the car's current trajectory with Scenic's controllers."""
    trajectory = self.trajectory
    do FollowTrajectoryBehavior(trajectory=trajectory, target_speed=target_speed, turn_speed=turn_speed)

behavior StateBehavior(state_map, eval_func, verbose=False):
    """Do the behavior of the current state, switching whenever the state changes.

    Args:
        state_map: Dictionary from each state to its behavior.
        eval_func: Function returning the current state.
        verbose: Not used.
    """
    while True:
        curr_state = eval_func()
        behavior = state_map[curr_state]
        do behavior until curr_state != eval_func()

behavior CustomBubbleBehavior():
    """Drive to the destination outside the bubble, and follow the lane inside it."""
    eval_func = lambda : self.getDrivingSimulator()
    state_map = {DrivenBy.METSR: FollowRandomRoute(), DrivenBy.CARLA: DisableAutoPilotThenDrive()}
    do StateBehavior(state_map, eval_func)


behavior FollowSingleTrajectoryBehavior(target_speed = 10, trajectory = None, turn_speed=None):
    """Follow a trajectory in both simulators.

    Args:
        target_speed: Speed in the bubble, in m/s.
        trajectory: List of consecutive lanes, from the one the car starts on to the one
            it should end up on. If `None`, the car drives to its destination under
            autopilot, ignoring the speeds.
        turn_speed: Speed through intersections in the bubble, in m/s. The default is half
            of ``target_speed``.
    """
    if trajectory is None:
        take SetAutopilotAction(True, auto_lane_change=True)
        while True:
            do WaitBehavior()
    else:
        state_map = {DrivenBy.METSR: SetAutoPilotAndWait(trajectory), DrivenBy.CARLA: DisableAutoPilotThenFollowTrajectory(target_speed, trajectory, turn_speed)}
        state_func = lambda: self.getDrivingSimulator()
        while True:
            do StateBehavior(state_map, state_func)

behavior FollowRandomRoute():
    """Drive to the car's destination, by default a random road, under autopilot.

    This is not meant for the ego, as CARLA may remove cars which are deadlocked or not
    moving.
    """
    while True:
        take SetAutopilotAction(True, auto_lane_change=True)


def currentTOD():
    """Get the time of day, in seconds since midnight."""
    return (simulation().currentTime * simulation().timestep + globalParameters.startTime)%_DAY_MOD


scenario GeneratePrivateTrip(origin, destination, name=None):
    """Create one `BackgroundCar`."""
    if name != None:
        new BackgroundCar with origin origin, with destination destination, with name name
    else:
        new BackgroundCar with origin origin, with destination destination
    terminate after 1 steps


scenario TrafficStream(origin, destination, traffic_flow):
    """Create cars at random at the rate of a `TrafficFlow`, at most one per step."""
    compose:
        while True:
            raw_prob_spawn = traffic_flow.expected_vehs(
                currentTOD(), currentTOD()+simulation().timestep)
            if raw_prob_spawn < 0 or raw_prob_spawn > 1:
                warnings.warn(f"raw_prob_spawn (={raw_prob_spawn}) fell outside [0,1] and will be clamped.")
            prob_spawn = min(1, max(raw_prob_spawn, 0))
            if Range(0,1) < prob_spawn:
                do GeneratePrivateTrip(origin, destination)
            else:
                wait

scenario ConstantTrafficStream(origin, destination, num_vehicles, stime=None, etime=None):
    """Create about ``num_vehicles`` cars at a constant rate between two times.

    Times are in seconds since midnight; by default, the stream lasts all day.
    """
    compose:
        tf = ConstantTrafficFlow(num_vehicles, stime, etime)
        do TrafficStream(origin, destination, tf)

scenario NormalTrafficStream(origin, destination, num_vehicles, peak_time, stddev):
    """Create about ``num_vehicles`` cars, at a rate normally distributed around a time.

    ``peak_time`` is in seconds since midnight, and ``stddev`` in seconds.
    """
    compose:
        tf = NormalTrafficFlow(num_vehicles, peak_time, stddev)
        do TrafficStream(origin, destination, tf)

scenario CommuterTrafficStream(origin, destination, num_vehicles,
    peak_time_1, peak_time_2, stddev):
    """Create a `NormalTrafficStream` in each direction between two places.

    Each has ``num_vehicles`` cars. The one from ``origin`` to ``destination`` peaks at
    ``peak_time_1``, and the one back at ``peak_time_2``.
    """
    compose:
        tf1 = NormalTrafficFlow(num_vehicles, peak_time_1, stddev)
        tf2 = NormalTrafficFlow(num_vehicles, peak_time_2, stddev)
        do TrafficStream(origin, destination, tf1), TrafficStream(destination, origin, tf2)
