import pathlib
import warnings
param bubble_size = 50  # Before CARLA's model, whose default (None) would win
from scenic.simulators.carla.model import Vehicle, is2DMode

import scenic.simulators.carla.blueprints as blueprints
from scenic.simulators.carla.behaviors import *
from scenic.simulators.utils.colors import Color

from .utils.CoSimActions import *

from scenic.simulators.metsr.traffic_flows import *

from scenic.simulators.cosim.simulator import CosimSimulator, DrivenBy
map_town = pathlib.Path(globalParameters.map).stem
param xml_path = pathlib.Path(globalParameters.xml_map)
param carla_map = map_town
param metsr_host = "localhost"
param metsr_port = 4000
param address = "10.0.0.122"
param carla_port = 2000
param timestep = 0.1
param boundaryDist = 6  # Meters past an exit within which METS-R's cars are shown in CARLA
param snapToGroundDefault = is2DMode()
param metsr_sim_dir = None
param metsr_viz_port = 8080
param render = True


simulator CosimSimulator(
    metsr_host = globalParameters.metsr_host,
    metsr_port = globalParameters.metsr_port,
    address = globalParameters.address, 
    carla_port = globalParameters.carla_port,
    carla_map = map_town,
    xml_map = globalParameters.xml_path,
    map_path = globalParameters.map,
    timestep = globalParameters.timestep,
    bubble_size = globalParameters.bubble_size,
    boundary_dist = globalParameters.boundaryDist,  # Passed on like bubble_size
    metsr_sim_dir = globalParameters.metsr_sim_dir,
    metsr_viz_port = globalParameters.metsr_viz_port,
    render = globalParameters.render,
    )

param startTime = 6*60*60
param verbose=False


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
        self.autopilot_request = None  # Last SetAutopilotAction taken: none yet
        self.target_acceleration = 0  # m/s², sent to METS-R while autopilot is off
        self.trajectory = None  # Scenic lanes from FollowTrajectory: the car's route
        self.trajectory_is_active = False  # Whether METS-R has this trajectory yet

    def setAutopilot(self, request):
        """Keep a SetAutopilotAction, to send to the simulator driving the car."""
        self.autopilot_request = request

    def setAcceleration(self, acceleration):
        """Set the acceleration METS-R gives the car while its autopilot is off."""
        self.target_acceleration = acceleration

    def setTrajectory(self, trajectory):
        """Set the lanes the car follows, in both simulators."""
        self.trajectory = trajectory
        self.trajectory_is_active = False  # Sent to METS-R once it drives the car

    def isAutopilotRequested(self):
        """Get whether the car's last SetAutopilotAction enabled the autopilot."""
        request = self.autopilot_request
        return request is not None and request.enabled

    def canTakeActions(self, actions):
        """Check whether the car can take the given actions at this step.

        While METS-R drives the car, outside the bubble, it can take only co-simulation
        actions (`CoSimAction`): METS-R cannot steer it, move it or set its lights.
        """
        if self.getDrivingSimulator() is DrivenBy.CARLA:
            return True
        return all(isinstance(action, CoSimAction) for action in actions)

    @property
    def isCar(self):
        return True

    def distanceToClosest(self, type: type) -> Object:
        """Compute the distance to the closest object of the given type.

        For example, one could write :scenic:`self.distanceToClosest(Car)` in a behavior.
        """
        objects = simulation().objects
        minDist = float('inf')
        for obj in objects:
            if not isinstance(obj, type):
                continue
            if obj.getDrivingSimulator() is DrivenBy.CARLA: # Fitler out vehicles
                d = distance from self to obj
                if 0 < d < minDist:
                    minDist = d
        return minDist

    def getDrivingSimulator(self):
        """Get the simulator driving this car: `DrivenBy.CARLA` or `DrivenBy.METSR`."""
        return simulation().getDrivingSimulator(self)


class EgoCar(Car):
    """
    Car which defines the corresponding bubble location 
    based on its current position
    """
    carla_actor_flag = True
    behavior: FollowLaneBehavior()


class NPCCar(Car, MetsrDriver):
    """
    A Non-Ego vehicle which has no effect on the defined bubble region

    :param carla_actor_flag: Dynamic flag representing vehicles presence in the
                             Cosimluated region. This flag will be set internally and should
                             not be modifed 
    :type: carla_actor_flag: bool

    :param behavior: Actor behavior
    :type behavior: Scenic Behavior
    """
    carla_actor_flag = False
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


"""
Behaviors:
    A mix of default behaviors for the Interface
"""

behavior WaitBehavior():
    """
    Passive wait Behavior
    """
    while True:
        wait

behavior DisableAutoPilotThenDrive():
    """
    Disable Auto-pilot then initiate a secondary behavior
    """
    take SetAutopilotAction(False)
    while True:
        do DriveAvoidingCollisions()

behavior AutopilotBehavior(enabled = True, **kwargs):
    """
    Use autopilot: CARLA's inside the bubble, with these settings, and METS-R's outside it

    Replaces CARLA's AutopilotBehavior, which takes CARLA's own SetAutopilotAction
    """
    take SetAutopilotAction(enabled=enabled, **kwargs)

behavior SetAutoPilotAndWait(trajectory):
    """
    Follow the trajectory under autopilot, then wait
    """
    take FollowTrajectory(trajectory), SetAutopilotAction(True)
    while True:
        wait

behavior DisableAutoPilotThenFollowTrajectory(target_speed, trajectory, turn_speed):
    """
    Disable autopilot, then follow the trajectory with Scenic's controllers
    """
    take SetAutopilotAction(False)
    do FollowTrajectoryBehavior(target_speed=target_speed, trajectory=trajectory, turn_speed=turn_speed)

behavior SetAndFollowTrajectoryBehavior(target_speed, turn_speed):
    trajectory = self.trajectory
    do FollowTrajectoryBehavior(trajectory=trajectory, target_speed=target_speed, turn_speed=turn_speed)

behavior StateBehavior(state_map, eval_func, verbose=False):
    """
    docstring for StateBehavior
    
    Alternates between state based behaviors

    :param state_map: Dictionary which maps each state to an intended action
    :type  state_map: dict[type(state) : Behavior()]
    :param eval_func: Fuction which maps an object to a given state
    :type eval_func:  Function
    """
    while True:
        curr_state = eval_func()
        behavior = state_map[curr_state]
        do behavior until curr_state != eval_func()
        
behavior CustomBubbleBehavior():
    """
    Object will follow a random route starting at
    the origin zone and ending in the destination zone.
    If the object enters the bubble then it will envoke 
    followLaneBehavior or any general behavior
    """ 
    eval_func = lambda : self.getDrivingSimulator()
    state_map = {DrivenBy.METSR: FollowRandomRoute(), DrivenBy.CARLA: DisableAutoPilotThenDrive()}
    do StateBehavior(state_map, eval_func)


behavior FollowSingleTrajectoryBehavior(target_speed = 10, trajectory = None, turn_speed=None):
    """
    Follows the given trajectory. The behavior terminates once the end of the trajectory is reached.
    If no trajectory is supplied, object will follow METSR proposed trajectory by default

    :param target_speed: Its unit is in m/s. By default, it is set to 10 m/s
    :param trajectory: It is a list of sequential lanes to track, from the lane that the vehicle is initially on to the lane it should end up on.
    """
    if trajectory is None:
        # Follows METS-R's route in both simulators
        take SetAutopilotAction(True, auto_lane_change=True)
        while True:
            do WaitBehavior()
    else:
        state_map = {DrivenBy.METSR: SetAutoPilotAndWait(trajectory), DrivenBy.CARLA: DisableAutoPilotThenFollowTrajectory(target_speed, trajectory, turn_speed)}
        state_func = lambda: self.getDrivingSimulator()
        while True:
            do StateBehavior(state_map, state_func)
  
behavior FollowRandomRoute():
    """
    Object will follow a random route starting from its 
    spawn position to a random target road. Low level controls will be handled 
    via the METSR driving module and CARLA autopilot

    NOTE: Random route behaviors are restricted to non-ego vehicles 
          This is due to the fact that CARLA may remove deadlocked or
          non-moving vehicles from the simulation
    """
    while True:
        take SetAutopilotAction(True, auto_lane_change=True)


def currentTOD():
    return (simulation().currentTime * simulation().timestep + globalParameters.startTime)%_DAY_MOD


"""
Scenarios:
    Library of useful scenarios for composing CoSim Scenic programs
"""

scenario GeneratePrivateTrip(origin, destination, name=None):
    if name != None:
        new BackgroundCar with origin origin, with destination destination, with name name
    else:
        new BackgroundCar with origin origin, with destination destination
    terminate after 1 steps


"""Generic traffic Stream which spawns new vehicles according to the probabilities defined by traffic_flow"""
scenario TrafficStream(origin, destination, traffic_flow):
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
"""Constant Stream"""
scenario ConstantTrafficStream(origin, destination, num_vehicles, stime=None, etime=None):
    compose:
        tf = ConstantTrafficFlow(num_vehicles, stime, etime)
        do TrafficStream(origin, destination, tf)

"""Normally distributed Stream"""
scenario NormalTrafficStream(origin, destination, num_vehicles, peak_time, stddev):
    compose:
        tf = NormalTrafficFlow(num_vehicles, peak_time, stddev)
        do TrafficStream(origin, destination, tf)

"""Two-way stream modeling incoming and outgoing traffic """
scenario CommuterTrafficStream(origin, destination, num_vehicles, 
    peak_time_1, peak_time_2, stddev):
    compose:
        tf1 = NormalTrafficFlow(num_vehicles, peak_time_1, stddev)
        tf2 = NormalTrafficFlow(num_vehicles, peak_time_2, stddev)
        do TrafficStream(origin, destination, tf1), TrafficStream(destination, origin, tf2)
