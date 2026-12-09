"""Scenic world model for traffic scenarios in METS-R.

This includes the road network and regions of the :obj:`scenic.domains.driving` domain (e.g.,
``network`` and ``road``). The ``map`` global parameter must be the path to an OpenDRIVE file
for the same map that the METS-R server is using; see the driving domain's documentation.
"""

import warnings

from scenic.domains.driving.model import *
from scenic.simulators.metsr.simulator import METSRSimulator
from scenic.simulators.metsr.traffic_flows import *

# Default start time is 6:00 AM
param startTime = 6*60*60
param timestep = 1
param simTimestep = 0.1
param verbose=False
# Address of the METS-R server
param metsrHost = "localhost"
param metsrPort = 4000
# Path to the SUMO network (.net.xml) which METS-R is using, as for co-simulation. This is only
# needed to use roads as destinations.
param xml_map = None

simulator METSRSimulator(
    host=globalParameters.metsrHost,
    port=globalParameters.metsrPort,
    timestep=globalParameters.timestep,
    sim_timestep=globalParameters.simTimestep,
    xml_map=globalParameters.xml_map,
    verbose=globalParameters.verbose
    )

_DAY_MOD = 24*60*60

def currentTOD():
    return (simulation().currentTime * simulation().timestep + globalParameters.startTime)%_DAY_MOD

class PrivateCar:
    """A car which METS-R drives to its destination.

    .. note::

        METS-R only allows cars on the centerlines of lanes, so the center of the car is placed
        on the closest centerline to its :prop:`position`, facing along the lane.

    Where lanes overlap, e.g. in intersections, the car's :prop:`heading` is used to choose
    between them. To start on a road of a Scenic network, use
    :scenic:`new PrivateCar on {road}`.

    Properties:
        origin: If not `None`, the car instead starts on a road chosen by METS-R in the zone
            with this ID, or in any zone if the ID is -1.
        destination: A road or lane of a Scenic network (which requires the ``xml_map`` global
            parameter), or -1 for a random road which the car can reach. If the car has an
            origin zone, this must instead be a zone as above.
        width: The default width is 2 meters, as in the driving domain.
        length: The default length is 4.5 meters, as in the driving domain.
    """
    origin: None
    destination: -1
    width: 2
    length: 4.5

    # Cars with an origin zone don't have a position until METS-R gives them one.
    allowCollisions: self.origin is not None

# In the scenarios below, origins and destinations can be either zones or parts of a Scenic
# network. In the latter case, cars start at random positions within the origin.

scenario GeneratePrivateTrip(origin, destination):
    if isinstance(origin, Region):
        new PrivateCar on origin, with destination destination
    else:
        new PrivateCar with origin origin, with destination destination
    terminate after 1 steps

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

scenario ConstantTrafficStream(origin, destination, num_vehicles, stime=None, etime=None):
    compose:
        tf = ConstantTrafficFlow(num_vehicles, stime, etime)
        do TrafficStream(origin, destination, tf)

scenario NormalTrafficStream(origin, destination, num_vehicles, peak_time, stddev):
    compose:
        tf = NormalTrafficFlow(num_vehicles, peak_time, stddev)
        do TrafficStream(origin, destination, tf)

scenario CommuterTrafficStream(origin, destination, num_vehicles, 
    peak_time_1, peak_time_2, stddev):
    compose:
        tf1 = NormalTrafficFlow(num_vehicles, peak_time_1, stddev)
        tf2 = NormalTrafficFlow(num_vehicles, peak_time_2, stddev)
        do TrafficStream(origin, destination, tf1), TrafficStream(destination, origin, tf2)
