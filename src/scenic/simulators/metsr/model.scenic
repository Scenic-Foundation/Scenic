"""Scenic world model for traffic scenarios in METS-R.

This includes the road network and regions of the :obj:`scenic.domains.driving` domain (e.g.,
``network`` and ``road``). The ``map`` global parameter must be the path to an OpenDRIVE file
for the same map that the METS-R server is using; see the driving domain's documentation.

To watch the traffic, set the ``render_metsr`` global parameter to `True`: a link to
METS-R Vis, a map viewer which runs in the browser, is then printed when the simulator starts.
Simulations do not wait for the viewer, which shows the traffic from when it connects.
"""

import pathlib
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
# Whether to stream the traffic to METS-R Vis, and the port which the viewer connects to
param render_metsr = False
param metsrVizPort = 8080

simulator METSRSimulator(
    host=globalParameters.metsrHost,
    port=globalParameters.metsrPort,
    timestep=globalParameters.timestep,
    sim_timestep=globalParameters.simTimestep,
    xml_map=globalParameters.xml_map,
    verbose=globalParameters.verbose,
    render=globalParameters.render_metsr,
    viz_port=globalParameters.metsrVizPort,
    map_name=pathlib.Path(globalParameters.map).stem
    )

_DAY_MOD = 24*60*60

def currentTOD():
    """Get the time of day, in seconds since midnight."""
    return (simulation().currentTime * simulation().timestep + globalParameters.startTime)%_DAY_MOD

class PrivateCar:
    """A car which METS-R drives to its destination.

    .. note::

        METS-R only allows cars on the centerlines of lanes, so the center of the car is placed
        on the closest centerline to its :prop:`position`, facing along the lane. Where lanes
        overlap, e.g. in intersections, the car's :prop:`heading` is used to choose one.

    To start on a road of a Scenic network, use :scenic:`new PrivateCar on {road}`.

    Properties:
        origin: If not `None`, the car instead starts on a road chosen by METS-R in the zone
            with this ID, or in any zone if the ID is -1.
        destination: A road or lane of a Scenic network (which requires the ``xml_map`` global
            parameter), or -1 for a random road which the car can reach. If the car has an
            origin zone, this must instead be a zone as above.
    """
    origin: None
    destination: -1
    # The dimensions of the driving domain's cars
    width: 2
    length: 4.5

    # Cars with an origin zone don't have a position until METS-R gives them one.
    allowCollisions: self.origin is not None

scenario GeneratePrivateTrip(origin, destination):
    """Create one `PrivateCar`.

    In this and the scenarios below, origins and destinations can be either zones or parts
    of a Scenic network. In the latter case, cars start at random positions in the origin.
    """
    if isinstance(origin, Region):
        new PrivateCar on origin, with destination destination
    else:
        new PrivateCar with origin origin, with destination destination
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
