from scenic.core.simulators import Action
from scenic.domains.driving.roads import LaneSection
import scenic.simulators.carla.actions as _carla_actions  # Underscore: not star-exported
from scenic.simulators.carla.model import Vehicle
from scenic.simulators.cosim.simulator import DrivenBy


class BackgroundDriver:
    """
    Non ego background driver
        Background vehicles are allowed to use autopilot
        behaviors, where low level controllers are handled
        by the relevent simulator
            (1) Carla if applicable
            (2) METSR by default
    """


class CoSimAction:
    """Mixin identifying actions a car can take while METS-R drives it.

    A car outside the bubble can take only these actions: see `Car.canTakeActions`.
    """


class FollowTrajectory(Action, CoSimAction):
    """Generate valid trajectory from scenic lanes"""

    def __init__(self, trajectory: list[LaneSection] | None):
        self.trajectory = trajectory

    def canBeTakenBy(self, agent):
        return isinstance(agent, Vehicle)

    def applyTo(self, obj, sim):
        obj.setTrajectory(self.trajectory)


class SetAutopilotAction(_carla_actions.SetAutopilotAction, CoSimAction):
    """Enable or disable autopilot, with CARLA's optional Traffic Manager settings.

    Takes the same arguments as CARLA's `SetAutopilotAction`. Inside the bubble, CARLA's
    autopilot drives the car with these settings. Outside it, METS-R drives the car with
    its own model, and the settings are kept until CARLA drives it.
    """

    def applyTo(self, obj, sim):
        obj.setAutopilot(self)


class SetAccelerationAction(Action, CoSimAction):
    """Set the acceleration of a car which METS-R drives, in m/s².

    Takes effect while the car's autopilot is off.
    """

    def __init__(self, acceleration: float):
        self.acceleration = acceleration

    def canBeTakenBy(self, agent) -> bool:
        return (
            isinstance(agent, BackgroundDriver)
            and agent.getDrivingSimulator() is DrivenBy.METSR
        )

    def applyTo(self, obj, sim):
        obj.setAcceleration(self.acceleration)
