from scenic.core.object_types import Object
from scenic.core.simulators import Action, Simulation
from scenic.domains.driving.roads import LaneSection
import scenic.simulators.carla.actions as _carla_actions  # Underscore: not star-exported
from scenic.simulators.carla.model import Vehicle
from scenic.simulators.cosim.simulator import DrivenBy


class MetsrDriver:
    """Mixin for cars which can take `SetAccelerationAction` while METS-R drives them."""


class CoSimAction:
    """Mixin for the only actions a car can take while METS-R drives it."""


class FollowTrajectory(Action, CoSimAction):
    """Set the lanes a car follows, in both simulators."""

    def __init__(self, trajectory: list[LaneSection] | None) -> None:
        self.trajectory = trajectory

    def canBeTakenBy(self, agent: Object) -> bool:
        return isinstance(agent, Vehicle)

    def applyTo(self, obj: Object, sim: Simulation) -> None:
        obj.setTrajectory(self.trajectory)


class SetAutopilotAction(_carla_actions.SetAutopilotAction, CoSimAction):
    """Enable or disable autopilot, with the same arguments as CARLA's action.

    While METS-R drives the car it uses its own model, and the settings are kept until
    CARLA drives the car.
    """

    def applyTo(self, obj: Object, sim: Simulation) -> None:
        obj.setAutopilot(self)


class SetAccelerationAction(Action, CoSimAction):
    """Set the acceleration of a car which METS-R drives, in m/s².

    Takes effect while the car's autopilot is off.
    """

    def __init__(self, acceleration: float) -> None:
        self.acceleration = acceleration

    def canBeTakenBy(self, agent: Object) -> bool:
        return (
            isinstance(agent, MetsrDriver)
            and agent.getDrivingSimulator() is DrivenBy.METSR
        )

    def applyTo(self, obj: Object, sim: Simulation) -> None:
        obj.setAcceleration(self.acceleration)
