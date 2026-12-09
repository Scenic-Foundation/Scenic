"""Interface to the robosuite robot-learning simulator."""


# Loaded on first use, not here: importing robosuite prints warnings, and
# compiling a scenario doesn't need it.
def __getattr__(name):
    if name == "RobosuiteSimulator":
        from .simulator import RobosuiteSimulator

        return RobosuiteSimulator
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
