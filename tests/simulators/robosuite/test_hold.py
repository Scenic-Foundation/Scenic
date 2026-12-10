"""Holding parts still when no action moves them."""

import pytest

pytest.importorskip("robosuite")

from test_robosuite import simulate

# A Panda lifts a 0.5 kg steel-dense cube 15 cm, then runs `after` while
# holding it.
LIFT_THEN = """
    model scenic.simulators.robosuite.model

    behavior Idle():
        while True:
            wait

    behavior LiftThen(obj, after):
        do OpenGripper()
        grasp = obj.position
        do MoveEndEffectorTo(grasp + (0, 0, 0.1))
        do MoveEndEffectorTo(grasp)
        do CloseGripper()
        # The load leaves the arm a few mm short of where it steers.
        do MoveEndEffectorTo(grasp + (0, 0, 0.15), tolerance=0.01)
        self.heldAt = endEffectorPosition(self)
        do after for 300 steps
        terminate

    table = new Table
    tableTop = table.position.z + table.height / 2
    cube = new Box at (0, 0, tableTop + 0.03), with density 8000
    ego = new Robot at robotPositionFor((0, -0.16 - table.width / 2, 0), 0 deg),
        facing 0 deg, with behavior LiftThen(cube, AFTER), with heldAt None
    record final (endEffectorPosition(ego) - ego.heldAt).norm() as drift
"""


def liftThen(after):
    return simulate(LIFT_THEN.replace("AFTER", after), maxSteps=1500).result.records


def test_loaded_arm_sinks_when_uncommanded():
    # The problem HoldPosition solves: robosuite's delta goal follows the
    # hand, so the cube's weight pushes it down and nothing pushes it back.
    assert liftThen("Idle()")["drift"] > 0.03


def test_hold_position_keeps_a_loaded_arm_in_place():
    assert liftThen("HoldPosition()")["drift"] < 0.001


def test_pandaomron_torso_stays_put_when_the_arm_pushes_hard():
    # On robosuite's default delta input the arm's reaction drags the torso
    # 19 mm over this push and back; on absolute input the simulator holds it.
    records = simulate(
        """
        model scenic.simulators.robosuite.model

        behavior Repeat(action):
            while True:
                take action

        behavior Push():
            torso = self.robosuiteObject.part_controllers["torso"]
            start = self.robosuiteObject.sim.data.qpos[torso.qpos_index][0]
            do Repeat(MoveEndEffectorAction((1, 0, -1))) for 150 steps
            do Repeat(MoveEndEffectorAction((-1, 0, 1))) for 150 steps
            self.torsoDrift = abs(self.robosuiteObject.sim.data.qpos[torso.qpos_index][0] - start)
            terminate

        new Table
        ego = new Robot at robotPositionFor((-0.9, 0, 0), -90 deg, "PandaOmron"),
            facing -90 deg, with robosuiteName "PandaOmron",
            with behavior Push(), with torsoDrift None
        record final ego.torsoDrift as torsoDrift
        """,
        maxSteps=400,
    ).result.records
    assert records["torsoDrift"] < 0.001
