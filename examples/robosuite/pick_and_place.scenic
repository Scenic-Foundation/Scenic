"""A robot stacks one cube on another: Stack's task, solved by a scripted behavior.

Shows behaviors calling behaviors with arguments, and a ``require`` with
``distance`` keeping the cubes far enough apart for the open gripper.
"""

model scenic.simulators.robosuite.model

behavior PickUp(obj):
    do OpenGripper()
    # Grasp the object at its center from 10 cm above, read once it has
    # settled: it starts 1 cm above the table, as in Lift.
    grasp = obj.position
    do MoveEndEffectorTo(grasp + (0, 0, 0.1))
    do MoveEndEffectorTo(grasp)
    do CloseGripper()
    do MoveEndEffectorTo(grasp + (0, 0, 0.1))

behavior PlaceAt(point):
    do MoveEndEffectorTo(point + (0, 0, 0.1))
    do MoveEndEffectorTo(point)
    do OpenGripper()
    do MoveEndEffectorTo(point + (0, 0, 0.1))

behavior Stack(top, bottom):
    do PickUp(top)
    # The top cube's center, resting on the bottom cube.
    do PlaceAt(bottom.position + (0, 0, (top.height + bottom.height) / 2))
    terminate simulation

table = new Table
tableTop = table.position.z + table.height / 2

# Stack's cubes: red cubeA (4 cm) goes on green cubeB (5 cm).
cubeA = new Box at (Range(-0.08, 0.08), Range(-0.08, 0.08), tableTop + 0.03),
    facing Range(0, 360) deg
cubeB = new Box with width 0.05, with length 0.05, with height 0.05,
    with color (0, 1, 0),
    at (Range(-0.08, 0.08), Range(-0.08, 0.08), tableTop + 0.035),
    facing Range(0, 360) deg
# Closer, and the open fingers can catch cubeB on the way down to cubeA.
require (distance from cubeA to cubeB) > 0.12

ego = new Robot at robotPositionFor((-0.16 - table.width / 2, 0, 0), -90 deg), facing -90 deg,
    with behavior Stack(cubeA, cubeB)

record final cubeA.position - cubeB.position as offset
