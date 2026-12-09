"""A robot picks up a cube: Lift's task, solved by a scripted behavior.

Shows a behavior composed from the library's primitives, ``facing toward``
to turn the robot to the table, and ``terminate when`` ending the simulation
as soon as Lift's success condition holds.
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

table = new Table
tableTop = table.position.z + table.height / 2

cube = new Box at (Range(-0.03, 0.03), Range(-0.03, 0.03), tableTop + 0.03),
    facing Range(0, 360) deg

# Lift's robot, but along the table's other side.
ego = new Robot at robotPositionFor((0, -0.16 - table.width / 2, 0), 0 deg), facing 0 deg,
    with behavior PickUp(cube)

# Lift's success: the cube 4 cm above the table top.
terminate when cube.position.z > tableTop + 0.04
record final cube.position.z - tableTop as lifted
