"""A two-armed Baxter brings a hand over each cube, one arm after the other.

Shows the ``arm`` argument that actions and behaviors need on a robot with
more than one arm. Baxter's grippers start tilted about 45 deg from pointing
down, and the library's moves keep the gripper's orientation, so this
scenario reaches over the cubes without grasping them.
"""

model scenic.simulators.robosuite.model

behavior Hover(obj, arm):
    do OpenGripper(arm=arm)
    # Baxter's arms sometimes settle 1-1.5 mm short of a target, which the
    # default 1 mm tolerance would treat as a stall.
    do MoveEndEffectorTo(obj.position + (0, 0, 0.1), tolerance=0.002, arm=arm)

behavior HoverBoth():
    do Hover(leftCube, "left")
    do Hover(rightCube, "right")
    terminate simulation

table = new Table
tableTop = table.position.z + table.height / 2

# One cube on each side of the robot's centerline, resting on the table.
leftCube = new Box with color (0, 0, 1),
    on (Range(-0.05, 0.05), Range(0.1, 0.2), tableTop)
rightCube = new Box on (Range(-0.05, 0.05), Range(-0.2, -0.1), tableTop)

ego = new Robot at robotPositionFor((-0.66, 0, 0), -90 deg, "Baxter"), facing -90 deg,
    with robosuiteName "Baxter",
    with behavior HoverBoth

record final endEffectorPosition(ego, "left") - leftCube.position as leftOffset
record final endEffectorPosition(ego, "right") - rightCube.position as rightOffset
