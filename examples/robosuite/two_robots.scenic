"""Two robots face each other across the table and each lift a cube.

Shows several agents running behaviors at once, a ``monitor`` that rejects
any simulation in which their grippers come within 15 cm of each other, and
``terminate when`` waiting on both of them.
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

monitor KeepApart(a, b, gap):
    while True:
        require (endEffectorPosition(a) - endEffectorPosition(b)).norm() > gap
        wait

table = new Table
tableTop = table.position.z + table.height / 2
edge = table.width / 2 + 0.16

# Each cube on its robot's half of the table.
egoCube = new Box at (Range(-0.15, -0.05), Range(-0.1, 0.1), tableTop + 0.03)
otherCube = new Box with color (0, 0, 1),
    at (Range(0.05, 0.15), Range(-0.1, 0.1), tableTop + 0.03)
# Far enough apart that the grippers, going straight to them, keep clear.
require (distance from egoCube to otherCube) > 0.2

ego = new Robot at robotPositionFor((-edge, 0, 0), -90 deg), facing -90 deg,
    with behavior PickUp(egoCube)
other = new Robot at robotPositionFor((edge, 0, 0), 90 deg), facing 90 deg,
    with behavior PickUp(otherCube)

require monitor KeepApart(ego, other, 0.15)
terminate when egoCube.position.z > tableTop + 0.04 and otherCube.position.z > tableTop + 0.04
record final (egoCube.position.z - tableTop, otherCube.position.z - tableTop) as lifted
