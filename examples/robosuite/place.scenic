"""A robot moves a cube to a spot on the table and sets it down gently.

Shows global parameters (``param``) that default to random values but can be
overridden, e.g. ``scenic place.scenic --param placeX 0.1``; ``do ... until``
cutting a move short, to lower the cube until it touches the table rather
than to a fixed height; and temporal requirements (``require always`` and
``require eventually``) that reject simulations breaking them.
"""

model scenic.simulators.robosuite.model

# Where to set the cube down, anywhere on the robot's side of the table.
param placeX = Range(-0.1, 0.1)
param placeY = Range(-0.15, 0.15)

behavior PickUp(obj):
    do OpenGripper()
    # Grasp the object at its center from 10 cm above, read once it has
    # settled: it starts 1 cm above the table, as in Lift.
    grasp = obj.position
    do MoveEndEffectorTo(grasp + (0, 0, 0.1))
    do MoveEndEffectorTo(grasp)
    do CloseGripper()
    do MoveEndEffectorTo(grasp + (0, 0, 0.1))

behavior SetDown(obj, x, y):
    do MoveEndEffectorTo((x, y, endEffectorPosition(self).z))
    # Aim below the table and stop once the cube's bottom is within 2 mm of
    # it, wherever in the fingers the cube is held.
    do MoveEndEffectorTo((x, y, tableTop)) until obj.position.z - obj.height / 2 < tableTop + 0.002
    do OpenGripper()
    do MoveEndEffectorTo(endEffectorPosition(self) + (0, 0, 0.1))
    terminate simulation

behavior Move(obj, place):
    do PickUp(obj)
    do SetDown(obj, place.x, place.y)

table = new Table
tableTop = table.position.z + table.height / 2
place = Vector(globalParameters.placeX, globalParameters.placeY, tableTop)

cube = new Box at (Range(-0.1, 0.1), Range(-0.15, 0.15), tableTop + 0.03),
    facing Range(0, 360) deg
# Far enough to be worth moving.
require (distance from cube to place) > 0.1

ego = new Robot at robotPositionFor((-0.16 - table.width / 2, 0, 0), -90 deg),
    facing -90 deg, with behavior Move(cube, place)

# The cube never falls off the table, and is lifted at some point.
require always cube.position.z > tableTop
require eventually cube.position.z > tableTop + 0.05

record final cube.position as placed
