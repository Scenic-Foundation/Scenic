"""A random tabletop scene: Scenic's placement and random sampling, no behaviors.

Shows `Uniform` over robot types, objects placed ``on`` a region (a
rectangle on the table's top), ``facing toward`` another object, and a
``require`` that rejects scenes whose objects are too close to grasp one by
one.
"""

model scenic.simulators.robosuite.model

table = new Table
tableTop = table.position.z + table.height / 2

# Any one-armed robot that stands on the floor, 0.16 m behind the table's
# near edge like Lift's.
robot = Uniform("Panda", "Sawyer", "IIWA", "Jaco", "Kinova3", "UR5e", "XArm7")
ego = new Robot at robotPositionFor((-0.16 - table.width / 2, 0, 0), -90 deg, robot),
    facing -90 deg, with robosuiteName robot

# The groceries stand on the table's top, 8 cm in from its edges so none
# hangs over one, and in front of x = -0.05: the IIWA's and Kinova3's hands
# start hanging low out to x = -0.08 and -0.12, and robosuite's noise on the
# start pose could knock over anything beside them. The can's height is random.
tableArea = RectangularRegion((0.135, 0, tableTop), 0, 0.37, table.length - 0.16)
can = new Can on tableArea, with height Range(0.07, 0.09)
milk = new Milk on tableArea
cereal = new Cereal on tableArea, facing toward ego  # its wide face to the robot
bread = new Bread on tableArea

require (distance from can to milk) > 0.12
require (distance from can to cereal) > 0.15
require (distance from milk to cereal) > 0.15
require (distance from bread to can) > 0.12
require (distance from bread to milk) > 0.12
require (distance from bread to cereal) > 0.15

# Where each object was placed and came to rest, to check it stayed standing.
groceries = (can, milk, cereal, bread)
record initial [obj.position for obj in groceries] as placed
record final [(obj.position, obj.height) for obj in groceries] as resting
record initial ego.robosuiteName as robot
record final (angle from cereal to ego) - cereal.heading as cerealTurn
