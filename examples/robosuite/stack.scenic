"""Robosuite's Stack task (robosuite/environments/manipulation/stack.py), rebuilt in Scenic."""

model scenic.simulators.robosuite.model

table = new Table
tableTop = table.position.z + table.height / 2

# Stack puts the robot base 0.16 m behind the table's near edge, facing +x.
ego = new Robot at robotPositionFor((-0.16 - table.width / 2, 0, 0), -90 deg), facing -90 deg

# Stack's cubes: red cubeA (4 cm) goes on green cubeB (5 cm). Each is centered
# within 8 cm of the table center, 1 cm above the table top, any yaw.
cubeA = new Box at (Range(-0.08, 0.08), Range(-0.08, 0.08), tableTop + 0.01 + 0.02),
    facing Range(0, 360) deg
cubeB = new Box with width 0.05, with length 0.05, with height 0.05,
    with color (0, 1, 0),
    at (Range(-0.08, 0.08), Range(-0.08, 0.08), tableTop + 0.01 + 0.025),
    facing Range(0, 360) deg

# Stack's sparse reward: 1 once cubeA rests on top of cubeB. Stack also
# requires the gripper to have let go of cubeA, which this check ignores.
record (1 if abs(cubeA.position.z - (cubeB.position.z + 0.045)) < 0.005
           and abs(cubeA.position.x - cubeB.position.x) < 0.025
           and abs(cubeA.position.y - cubeB.position.y) < 0.025
        else 0) as reward
