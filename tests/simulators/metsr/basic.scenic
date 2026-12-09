param map = localPath('../../../assets/maps/CARLA/Town01.xodr')
param use2DMap = True

model scenic.simulators.metsr.model

ego = new PrivateCar at (155, -44)

new PrivateCar at (155, -60), facing 5 deg

# Cars with origins have the same position initially, but aren't in collision.
new PrivateCar with origin -1
new PrivateCar with origin -1
