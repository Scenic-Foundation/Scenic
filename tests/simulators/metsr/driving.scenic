param map = localPath('../../../assets/maps/CARLA/Town05.xodr')
param xml_map = localPath('../../../assets/maps/CARLA/Town05.net.xml')
param use2DMap = True

model scenic.simulators.metsr.model

ego = new PrivateCar on road

new PrivateCar on road, with destination network.roads[0]

new PrivateCar with origin -1
