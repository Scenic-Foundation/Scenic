"""Cars starting at a given position, on a given road, and wherever METS-R chooses."""

param map = localPath('../../assets/maps/CARLA/Town05.xodr')
param xml_map = localPath('../../assets/maps/CARLA/Town05.net.xml')
param use2DMap = True
param startTime = 0
model scenic.simulators.metsr.model

start, end = network.roads[0], network.roads[5]

# At a position, going to a given road
ego = new PrivateCar at (37.5, 115), with destination end

# At a random position on a given road, going anywhere
new PrivateCar on start

# Wherever METS-R chooses
new PrivateCar with origin -1

terminate after 60 seconds
