"""The ego is driven by a pretrained PCLA agent, among cars driven by METS-R and CARLA.

See the PCLA section of readme.md for what this needs. METS-R must run with 0.05 s ticks.
"""
param map = localPath('../../assets/maps/CARLA/Town05.xodr')
param xml_map = localPath('../../assets/maps/CARLA/Town05.net.xml')
param address = '127.0.0.1'
param timestep = 0.05  # PCLA's agents expect 20 Hz
param simTimestep = 0.05
param bubble_size = 100  # The agents' LiDAR sees 85 m
model scenic.simulators.cosim.model

param agent = 'carl_carl_0'  # <agent>_<variant>[_seed], from PCLA's agents.json

# The car the agents were trained with
ego = new EgoCar with blueprint 'vehicle.lincoln.mkz_2020',
    with behavior PCLABehavior(globalParameters.agent)

for i in range(60):
    new BackgroundCar

terminate when ego in simulation().completed_route  # It reached the last road of its trip
terminate after 180 seconds
