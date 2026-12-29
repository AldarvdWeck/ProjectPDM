import time
import pybullet as p
import pybullet_data
from env.world import hall_boxes, ceiling_box
from env.build import add_box

client = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.loadURDF("plane.urdf", physicsClientId=client)          # the floor
for b in hall_boxes():
    add_box(b, client)
add_box(ceiling_box(), client, rgba=(0.7, 0.7, 0.7, 0.75))   # ceiling, transparent
while True:                                                # look around with the mouse, Ctrl+C to stop
    time.sleep(0.1)