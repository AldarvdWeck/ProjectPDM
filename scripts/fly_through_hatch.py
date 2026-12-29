import numpy as np
from env.sim import DeliverySim
from env.world import START, W_IN, W_OUT
from planning.reference import densify

sim = DeliverySim(gui=True)
ref = densify([START, W_IN, W_OUT], speed=0.5, ctrl_freq=48)
sim.draw_path(ref[::10])

collided = False
for i in range(len(ref) + 2 * 48):
    sim.step(ref[min(i, len(ref) - 1)])
    collided = collided or sim.in_collision()

pos, vel = sim.get_state()
print("collision:", collided, "final position:", pos)
sim.close()