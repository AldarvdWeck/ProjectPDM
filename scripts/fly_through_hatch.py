import numpy as np
from env.sim import DeliverySim
from env.world import START, W_IN, W_OUT, W, T, AISLE, SHELF_D
from planning.reference import densify

sim = DeliverySim(gui=True)
# ref = densify([START, W_IN, W_OUT], speed=0.5, ctrl_freq=48)

Y_TOP = (W - AISLE + W - T) / 2        # middle of the top aisle (~3.35)
Y_BOT = (T + AISLE) / 2                # middle of the bottom aisle (~0.65)
X_MID = (2.0 + SHELF_D + 3.8) / 2      # between the two shelves (~3.05)
X_PAST = 3.8 + SHELF_D + 0.7           # past shelf 2 (~4.8)

waypoints = [START,
             (1.0, Y_TOP, 1.0),        # up into the top aisle, at flight height
             (X_MID, Y_TOP, 1.0),      # through the top aisle, past shelf 1
             (X_MID, Y_BOT, 1.0),      # down between the shelves to the bottom aisle
             (X_PAST, Y_BOT, 1.0),     # through the bottom aisle, past shelf 2
             W_IN, W_OUT]
ref = densify(waypoints, speed=0.5, ctrl_freq=48)
sim.draw_path(ref[::10])

collided = False
for i in range(len(ref) + 2 * 48):
    sim.step(ref[min(i, len(ref) - 1)])
    collided = collided or sim.in_collision()

pos, vel = sim.get_state()
print("collision:", collided, "final position:", pos)
sim.close()