import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from env.world import hall_boxes, all_boxes, START, W_IN, W_OUT, HATCH_Z, HATCH_Y, S, L, W, H

z_slice = HATCH_Z + S / 2
fig, ax = plt.subplots()
for (x0, x1, y0, y1, z0, z1) in all_boxes():
    if z0 <= z_slice <= z1:                          # box crosses height z_slice
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color='grey'))
for name, pt in [('start', START), ('w_in', W_IN), ('w_out', W_OUT)]:
    ax.plot(pt[0], pt[1], 'o')
    ax.annotate(name, (pt[0], pt[1]))
ax.set_xlim(-0.5, L + 1.5); ax.set_ylim(-0.5, W + 0.5)
ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')

y_slice = HATCH_Y
fig, ax = plt.subplots()
for (x0, x1, y0, y1, z0, z1) in all_boxes():
    if y0 <= y_slice <= y1:                          # box crosses the plane y = y_slice
        ax.add_patch(Rectangle((x0, z0), x1 - x0, z1 - z0, color='grey'))
for name, pt in [('start', START), ('w_in', W_IN), ('w_out', W_OUT)]:
    ax.plot(pt[0], pt[2], 'o')
    ax.annotate(name, (pt[0], pt[2]))
ax.set_xlim(-0.5, L + 1.5); ax.set_ylim(-0.5, H + 0.5)
ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('z [m]')
plt.show()