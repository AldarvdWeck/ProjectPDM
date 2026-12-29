import numpy as np
from planning.reference import densify

ref = densify([(0, 0, 0), (1, 0, 0)], speed=0.5, ctrl_freq=48)

print("number of points:", len(ref))
print("first:", ref[0], "second:", ref[1], "last:", ref[-1])

assert np.allclose(ref[0], [0, 0, 0])            # starts at the first waypoint
assert np.allclose(ref[-1], [1, 0, 0])           # ends at the last waypoint
steps = np.linalg.norm(np.diff(ref, axis=0), axis=1)
assert np.all(steps <= 0.5 / 48 + 1e-9)          # never moves more than one step per control step
print("all checks passed")