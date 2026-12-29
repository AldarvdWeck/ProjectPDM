import numpy as np

def densify(waypoints, speed, ctrl_freq):
    """Turn a few 3D waypoints into one target point per control step."""
    waypoints = np.asarray(waypoints, dtype=float)
    step = speed/ctrl_freq                                   # distance travelled per control step
    points = [waypoints[0]]
    for a, b in zip(waypoints[:-1], waypoints[1:]):
        length = np.linalg.norm(b - a)
        n = max(1, int(np.ceil(length/step)))            # number of steps on this segment
        for k in range(1, n + 1):
            points.append(a + k * (b - a) / n)   # linear interpolation from a to b
    return np.array(points)