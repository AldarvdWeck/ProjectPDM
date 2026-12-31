#This program defines the RRT_star algorithm which will be used in scripts/make_RRT.py
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

rrt_file_path = "planning/rrt_path.npy"

class World:
    """Create class for easy commands on world"""
    def __init__(self, boxes, lo, hi, start, goal):
        """Initialize"""
        self.boxes = np.array(boxes)                           #all boxes
        self.lo = np.array(lo)        #low coordinate workspace
        self.hi = np.array(hi)        #high coordinate workspace
        self.start = np.array(start)
        self.goal = np.array(goal)

    def distance_to_box(self, p, box):
        """Euclidean distance from point p to the box (0 if p is inside)."""
        box_lo = [box[0], box[2], box[4]]
        box_hi = [box[1], box[3], box[5]]
        max = np.maximum(np.maximum(box_lo - p, 0), p-box_hi) #gives 0 per axis if that axis alligns with box
        d = np.linalg.norm(max)
        return d

    def point_free(self, p, r):
        """True if a sphere with radius r at p lies inside the bounds and touches no box."""
        if any((p - r) <= self.lo) or any((p + r) >= self.hi): # check for whole world
            return False
        for box in self.boxes: # check for all the boxes if no collision with radius
            if self.distance_to_box(p, box) <= r:
                return False
        return True # returns true if no collisions


    def segment_free(self, a, b, r, step=0.05):
        """True if the sphere can move in a straight line from a to b. step < r!"""
        path = b - a
        distance = np.linalg.norm(path)
        amount_steps = int(distance / step) + 1
        step_direction = path / amount_steps
        for next in range(amount_steps):
            if not self.point_free(a+step_direction*next, r):
                return False
        return True # return true if no collision in straight path

class RRT:
    def __init__(self, world, radius=0.1, step_size=0.1, goal_bias=0.05, goal_tol=0.05,
                 max_iter=5000, seed=0, star=True, gamma=15.0):
        self.cost = [0.0]
        self.gamma = gamma
        self.star = star
        self.w = world
        self.r = radius
        self.step = step_size
        self.goal_bias = goal_bias
        self.goal_tol = goal_tol
        self.max_iter = max_iter
        self.rng = np.random.default_rng(seed)
        self.nodes = [world.start.copy()]
        self.parent = [-1]

    def sample(self):
        """Pick a random point in the world with bias towards the goal."""
        if self.rng.random() < self.goal_bias:
            return self.w.goal.copy()
        return self.rng.uniform(self.w.lo, self.w.hi)

    # def nearest(self, q):
    #     """Index of the tree node closest to q."""
    #     points = np.array(self.nodes)
    #     distances = np.linalg.norm(points - q, axis=1)
    #     closest_index = np.argmin(distances)
    #     # closest_point = points[closest_index]
    #     return closest_index
    
    def nearest(self, q):
        """Index of the tree node closest to q."""
        points = self.nodes
        distances = np.linalg.norm(points - q, axis=1)
        closest_index = np.argmin(distances)
        return closest_index

    def steer(self, q_from, q_to):
        """Take step in direction of new point, if point nearby just copy it."""
        diff = q_to - q_from
        dist = np.linalg.norm(diff)
        if dist <= self.step:
            return q_to.copy()
        return q_from + diff / dist * self.step 

    def extract_path(self, i):
        """Follow the parents from node i back to the start. Returns an (n, d) array start -> i."""
        path = [self.nodes[i]]
        parent = self.parent[i]
        while parent != -1:
            path.append(self.nodes[parent])
            parent = self.parent[parent]
        return np.array(path[::-1])

    def near(self, q):
        """Indices of all nodes within the shrinking RRT* radius around q."""
        n = len(self.nodes)
        rad = self.step if n == 1 else min(self.gamma * (np.log(n) / n) ** (1 / 3), self.step)
        d = np.linalg.norm(np.array(self.nodes) - q, axis=1)
        return list(np.flatnonzero(d <= rad))

    def _propagate(self, j, delta):
        """Run through all children nodes if a cheaper path to a parent node is found."""
        stack = [j]
        while stack:
            i = stack.pop()
            self.cost[i] += delta
            stack += [m for m, p in enumerate(self.parent) if p == i]   # children of i

    def plan(self):
        log_interval = max(1, self.max_iter // 10)
        for it in range(self.max_iter):
            #logging to see progression
            if (it + 1) % log_interval == 0 or it + 1 == self.max_iter:
                percent = 100 * (it + 1) / self.max_iter
                print(f"RRT: iteration {it + 1}/{self.max_iter} ({percent:.0f}%)")

            #pick random point and check if path towards point is free.
            q_rand = self.sample()
            i_near = self.nearest(q_rand)
            q_new = self.steer(self.nodes[i_near], q_rand)
            if not self.w.segment_free(self.nodes[i_near], q_new, self.r):
                continue

            #update cost list with new node
            parent = i_near
            c_new = self.cost[i_near] + np.linalg.norm(q_new - self.nodes[i_near])


            if self.star:
                #check nearby points if possible to shorten route
                neighbours = self.near(q_new)
                for j in neighbours:
                    c = self.cost[j] + np.linalg.norm(q_new - self.nodes[j])
                    if c < c_new and self.w.segment_free(self.nodes[j], q_new, self.r):
                        parent, c_new = j, c

            #append node to tree
            self.nodes.append(q_new)
            self.parent.append(parent)
            self.cost.append(c_new)
            k = len(self.nodes) - 1

            if self.star:
                for j in neighbours:
                    if j == parent:
                        continue
                    c = c_new + np.linalg.norm(self.nodes[j] - q_new)
                    if c < self.cost[j] and self.w.segment_free(q_new, self.nodes[j], self.r):
                        self.parent[j] = k
                        self._propagate(j, c - self.cost[j])

            if not self.star and np.linalg.norm(q_new - self.w.goal) <= self.goal_tol:
                return self.extract_path(k)

        goal_nodes = [i for i, q in enumerate(self.nodes) if np.linalg.norm(q - self.w.goal) <= self.goal_tol]
        if not goal_nodes:
            return None
        return self.extract_path(min(goal_nodes, key=lambda i: self.cost[i]))

def plot_rrt(world, path):
    projections = (
        ("XY (bovenaanzicht)", 0, 1, (0, 2, 1, 3)),
        ("XZ (vooraanzicht)", 0, 2, (0, 4, 1, 5)),
        ("YZ (zijaanzicht)", 1, 2, (2, 4, 3, 5)),
    )

    points = None
    if path is not None:
        points = np.asarray(path, dtype=float)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("path moet 3D-punten bevatten met vorm (n, 3)")

    fig, axes = plt.subplots(1, 3, figsize=(15, 5))

    for ax, (title, first_axis, second_axis, box_indices) in zip(axes, projections):
        x_min, y_min, x_max, y_max = box_indices

        for box in world.boxes:
            ax.add_patch(
                Rectangle(
                    (box[x_min], box[y_min]),
                    box[x_max] - box[x_min],
                    box[y_max] - box[y_min],
                    facecolor="lightgray",
                    edgecolor="gray",
                    alpha=0.35,
                )
            )

        if points is not None:
            ax.plot(
                points[:, first_axis],
                points[:, second_axis],
                color="tab:red",
                marker="o",
                markersize=2,
                label="Path",
            )
        else:
            title += " - geen pad gevonden"

        ax.scatter(
            world.start[first_axis],
            world.start[second_axis],
            color="tab:green",
            marker="o",
            label="Start",
            zorder=3,
        )
        ax.scatter(
            world.goal[first_axis],
            world.goal[second_axis],
            color="tab:blue",
            marker="x",
            label="Goal",
            zorder=3,
        )

        ax.set_xlim(world.lo[first_axis], world.hi[first_axis])
        ax.set_ylim(world.lo[second_axis], world.hi[second_axis])
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("xyz"[first_axis] + " [m]")
        ax.set_ylabel("xyz"[second_axis] + " [m]")
        ax.set_title(title)
        ax.legend()

    fig.tight_layout()
    plt.show()