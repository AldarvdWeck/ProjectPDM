#this script makes and saves the RRT_star solution
import numpy as np
from planning.RRT import World, RRT, plot_rrt, rrt_file_path
from env.world import BOUNDS, START, GOAL, W_IN, W_OUT, all_boxes

world = World(all_boxes(), [BOUNDS[0], BOUNDS[2], BOUNDS[4]], [BOUNDS[1], BOUNDS[3], BOUNDS[5]], [START[0], START[1], START[2]], [GOAL[0], GOAL[1], GOAL[2]])

planner = RRT(world, max_iter=3000, radius=0.1, step_size=0.1, goal_bias=0.05, gamma=15.0)
path = planner.plan()

np.save(rrt_file_path, path)

plot_rrt(world, path)
