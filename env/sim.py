"""Simulation wrapper: the delivery world + one drone + the built-in PID.
State vector indices (BaseAviary._getDroneStateVector):
0:3 pos, 3:7 quat, 7:10 rpy, 10:13 vel, 13:16 ang vel, 16:20 last action."""
import time
import numpy as np
import pybullet as p

from gym_pybullet_drones.utils.enums import DroneModel
from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
from gym_pybullet_drones.control.DSLPIDControl import DSLPIDControl
from gym_pybullet_drones.utils.utils import sync

from env.world import hall_boxes, ceiling_box, START
from env.build import add_box


class DeliveryAviary(CtrlAviary):
    def _addObstacles(self):
        self.box_ids = [add_box(b, self.CLIENT) for b in hall_boxes()]
        self.box_ids.append(add_box(ceiling_box(), self.CLIENT, rgba=(0.7, 0.7, 0.7, 0.2)))


class DeliverySim:
    def __init__(self, gui=True, ctrl_freq=48, start=START):
        self.gui = gui
        self.env = DeliveryAviary(drone_model=DroneModel.CF2X,
                                  num_drones=1,
                                  initial_xyzs=np.array([start]),
                                  ctrl_freq=ctrl_freq,
                                  gui=gui,
                                  obstacles=True)
        self.ctrl = DSLPIDControl(drone_model=DroneModel.CF2X)
        self.client = self.env.CLIENT
        self.dt = self.env.CTRL_TIMESTEP
        self.action = np.zeros((1, 4))
        self.obs, _, _, _, _ = self.env.step(self.action)   # first observation
        self.i = 0
        self.t_start = time.time()

    def get_state(self):
        """Position and velocity of the drone, each a (3,) array."""
        s = self.obs[0]
        return s[0:3].copy(), s[10:13].copy()

    def step(self, target_pos, target_vel=None):
        """One control step: the PID flies towards target_pos."""
        if target_vel is None:
            target_vel = np.zeros(3)
        self.action[0, :], _, _ = self.ctrl.computeControlFromState(
            control_timestep=self.dt,
            state=self.obs[0],
            target_pos=np.asarray(target_pos),
            target_rpy=np.zeros(3))          # TODO: pass target_vel (see GitHub issue)
        self.obs, _, _, _, _ = self.env.step(self.action)
        if self.gui:
            sync(self.i, self.t_start, self.dt)
        self.i += 1

    def in_collision(self):
        """True if the drone touches any box of the world."""
        drone = self.env.DRONE_IDS[0]
        return any(p.getContactPoints(drone, box_id, physicsClientId=self.client)
                   for box_id in self.env.box_ids)

    def draw_path(self, points, color=(0, 0, 1)):
        """Draw a polyline in the GUI, e.g. an RRT* path."""
        for a, b in zip(points[:-1], points[1:]):
            p.addUserDebugLine(a, b, lineColorRGB=color, physicsClientId=self.client)

    def close(self):
        self.env.close()