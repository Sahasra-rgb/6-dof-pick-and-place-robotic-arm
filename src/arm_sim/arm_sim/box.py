"""Box state machine driven by measured tool pose and gripper opening."""
import numpy as np
from .kinematics import fk, HOME, GRIP_CLOSED
from .planner import PICK_XY, PLACE_XY, Z_GRASP, CUBE

WAITING, CARRIED, PLACED = "WAITING", "CARRIED", "PLACED"
CLOSED_ENOUGH = GRIP_CLOSED - 0.004


class BoxTracker:
    def __init__(self, tol=0.012):
        self.tol = tol
        self.pick_tool = np.array([PICK_XY[0], PICK_XY[1], Z_GRASP])
        self.place_tool = np.array([PLACE_XY[0], PLACE_XY[1], Z_GRASP])
        self.home_tool = fk(HOME)[:3, 3]
        self.state = WAITING

    def update(self, tool, g):
        d = np.linalg.norm
        if self.state == WAITING and d(tool - self.pick_tool) < self.tol and g > CLOSED_ENOUGH:
            self.state = CARRIED
        elif self.state == CARRIED and d(tool - self.place_tool) < self.tol and g < CLOSED_ENOUGH:
            self.state = PLACED
        elif self.state == PLACED and d(tool - self.home_tool) < 0.03:
            self.state = WAITING
            return True
        return False

    def center(self, tool):
        if self.state == WAITING:
            return np.array([self.pick_tool[0], self.pick_tool[1], CUBE / 2])
        if self.state == CARRIED:
            return np.array([tool[0], tool[1], tool[2] - (Z_GRASP - CUBE / 2)])
        return np.array([self.place_tool[0], self.place_tool[1], CUBE / 2])

    def attachment(self, tool):
        if self.state == CARRIED:
            return "gripper_base", np.array([0.0, 0.0, Z_GRASP - CUBE / 2])
        return "base_link", self.center(tool)
