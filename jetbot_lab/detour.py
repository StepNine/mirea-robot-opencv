"""Local bypass for the calibrated, level, green-floor training arena."""
import math

import numpy as np
from scipy.ndimage import minimum_filter


class FloorMap:
    """Timestamp cells whose green floor is directly visible from the robot."""
    step = .025
    def __init__(self):
        xx, yy = np.meshgrid(np.arange(-.5,2.21,self.step),np.arange(-1.,1.01,self.step))
        self.xx, self.yy = xx, yy
        self.last_clear = np.full(xx.shape, -np.inf)
        # The inspected starting pad is a known initial condition of this scenario.
        self.last_clear[(abs(xx)<.27)&(abs(yy)<.18)] = 0.
        # Enclosing chassis circle, 25 mm margin, and grid-cell rounding.
        radius = math.hypot(.067,.0655)+.025+self.step/math.sqrt(2)
        cell = np.arange(-math.ceil(radius/self.step),math.ceil(radius/self.step)+1)*self.step
        self.footprint = np.hypot(cell[:,None],cell[None,:])<=radius
        self.safe = self.last_clear.copy()

    def observe(self, mask, K, pose, stamp):
        x, y, yaw = pose
        dx, dy = self.xx-x, self.yy-y
        forward = math.cos(yaw)*dx+math.sin(yaw)*dy
        right = math.sin(yaw)*dx-math.cos(yaw)*dy
        z = np.maximum(.1,forward)
        u = np.rint(K[0,2]+K[0,0]*right/z).astype(int)
        v = np.rint(K[1,2]+K[1,1]*.111/z).astype(int)
        rows, cols = mask.shape
        visible = (forward>.10)&(forward<1.3)&(u>=2)&(u<cols-2)&(v>=2)&(v<rows-2)
        green = mask[v[visible],u[visible]]>0
        self.last_clear[visible] = np.where(green, stamp, -np.inf)
        self.safe = minimum_filter(self.last_clear, footprint=self.footprint, mode='constant', cval=-np.inf)

    def free(self, segment, stamp):
        col = np.rint((segment[:,0]+.5)/self.step).astype(int)
        row = np.rint((segment[:,1]+1.)/self.step).astype(int)
        valid = (row>=0)&(row<self.safe.shape[0])&(col>=0)&(col<self.safe.shape[1])
        return bool(valid.all() and np.all(self.safe[row,col] >= stamp-8.))


def candidates(pose, distance, side, goal):
    x,y,yaw = pose
    box_x = x+(distance+.11)*math.cos(yaw)+side*math.sin(yaw)
    box_y = y+(distance+.11)*math.sin(yaw)-side*math.cos(yaw)
    for direction in (1,-1):
        lane = box_y+direction*.36
        keys = np.array([[x,y],[box_x-.26,lane],[box_x+.45,lane],[goal[0],goal[1]]])
        if np.any(np.diff(keys[:,0]) <= .08):
            continue
        parts = []
        for p,q in zip(keys,keys[1:]):
            t = np.linspace(0,1,40,endpoint=False)
            parts.append(np.column_stack((p[0]+(q[0]-p[0])*t,p[1]+(q[1]-p[1])*t*t*(3-2*t))))
        yield np.vstack(parts+[keys[-1:]])
