"""Equivalent parking-brake force law, driven only by measured D01 pedal travel.

Hidden manufacturer linkage is not inferred as an exact CAD mechanism. The red
and green physical spring-return plungers latch/release bounded axle torques on
the two fixed wheels. This keeps the base fully dynamic and never writes pose/q.
"""
from __future__ import annotations
import numpy as np

class ParkingBrake:
    def __init__(self):
        self.reset()
    def reset(self):
        self.engaged=False
        self.red_down=False
        self.green_down=False
        self.hold_angles=np.zeros(2,dtype=float)
        self.events=[]
    def update(self,pedal_q,wheel_q,wheel_dq,time_s):
        red,green=map(float,pedal_q)
        old=self.engaged
        if red>.0058 and not self.red_down:
            self.engaged=True
            self.hold_angles=np.asarray(wheel_q,dtype=float).copy()
        if green>.0058 and not self.green_down:
            self.engaged=False
        self.red_down=red>(.0028 if self.red_down else .0058)
        self.green_down=green>(.0028 if self.green_down else .0058)
        if old!=self.engaged:self.events.append({'time_s':float(time_s),'engaged':self.engaged,'pedal_q_m':[red,green],'wheel_angles_rad':list(map(float,wheel_q))})
        return np.clip(120.*(self.hold_angles-wheel_q)-4.*np.asarray(wheel_dq),-5.,5.) if self.engaged else np.zeros(2)
