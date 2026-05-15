#!/usr/bin/env python3
# Symlinked copy of gem_planner/frenet_planner.py for ROS1 use.
# Keep this file identical to the ROS2 version at:
#   gem_ws/src/vehicle_drivers/gem_planner/gem_planner/frenet_planner.py
#
# ROS1 nodes import this directly: from frenet_planner import ...

from __future__ import annotations
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np


@dataclass
class FrenetState:
    s: float = 0.0; s_d: float = 0.0; s_dd: float = 0.0
    d: float = 0.0; d_d: float = 0.0; d_dd: float = 0.0


@dataclass
class FrenetTrajectory:
    t:   List[float] = field(default_factory=list)
    s:   List[float] = field(default_factory=list)
    s_d: List[float] = field(default_factory=list)
    s_dd:List[float] = field(default_factory=list)
    d:   List[float] = field(default_factory=list)
    d_d: List[float] = field(default_factory=list)
    d_dd:List[float] = field(default_factory=list)
    x:   List[float] = field(default_factory=list)
    y:   List[float] = field(default_factory=list)
    yaw: List[float] = field(default_factory=list)
    curv:List[float] = field(default_factory=list)
    cost: float = float("inf")


class _QuinticPoly:
    def __init__(self, x0, v0, a0, x1, v1, a1, T):
        self.a0=x0; self.a1=v0; self.a2=a0/2.0
        A=np.array([[T**3,T**4,T**5],[3*T**2,4*T**3,5*T**4],[6*T,12*T**2,20*T**3]])
        b=np.array([x1-self.a0-self.a1*T-self.a2*T**2, v1-self.a1-2*self.a2*T, a1-2*self.a2])
        self.a3,self.a4,self.a5=np.linalg.solve(A,b)
    def x(self,t): return self.a0+self.a1*t+self.a2*t**2+self.a3*t**3+self.a4*t**4+self.a5*t**5
    def dx(self,t): return self.a1+2*self.a2*t+3*self.a3*t**2+4*self.a4*t**3+5*self.a5*t**4
    def ddx(self,t): return 2*self.a2+6*self.a3*t+12*self.a4*t**2+20*self.a5*t**3


class _CubicPoly:
    def __init__(self, x0, v0, x1, v1, T):
        self.a0=x0; self.a1=v0
        A=np.array([[T**2,T**3],[2*T,3*T**2]])
        b=np.array([x1-x0-v0*T, v1-v0])
        self.a2,self.a3=np.linalg.solve(A,b)
    def x(self,t): return self.a0+self.a1*t+self.a2*t**2+self.a3*t**3
    def dx(self,t): return self.a1+2*self.a2*t+3*self.a3*t**2
    def ddx(self,t): return 2*self.a2+6*self.a3*t


class ReferencePath:
    def __init__(self, wx, wy):
        wx=np.array(wx,dtype=float); wy=np.array(wy,dtype=float)
        ds=np.hypot(np.diff(wx),np.diff(wy))
        self.s=np.concatenate([[0.0],np.cumsum(ds)])
        self.x=wx; self.y=wy
        dxds=np.gradient(wx,self.s); dyds=np.gradient(wy,self.s)
        self.yaw=np.arctan2(dyds,dxds)
        ddxds=np.gradient(dxds,self.s); ddyds=np.gradient(dyds,self.s)
        denom=np.maximum(1e-9,(dxds**2+dyds**2)**1.5)
        self.curv=(dxds*ddyds-dyds*ddxds)/denom
        self.length=float(self.s[-1])

    def nearest_index(self, px, py):
        return int(np.argmin((self.x-px)**2+(self.y-py)**2))

    def cartesian_to_frenet(self, px, py, vyaw, vspeed, ax=0.0, ay=0.0):
        idx=self.nearest_index(px,py)
        dx=px-self.x[idx]; dy=py-self.y[idx]
        phi=self.yaw[idx]
        s=float(self.s[idx])
        d=float(-dx*np.sin(phi)+dy*np.cos(phi))
        ye=vyaw-phi
        s_d=float(vspeed*np.cos(ye)); d_d=float(vspeed*np.sin(ye))
        a=float(np.hypot(ax,ay))
        s_dd=float(a*np.cos(ye)); d_dd=float(a*np.sin(ye))
        return FrenetState(s=s,s_d=s_d,s_dd=s_dd,d=d,d_d=d_d,d_dd=d_dd), idx

    def frenet_to_cartesian(self, s, d):
        s=s%self.length
        idx=max(0,min(int(np.searchsorted(self.s,s,"right"))-1,len(self.s)-1))
        phi=float(self.yaw[idx])
        x=float(self.x[idx])+d*float(-np.sin(phi))
        y=float(self.y[idx])+d*float(np.cos(phi))
        return x, y, phi


class FrenetPlanner:
    def __init__(self, ref_path, dt=0.1, T_min=2.0, T_max=4.0, T_step=0.5,
                 d_samples=5, max_d=2.0, ds_speed=0.5, n_speed=3,
                 max_speed=4.0, max_accel=2.0, k_jerk=0.1, k_time=0.1,
                 k_d=1.0, k_speed=0.5):
        self.ref=ref_path; self.dt=dt
        self.T_min=T_min; self.T_max=T_max; self.T_step=T_step
        self.d_samples=d_samples; self.max_d=max_d
        self.ds_speed=ds_speed; self.n_speed=n_speed
        self.max_speed=max_speed; self.max_accel=max_accel
        self.k_jerk=k_jerk; self.k_time=k_time; self.k_d=k_d; self.k_speed=k_speed

    def plan(self, state, target_speed):
        candidates=[]
        for di in np.linspace(-self.max_d,self.max_d,self.d_samples):
            for Ti in np.arange(self.T_min,self.T_max+1e-9,self.T_step):
                lat=_QuinticPoly(state.d,state.d_d,state.d_dd,di,0.0,0.0,Ti)
                for sv in np.linspace(max(0,target_speed-self.ds_speed),
                                       target_speed+self.ds_speed,self.n_speed):
                    lon=_CubicPoly(state.s,state.s_d,state.s+state.s_d*Ti,sv,Ti)
                    traj=self._build(lat,lon,Ti)
                    if traj is not None:
                        traj.cost=self._cost(traj,di,target_speed,Ti)
                        candidates.append(traj)
        return min(candidates,key=lambda t:t.cost,default=None)

    def _build(self, lat, lon, T):
        ts=np.arange(0.0,T+1e-9,self.dt); traj=FrenetTrajectory()
        for t in ts:
            sd=lon.dx(t); sdd=lon.ddx(t)
            if abs(sd)>self.max_speed or abs(sdd)>self.max_accel: return None
            x,y,yaw=self.ref.frenet_to_cartesian(lon.x(t),lat.x(t))
            traj.t.append(t); traj.s.append(lon.x(t)); traj.s_d.append(sd)
            traj.s_dd.append(sdd); traj.d.append(lat.x(t))
            traj.d_d.append(lat.dx(t)); traj.d_dd.append(lat.ddx(t))
            traj.x.append(x); traj.y.append(y); traj.yaw.append(yaw)
        return traj if traj.t else None

    def _cost(self, traj, d_target, target_speed, T):
        jerk_lat=sum(v**2 for v in traj.d_dd)
        jerk_lon=sum(v**2 for v in traj.s_dd)
        lat_dev=sum(d**2 for d in traj.d)
        sp_e=(traj.s_d[-1]-target_speed)**2 if traj.s_d else 0.0
        return (self.k_jerk*(jerk_lat+jerk_lon)+self.k_time*T+
                self.k_d*lat_dev+self.k_speed*sp_e)


def pure_pursuit(cur_x, cur_y, cur_yaw, wx, wy, speed, lookahead, wheelbase):
    lx, ly = None, None
    for i in range(len(wx)):
        if np.hypot(wx[i]-cur_x, wy[i]-cur_y) >= lookahead:
            lx, ly = wx[i], wy[i]; break
    if lx is None:
        lx, ly = float(wx[-1]), float(wy[-1])
    alpha = np.arctan2(ly-cur_y, lx-cur_x) - cur_yaw
    steer = np.arctan2(2.0*wheelbase*np.sin(alpha), lookahead)
    return float(np.clip(steer,-0.5,0.5)), float(speed)


def load_cartesian_waypoints(csv_path):
    import csv as _csv
    xs, ys = [], []
    with open(csv_path) as f:
        for row in _csv.reader(f):
            if len(row) >= 2:
                try: xs.append(float(row[0])); ys.append(float(row[1]))
                except ValueError: pass
    return xs, ys


def generate_oval_waypoints(cx=-17.0, cy=-18.0, rx=18.0, ry=8.0, n=200):
    theta = np.linspace(0, 2*np.pi, n, endpoint=False)
    return (cx+rx*np.cos(theta)).tolist(), (cy+ry*np.sin(theta)).tolist()
