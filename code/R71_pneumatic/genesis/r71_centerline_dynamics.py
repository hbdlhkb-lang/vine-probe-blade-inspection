#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Clean-room L1 reduced-order centerline physical representation; Cosserat-inspired, not full Cosserat/FEM."""
from __future__ import annotations
from dataclasses import dataclass, field
import math
import numpy as np

@dataclass
class CenterlineParameters:
    line_density_kg_per_m: float
    axial_stiffness_n_m: float
    bend_stiffness_nm2: float
    damping_n_s_m: float
    contact_stiffness_n_m: float
    mu_contact: float
    gravity_m_s2: float=9.81
    friction_v0_m_s: float=1e-3
    min_segment_m: float=0.005
    max_segment_m: float=0.025
    def validate(self):
        vals=(self.line_density_kg_per_m,self.axial_stiffness_n_m,self.bend_stiffness_nm2,
              self.damping_n_s_m,self.contact_stiffness_n_m,self.mu_contact,
              self.friction_v0_m_s,self.min_segment_m,self.max_segment_m)
        if not all(v is not None and math.isfinite(float(v)) for v in vals): raise ValueError("parameters must be finite")
        if min(self.line_density_kg_per_m,self.axial_stiffness_n_m,self.bend_stiffness_nm2,
               self.contact_stiffness_n_m,self.friction_v0_m_s,self.min_segment_m,
               self.max_segment_m)<=0: raise ValueError("line density/stiffness/scales must be positive")
        if self.damping_n_s_m<0 or self.mu_contact<0 or self.min_segment_m>self.max_segment_m:
            raise ValueError("invalid damping/friction/segment bounds")

@dataclass
class CenterlineState:
    positions_m: np.ndarray
    velocities_m_s: np.ndarray
    rest_lengths_m: np.ndarray
    curvature_history: list=field(default_factory=list)
    contact_history: list=field(default_factory=list)
    inserted_length_m: float=0.0
    time_s: float=0.0
    @classmethod
    def straight(cls,length_m,nodes=8):
        if length_m<=0 or nodes<2: raise ValueError("invalid initial line")
        x=np.zeros((nodes,3));x[:,0]=np.linspace(0,length_m,nodes)
        return cls(x,np.zeros_like(x),np.linalg.norm(np.diff(x,axis=0),axis=1))
    @property
    def lumped_node_masses_kg(self):
        """Lumped node masses from measured line density and tributary rest length."""
        if len(self.positions_m) != len(self.rest_lengths_m) + 1:
            raise ValueError("centerline topology/rest-length mismatch")
        tributary = np.zeros(len(self.positions_m), dtype=float)
        if len(self.rest_lengths_m):
            tributary[0] = 0.5 * self.rest_lengths_m[0]
            tributary[-1] = 0.5 * self.rest_lengths_m[-1]
            if len(tributary) > 2:
                tributary[1:-1] = 0.5 * (self.rest_lengths_m[:-1] + self.rest_lengths_m[1:])
        return self._line_density_kg_per_m * tributary

    _line_density_kg_per_m: float = field(default=0.0, repr=False)

    def set_line_density(self, value):
        if not math.isfinite(float(value)) or float(value) <= 0:
            raise ValueError("line_density_kg_per_m must be finite and positive")
        self._line_density_kg_per_m = float(value)

    def insert_material(self,feed_m,p):
        if feed_m<0: raise ValueError("feed must be non-negative")
        left=feed_m;inserted=0.0
        while left>=p.min_segment_m:
            d=self.positions_m[-1]-self.positions_m[-2];u=d/max(np.linalg.norm(d),1e-12)
            seg=min(left,p.max_segment_m);new=self.positions_m[-1]+seg*u
            if len(self.positions_m)>=3:
                d0=self.positions_m[-1]-self.positions_m[-2]
                d1=self.positions_m[-2]-self.positions_m[-3]
                turn=d0/max(np.linalg.norm(d0),1e-12)-d1/max(np.linalg.norm(d1),1e-12)
                new+=.5*seg*turn
            self.positions_m=np.vstack((self.positions_m,new))
            self.velocities_m_s=np.vstack((self.velocities_m_s,self.velocities_m_s[-1]))
            self.rest_lengths_m=np.append(self.rest_lengths_m,seg)
            left-=seg;inserted+=seg
        self.inserted_length_m+=inserted
        return inserted
    def step(self,dt,pressure_pa,tip_area_m2,p,wall_y_m=None,wall_z_m=None):
        if self._line_density_kg_per_m <= 0:
            self.set_line_density(p.line_density_kg_per_m)
        if dt<=0 or pressure_pa<0 or tip_area_m2<=0: raise ValueError("invalid step inputs")
        p.validate();x=self.positions_m;v=self.velocities_m_s;n=len(x);f=np.zeros_like(x)
        masses=self.lumped_node_masses_kg
        if np.any(masses <= 0) or not np.isfinite(masses).all():
            raise ValueError("invalid lumped node masses; check line density and rest lengths")
        # Axial elastic forces.
        for i in range(n-1):
            d=x[i+1]-x[i];L=np.linalg.norm(d)
            if L>1e-12:
                fs=p.axial_stiffness_n_m*(L-self.rest_lengths_m[i])*d/L
                f[i]+=fs;f[i+1]-=fs
        # Discrete bending force from second-difference energy (equivalent stiffness proxy).
        if n>=3:
            lap=x[:-2]-2*x[1:-1]+x[2:]
            fb=-(p.bend_stiffness_nm2/max(float(np.mean(self.rest_lengths_m))**3,1e-12))*lap
            f[:-2]+=fb;f[1:-1]-=2*fb;f[2:]+=fb
        f[-1,0]+=pressure_pa*tip_area_m2
        f[:,1]-=masses*p.gravity_m_s2
        contacts=[]
        for i in range(1,n):
            normal=np.zeros(3)
            if wall_y_m is not None and x[i,1]<wall_y_m:
                normal[1]+=p.contact_stiffness_n_m*(wall_y_m-x[i,1])
            if wall_z_m is not None and abs(x[i,2])>wall_z_m:
                normal[2]-=math.copysign(p.contact_stiffness_n_m*(abs(x[i,2])-wall_z_m),x[i,2])
            fn=np.linalg.norm(normal)
            if fn>0:
                nhat=normal/fn;vt=v[i]-np.dot(v[i],nhat)*nhat;speed=np.linalg.norm(vt)
                if speed>1e-12: normal-=p.mu_contact*fn*math.tanh(speed/p.friction_v0_m_s)*vt/speed
                f[i]+=normal;contacts.append({"node":i,"normal_N":float(fn),"slip_speed_m_s":float(speed)})
        f-=p.damping_n_s_m*v
        # Semi-implicit Euler.
        self.velocities_m_s+=f/masses[:,None]*dt
        self.positions_m+=self.velocities_m_s*dt
        self.time_s+=dt
        curv=[]
        for i in range(1,n-1):
            a=x[i]-x[i-1];b=x[i+1]-x[i];na=np.linalg.norm(a);nb=np.linalg.norm(b)
            if na>1e-12 and nb>1e-12:curv.append(float(np.linalg.norm(b/nb-a/na)/(.5*(na+nb))))
        self.curvature_history.append(curv);self.contact_history.append(contacts)
        return {"time_s":self.time_s,"node_count":len(x),
          "max_speed_m_s":float(np.max(np.linalg.norm(self.velocities_m_s,axis=1))),
          "max_curvature_1_m":max(curv,default=0.0),"contact_count":len(contacts),
          "evidence_level":"L1","model_label":"reduced-order centerline physical representation"}
