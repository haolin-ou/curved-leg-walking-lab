"""Slow free-base walking with orthogonal hip/ankle joints.

Only reset writes the live qpos. Kinematic planning uses a separate MjData;
all live motion comes from finite motor torque and floor contact.
"""
from pathlib import Path
import math,json
import numpy as np
import mujoco
P=Path(__file__).resolve().parent
class WalkingSimulation:
 control_dt=.01
 def __init__(self):
  self.model=mujoco.MjModel.from_xml_string((P/'model/scene.xml').read_text(encoding='utf-8'),assets={'assets/'+p.name:p.read_bytes() for p in (P/'model/assets').glob('*.obj')})
  self.data=mujoco.MjData(self.model);self.plan=mujoco.MjData(self.model)
  self.ids=self.model.actuator_trnid[:,0];self.names=[self.model.joint(int(j)).name for j in self.ids]
  self.qadr=self.model.jnt_qposadr[self.ids];self.dadr=self.model.jnt_dofadr[self.ids]
  self.index={n:i for i,n in enumerate(self.names)};self.substeps=round(self.control_dt/self.model.opt.timestep)
  self.trunk_id=self.model.body('pelvis').id
  self.scale=abs(self.model.body('knee_l').pos[2]/.055)
  self.L1=math.hypot(.030,.055)*self.scale;self.L2=math.hypot(.034,.051)*self.scale
  self.foot_ids={side:self.model.body('ankle_roll_'+side).id for side in ['l','r']}
  self.reset()
 def reset(self):
  mujoco.mj_resetData(self.model,self.data);self.data.qpos[2]+=.001;mujoco.mj_forward(self.model,self.data)
  self.commanded=np.zeros(self.model.nu);self.mode='stand';self.t=0;self.stage='idle';self.count=0;self.next_side='l';self.closing=False
 def uprightness(self):return float(self.data.xmat[self.trunk_id].reshape(3,3)[2,2])
 def yaw(self):
  R=self.data.xmat[self.trunk_id].reshape(3,3);return math.atan2(R[1,0],R[0,0])
 def ik(self,base,feet):
  target=np.zeros(self.model.nu)
  for side in ['l','r']:
   hip=self.model.body('hip_roll_'+side).pos
   x,y,z=feet[side]-base-hip
   roll=math.atan2(y,-z);z=-math.hypot(y,z)
   r=math.hypot(x,z)
   theta=math.atan2(x,-z)-math.acos(np.clip((self.L1**2+r*r-self.L2**2)/(2*self.L1*r),-1,1))
   theta2=math.atan2(x-self.L1*math.sin(theta),-z-self.L1*math.cos(theta))
   h=math.atan2(-.030,.055)-theta;k=math.atan2(.034,.051)-theta2-h
   for n,v in [('hip_roll',roll),('hip',h),('knee',k),('ankle',-h-k),('ankle_roll',-roll)]:target[self.index[n+'_'+side]]=v
  return target
 def solve(self,com,feet,height=.130):
  base=np.array([*com,height])
  for _ in range(3):
   target=self.ik(base,feet)
   self.plan.qpos[:3]=base;self.plan.qpos[3:7]=[1,0,0,0];self.plan.qpos[self.qadr]=target
   mujoco.mj_forward(self.model,self.plan)
   base[:2]+=np.asarray(com)-self.plan.subtree_com[self.trunk_id,:2]
  return target
 def begin(self):
  yaw=self.yaw();c,s=math.cos(yaw),math.sin(yaw)
  self.heading=np.array([[c,s,0],[-s,c,0],[0,0,1.]])
  self.feet={side:self.heading@self.data.xpos[b] for side,b in self.foot_ids.items()}
  self.com=(self.heading@self.data.subtree_com[self.trunk_id])[:2].copy();self.height=float(self.data.qpos[2])
  self.stage='lower';self.closing=False;self.t=0;self.from_com=self.com.copy();self.from_height=self.height
 def segment(self,stage):
  self.stage=stage;self.t=0;self.from_com=self.com.copy()
  if stage=='shift':
   self.swing=self.next_side;self.support='r' if self.swing=='l' else 'l'
   self.to_com=self.feet[self.support][:2]+[.009*self.scale,-.018 if self.support=='l' else .018]
  elif stage=='swing':
   self.start_foot=self.feet[self.swing].copy();self.end_foot=self.start_foot.copy()
   self.end_foot[0]=self.feet[self.support][0]+(0 if self.closing else self.direction*.028)
  elif stage=='center':self.to_com=(self.feet['l'][:2]+self.feet['r'][:2])/2+[.009*self.scale,0]
 def step(self,command=(0,0,0)):
  command=np.asarray(command,dtype=float)
  if command.shape!=(3,) or not np.isfinite(command).all():raise ValueError('Expected three finite command values')
  moving=abs(command[0])>.02
  if self.stage=='idle' and moving:self.direction=1 if command[0]>=0 else -1;self.begin()
  target=self.commanded.copy()
  if self.stage!='idle':
   self.t+=self.control_dt
   duration={'lower':1.,'shift':2.4,'swing':1.5,'land':.3,'center':2.4}[self.stage]
   u=min(1,self.t/duration);w=u*u*u*(10+u*(-15+6*u))
   if self.stage=='lower':self.height=self.from_height+(.130-self.from_height)*w
   elif self.stage in ['shift','center']:self.com=self.from_com+w*(self.to_com-self.from_com)
   elif self.stage=='swing':
    v=np.clip((u-.22)/.56,0,1);v=v*v*v*(10+v*(-15+6*v))
    self.feet[self.swing]=self.start_foot+v*(self.end_foot-self.start_foot)
    z=min(1,u/.22,(1-u)/.22);z=z*z*z*(10+z*(-15+6*z))
    self.feet[self.swing][2]+=.015*z
   target=self.solve(self.com,self.feet,self.height)
   if u>=1:
    if self.stage=='lower':self.segment('shift')
    elif self.stage=='shift':self.segment('swing')
    elif self.stage=='swing':self.segment('land')
    elif self.stage=='land':
     self.count+=1;self.next_side=self.support
     if moving:self.direction=1 if command[0]>=0 else -1
     if self.closing:self.segment('center')
     else:
      self.closing=not moving
      self.segment('shift')
    elif self.stage=='center':self.stage='idle'
   self.mode='walk_'+self.stage if self.stage!='idle' else 'stand'
  target=np.clip(target,self.model.jnt_range[self.ids,0],self.model.jnt_range[self.ids,1])
  self.commanded+=np.clip(target-self.commanded,-3*self.control_dt,3*self.control_dt)
  self.data.ctrl[:]=self.commanded
  for _ in range(self.substeps):mujoco.mj_step(self.model,self.data)
  if not np.isfinite(self.data.qpos).all() or self.data.warning.number.sum():raise RuntimeError('Physics diverged')



