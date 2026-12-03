"""Free-root physical runtime for the Blender robot. Only reset writes qpos."""
from pathlib import Path
import json,math
import numpy as np
import mujoco
HERE=Path(__file__).resolve().parent
DEFAULT_SCENE=HERE/'model/scene.xml'
def load_model(scene=DEFAULT_SCENE):
 scene=Path(scene)
 return mujoco.MjModel.from_xml_string(scene.read_text(encoding='utf-8'),assets={'assets/'+p.name:p.read_bytes() for p in (scene.parent/'assets').glob('*.obj')})
class CurvedSimulation:
 control_dt=.02
 def __init__(self,scene=DEFAULT_SCENE):
  self.model=load_model(scene);self.data=mujoco.MjData(self.model)
  self.substeps=round(self.control_dt/self.model.opt.timestep)
  self.ids=self.model.actuator_trnid[:,0]
  self.names=[self.model.joint(int(j)).name for j in self.ids]
  self.qadr=self.model.jnt_qposadr[self.ids];self.dadr=self.model.jnt_dofadr[self.ids]
  self.trunk_id=self.model.body('pelvis').id;self.root_adr=0;self.root_dof_adr=0
  source=json.loads((Path(scene).parent/'blender_export.json').read_text(encoding='utf-8'))
  self.poses={name:np.array([source['poses'][i]['joint_angles'][n] for n in self.names]) for i,name in enumerate(['stand','crouch','fold'])}
  self.joint_limits=self.model.jnt_range[self.ids]
  self.phase=0
  self.reset()
 def reset(self):
  mujoco.mj_resetData(self.model,self.data)
  self.data.qpos[self.qadr]=self.poses['stand']
  self.data.qpos[2]+=.001
  self.data.ctrl[:]=self.poses['stand']
  self.commanded=self.poses['stand'].copy();self.mode='stand';self.phase=0
  self.transition_time=0;self.transition_from=self.commanded.copy();self.transition_to=self.commanded.copy()
  self.transition_duration=2.5;self.roll_time=0
  mujoco.mj_forward(self.model,self.data)
 def uprightness(self):return float(self.data.xmat[self.trunk_id].reshape(3,3)[2,2])
 def yaw(self):
  R=self.data.xmat[self.trunk_id].reshape(3,3);return math.atan2(R[1,0],R[0,0])
 def _transition(self,pose,mode,duration=2.5):
  self.transition_from=self.commanded.copy();self.transition_to=self.poses[pose].copy()
  self.transition_time=0;self.transition_duration=duration;self.mode=mode
 def toggle_fold(self):
  if self.mode in ['folding','folded','crouch']:self._transition('stand','unfolding')
  else:self._transition('fold','folding')
  return True
 def crouch(self):self._transition('crouch','crouching')
 def trigger_roll(self):
  self._transition('fold','roll',.8);self.roll_time=0
  return True
 def _gait(self,command):
  target=self.poses['stand'].copy()
  a=min(.012,abs(command[0])*.035+abs(command[2])*.006)
  sign=1 if command[0]>=0 else -1
  self.phase+=self.control_dt*math.tau*.75
  scale=float(self.model.body_pos[self.model.body('knee_l').id,2]/-.055)
  l1=math.hypot(.030,.055)*scale;l2=math.hypot(.034,.051)*scale
  for side,phase in [('l',self.phase),('r',self.phase+math.pi)]:
   amp=a*(1+(.35 if side=='r' else -.35)*command[2])
   x=.004*scale-sign*amp*math.cos(phase)
   z=-.106*scale+.003*max(0,math.sin(phase))
   dist=min(l1+l2-.0001,math.hypot(x,z))
   th=math.atan2(x,-z)-math.acos(np.clip((l1*l1+dist*dist-l2*l2)/(2*l1*dist),-1,1))
   th2=math.atan2(x-l1*math.sin(th),-z-l1*math.cos(th))
   h=math.atan2(-.030,.055)-th
   k=math.atan2(.034,.051)-th2-h
   for name,value in [('hip_'+side,h),('knee_'+side,k),('ankle_'+side,-h-k)]:target[self.names.index(name)]=value
  return target
 def step(self,command=(0,0,0)):
  command=np.asarray(command,float)
  if command.shape!=(3,) or not np.isfinite(command).all():raise ValueError('Expected three finite control values')
  target=self.poses['stand'].copy()
  if self.mode in ['folding','unfolding','crouching','roll']:
   self.transition_time+=self.control_dt
   t=min(1,self.transition_time/self.transition_duration);w=t*t*(3-2*t)
   target=self.transition_from+w*(self.transition_to-self.transition_from)
   if self.mode=='roll':
    self.roll_time+=self.control_dt
    if self.roll_time>1 and self.roll_time<1.35:
     for side in ['l','r']:target[self.names.index('ankle_'+side)]+=.5
    if self.roll_time>3.0:self.mode='folded'
   elif t>=1:self.mode={'folding':'folded','unfolding':'stand','crouching':'crouch'}[self.mode]
  elif self.mode=='folded':target=self.poses['fold'].copy()
  elif self.mode=='crouch':target=self.poses['crouch'].copy()
  elif np.linalg.norm(command)>.02:
   self.mode='walk_trial';target=self._gait(command)
  else:self.mode='stand'
  target=np.clip(target,self.joint_limits[:,0],self.joint_limits[:,1])
  self.commanded += np.clip(target-self.commanded,-2.4*self.control_dt,2.4*self.control_dt)
  self.data.ctrl[:]=self.commanded
  warnings=self.data.warning.number.copy()
  for _ in range(self.substeps):mujoco.mj_step(self.model,self.data)
  if not np.isfinite(self.data.qpos).all() or np.any(self.data.warning.number>warnings):raise RuntimeError('Physics state or solver warning')
 def target_rmse(self,pose):return float(np.sqrt(np.mean((self.data.qpos[self.qadr]-self.poses[pose])**2)))

