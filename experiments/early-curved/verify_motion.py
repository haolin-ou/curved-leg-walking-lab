"""Measured trials with free-base dynamics, contacts, and bounded motor forces."""
from pathlib import Path
import json,hashlib,math
import numpy as np
import mujoco
from runtime import CurvedSimulation,DEFAULT_SCENE
HERE=Path(__file__).resolve().parent;ART=HERE/'artifacts'
s=CurvedSimulation()
def trial(name,seconds,command=(0,0,0),action=None,reset=True):
 if reset:
  s.reset()
  for _ in range(100):s.step()
 if action:action()
 origin=s.data.qpos[:3].copy();rows=[];rotation=0.;previous=s.data.xmat[s.trunk_id].reshape(3,3).copy()
 error=None
 for i in range(round(seconds/s.control_dt)):
  try:s.step(command)
  except Exception as ex:error=str(ex);break
  R=s.data.xmat[s.trunk_id].reshape(3,3).copy();delta=R@previous.T;quat=np.zeros(4);mujoco.mju_mat2Quat(quat,delta.ravel())
  if quat[0]<0:quat=-quat
  length=np.linalg.norm(quat[1:])
  if length>1e-12:rotation+=2*math.atan2(length,quat[0])*quat[2]/length
  previous=R
  support=[False,False];selfpairs=set()
  for ci,c in enumerate(s.data.contact):
   b1,b2=[int(s.model.geom_bodyid[g]) for g in [c.geom1,c.geom2]]
   if b1==0 or b2==0:
    body=b2 if b1==0 else b1;bn=s.model.body(body).name
    force=np.zeros(6);mujoco.mj_contactForce(s.model,s.data,ci,force)
    if force[0]>.05:
     if bn=='ankle_l':support[0]=True
     if bn=='ankle_r':support[1]=True
   elif c.dist<-.0005:selfpairs.add(s.model.body(b1).name+'/'+s.model.body(b2).name)
  rows.append({'t':round(i*s.control_dt,3),'pos':s.data.qpos[:3].tolist(),'upright':s.uprightness(),'rotation':rotation,
   'support':support,'self_pairs':sorted(selfpairs),'torque':float(abs(s.data.actuator_force).max()),
   'joints':s.data.qpos[s.qadr].tolist()})
 pos=np.array([r['pos'] for r in rows]);tail=rows[-50:]
 report={'duration_s':len(rows)*s.control_dt,'finite':bool(np.isfinite(s.data.qpos).all()),'error':error,
 'physics_warnings':int(s.data.warning.number.sum()),'external_forces_nonzero':int(np.count_nonzero(s.data.xfrc_applied)),
 'displacement_m':(s.data.qpos[:3]-origin).tolist(),'min_upright':min(r['upright'] for r in rows),
 'final_upright':s.uprightness(),'final_speed':float(np.linalg.norm(s.data.qvel[:3])),
 'max_torque_Nm':max(r['torque'] for r in rows),'net_pitch_rotation_deg':rotation*180/math.pi,
 'foot_support_fraction':sum(any(r['support']) for r in rows)/len(rows),
 'single_support_s':[sum(r['support'][i] and not r['support'][1-i] for r in rows)*s.control_dt for i in (0,1)],
 'max_joint_change_rad':float(np.max(abs(np.array([r['joints'] for r in rows])-rows[0]['joints']))),
 'target_error_rad':s.target_rmse('fold' if name in ['fold','roll_trial'] else 'crouch' if name=='crouch' else 'stand'),
 'self_penetration_pairs_over_0p5mm':sorted(set(x for r in rows for x in r['self_pairs']))}
 if name=='standing':report['passed']=report['min_upright']>.98 and np.linalg.norm(report['displacement_m'][:2])<.01 and report['final_speed']<.01
 elif name=='walking_trial':report['passed']=report['min_upright']>.85 and report['displacement_m'][0]>.06 and min(report['single_support_s'])>.05
 elif name in ['fold','crouch','unfold']:report['passed']=report['target_error_rad']<.15 and report['final_upright']>.85 and report['final_speed']<.1
 elif name=='roll_trial':report['passed']=300<abs(report['net_pitch_rotation_deg'])<420 and report['final_upright']>.85
 report['passed']=bool(report['passed'] and not error and report['physics_warnings']==0)
 (ART/(name+'_trace.json')).write_text(json.dumps(rows),encoding='utf-8')
 return report
report={'scene_sha256':hashlib.sha256(DEFAULT_SCENE.read_bytes()).hexdigest(),'mujoco':mujoco.__version__,
'physics_hz':1/s.model.opt.timestep,'control_hz':1/s.control_dt,'mass_assumption_kg':float(s.model.body_mass.sum()),'scenarios':{}}
for name,duration,cmd,action,reset in [
 ('standing',10,(0,0,0),None,True),
 ('walking_trial',6,(.25,0,0),None,True),
 ('crouch',4,(0,0,0),s.crouch,True),
 ('fold',5,(0,0,0),s.toggle_fold,True),
 ('unfold',5,(0,0,0),s.toggle_fold,False),
 ('roll_trial',6,(0,0,0),s.trigger_roll,True)]:
 report['scenarios'][name]=trial(name,duration,cmd,action,reset)
 print(name,json.dumps(report['scenarios'][name]),flush=True)
(ART/'motion_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')


