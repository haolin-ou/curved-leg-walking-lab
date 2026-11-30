"""Measured gait acceptance: real sole clearance, contact loads and landed step advance."""
from pathlib import Path
import json,hashlib
import numpy as np
import mujoco
from runtime import WalkingSimulation,P

def record(s):
 loads={x:0. for x in ['l','r']};deep=[]
 for i,c in enumerate(s.data.contact):
  b1,b2=[int(s.model.geom_bodyid[g]) for g in [c.geom1,c.geom2]]
  f=np.zeros(6);mujoco.mj_contactForce(s.model,s.data,i,f)
  if b1==0 or b2==0:
   for side,b in s.foot_ids.items():
    if b1==b or b2==b:loads[side]+=max(0,float(f[0]))
  elif c.dist<-.0005:deep.append((s.model.body(b1).name,s.model.body(b2).name))
 soles={}
 for side,b in s.foot_ids.items():
  a=np.linspace(0,2*np.pi,64);points=np.column_stack((.009+.040*np.cos(a),.032*np.sin(a),np.full(64,-.025)))*s.scale
  R=s.data.xmat[b].reshape(3,3);soles[side]=float((points@R.T+s.data.xpos[b])[:,2].min())
 return {'t':float(s.data.time),'stage':s.stage,'step_count':s.count,'swing':getattr(s,'swing',None),'pos':s.data.qpos[:3].tolist(),'upright':s.uprightness(),'yaw':s.yaw(),'feet':{k:s.data.xpos[b].tolist() for k,b in s.foot_ids.items()},'sole_min_z':soles,'loads':loads,'torque':float(abs(s.data.actuator_force).max()),'self_penetrations':deep}

def trial(name,seconds,command):
 s=WalkingSimulation()
 for _ in range(200):s.step()
 origin=s.data.qpos[:3].copy();rows=[];poses=[]
 for i in range(round(seconds/s.control_dt)):
  s.step(command)
  if i%5==0:rows.append(record(s))
  if i%4==0:poses.append({'t':float(s.data.time),'qpos':s.data.qpos.tolist(),'stage':s.stage,'swing':getattr(s,'swing',None)})
 stopstart=s.data.time
 for i in range(1300):
  s.step()
  if i%5==0:rows.append(record(s))
  if i%4==0:poses.append({'t':float(s.data.time),'qpos':s.data.qpos.tolist(),'stage':s.stage,'swing':getattr(s,'swing',None)})
 # Only score swings observed from beginning through the subsequent landing.
 steps=[];current=None
 for r in rows:
  if r['stage']=='swing':
   side=r['swing']
   if current is None:current={'side':side,'from':np.array(r['feet'][side]),'support_from':np.array(r['feet']['r' if side=='l' else 'l']),'clearance':0.,'single_support_s':0.,'peak_support_slip':0.}
   other='r' if side=='l' else 'l'
   current['clearance']=max(current['clearance'],r['sole_min_z'][side])
   if r['loads'][side]<.1 and r['loads'][other]>2:current['single_support_s']+=.05
   current['peak_support_slip']=max(current['peak_support_slip'],float(np.linalg.norm(np.array(r['feet'][other])[:2]-current['support_from'][:2])))
  elif current is not None:
   current['advance']=float((np.array(r['feet'][current['side']])-current.pop('from'))[0]);current.pop('support_from')
   steps.append(current);current=None
 stance_slips=[]
 for side in ['l','r']:
  start=None;peak=0.;contact_time=0.
  for r in rows:
   pos=np.array(r['feet'][side])[:2]
   if r['loads'][side]>.3:
    if start is None:start=pos
    peak=max(peak,float(np.linalg.norm(pos-start)));contact_time+=.05
   elif start is not None:
    if contact_time>.3:stance_slips.append(peak)
    start=None;peak=0.;contact_time=0.
  if start is not None and contact_time>.3:stance_slips.append(peak)
 report={'max_whole_stance_slip_m':max(stance_slips,default=0.),'median_whole_stance_slip_m':float(np.median(stance_slips)) if stance_slips else 0.,'name':name,'duration_s':seconds,'stop_duration_s':float(s.data.time-stopstart),'completed_steps':s.count,'displacement_m':(s.data.qpos[:3]-origin).tolist(),'min_upright':min(x['upright'] for x in rows),'max_abs_yaw_deg':max(abs(x['yaw']) for x in rows)*180/np.pi,'max_torque_Nm':max(x['torque'] for x in rows),'final_speed_m_s':float(np.linalg.norm(s.data.qvel[:3])),'final_mode':s.stage,'physics_warnings':int(s.data.warning.number.sum()),'external_forces_nonzero':int(np.count_nonzero(s.data.xfrc_applied)+np.count_nonzero(s.data.qfrc_applied)),'self_penetration_pairs':sorted(set(tuple(p) for r in rows for p in r['self_penetrations'])),'steps':steps}
 direction=np.sign(command[0]);checks={'upright':report['min_upright']>.97,'distance':report['displacement_m'][0]*direction>.12 if direction else np.linalg.norm(report['displacement_m'][:2])<.005,'clean_physics':report['physics_warnings']==0 and report['external_forces_nonzero']==0 and not report['self_penetration_pairs'],'stopped':report['final_speed_m_s']<.005 and s.stage=='idle'}
 if direction:checks.update({'alternating':all(a['side']!=b['side'] for a,b in zip(steps,steps[1:])),'clearance':len(steps)>=6 and min(x['clearance'] for x in steps)>.008,'single_support':min(x['single_support_s'] for x in steps)>.4,'foot_advance':min(x['advance']*direction for x in steps)>.018,'single_support_slip':max(x['peak_support_slip'] for x in steps)<.003,'whole_stance_slip':report['max_whole_stance_slip_m']<.008})
 report['checks']={k:bool(v) for k,v in checks.items()};report['passed']=bool(all(checks.values()))
 (P/'artifacts'/f'{name}_trace.json').write_text(json.dumps(rows),encoding='utf-8')
 (P/'artifacts'/f'{name}_poses.json').write_text(json.dumps(poses),encoding='utf-8')
 print(name,json.dumps(report),flush=True)
 return report
if __name__=='__main__':
 report={'scene_sha256':hashlib.sha256((P/'model/scene.xml').read_bytes()).hexdigest(),'runtime_sha256':hashlib.sha256((P/'runtime.py').read_bytes()).hexdigest(),'mujoco':mujoco.__version__,'scenarios':{}}
 for name,seconds,cmd in [('standing',10,(0,0,0)),('forward',45,(.25,0,0)),('backward',32,(-.25,0,0))]:report['scenarios'][name]=trial(name,seconds,cmd)
 (P/'artifacts/walking_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')


