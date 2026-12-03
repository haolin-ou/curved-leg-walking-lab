import sys,json
sys.path.insert(0,'curved_sim')
from runtime import CurvedSimulation
import mujoco,numpy as np
for dt in [.002,.001]:
 for feedback in [False,True]:
  s=CurvedSimulation();s.model.opt.timestep=dt;s.substeps=round(.02/dt)
  start=s.data.qpos[:3].copy();rows=[]
  for i in range(500):
   if feedback:s.step()
   else:
    for k in range(s.substeps):mujoco.mj_step(s.model,s.data)
   if i%100==99:
    rows.append({'t':float(s.data.time),'p':s.data.qpos[:3].tolist(),'v':s.data.qvel[:6].tolist(),'contacts':int(s.data.ncon),
     'upright':s.uprightness(),'qerr':float(np.max(np.abs(s.data.qpos[s.qadr]))),'torque':float(np.max(np.abs(s.data.actuator_force)))})
  print(json.dumps({'dt':dt,'feedback':feedback,'rows':rows}))

