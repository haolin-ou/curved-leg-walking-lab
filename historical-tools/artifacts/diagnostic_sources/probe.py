import json
import numpy as np
from runtime import WalkingSimulation,P
s=WalkingSimulation()
for _ in range(200):s.step()
rows=[]
for i in range(2200):
 s.step((.25,0,0))
 if i%10==0:
  rows.append({'t':s.data.time,'stage':s.stage,'pos':s.data.qpos[:3].tolist(),'com':s.data.subtree_com[1].tolist(),'upright':s.uprightness(),'feet':{k:s.data.xpos[v].tolist() for k,v in s.foot_ids.items()},'torque':float(abs(s.data.actuator_force).max()),'error':float(np.max(abs(s.data.qpos[s.qadr]-s.commanded)))})
 if i%100==0:print(i,s.stage,s.count,np.round(s.data.qpos[:3],3),round(s.uprightness(),3),flush=True)
 if s.uprightness()<.7:break
(P/'artifacts/probe.json').write_text(json.dumps(rows),encoding='utf-8')
print('END',s.count,rows[-1])
