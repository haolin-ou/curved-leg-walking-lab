import json
import numpy as np
from runtime import WalkingSimulation,P
s=WalkingSimulation()
for _ in range(200):s.step()
results=[]
for direction in [1,-1]:
 origin=s.data.qpos[:3].copy();u=1.
 for i in range(1500):s.step((direction*.25,0,0));u=min(u,s.uprightness())
 for i in range(1300):s.step();u=min(u,s.uprightness())
 r={'direction':direction,'displacement_m':(s.data.qpos[:3]-origin).tolist(),'min_upright':u,'final_speed':float(np.linalg.norm(s.data.qvel[:3])),'stage':s.stage,'peak_arena_bytes':int(s.data.maxuse_arena)}
 r['passed']=bool(u>.97 and r['displacement_m'][0]*direction>.06 and r['final_speed']<.005 and s.stage=='idle')
 results.append(r)
(P/'artifacts/restart_report.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
print(json.dumps(results,indent=2));assert all(r['passed'] for r in results)
