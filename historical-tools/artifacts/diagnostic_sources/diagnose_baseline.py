from pathlib import Path
import sys,json
import numpy as np
import mujoco
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'curved_sim'))
from runtime import CurvedSimulation
s=CurvedSimulation()
for _ in range(100):s.step()
out={'com_m':s.data.subtree_com[1].tolist(),'pelvis_m':s.data.qpos[:3].tolist(),'legs':{}}
for side in ['l','r']:
 b=s.model.body('ankle_'+side).id
 jp=np.zeros((3,s.model.nv));jr=np.zeros_like(jp)
 mujoco.mj_jacBody(s.model,s.data,jp,jr,b)
 cols=[s.model.joint(n+'_'+side).dofadr[0] for n in ['hip','knee','ankle']]
 out['legs'][side]={'foot_m':s.data.xpos[b].tolist(),'lateral_jacobian_norm':float(np.linalg.norm(jp[1,cols])), 'foot_position_rank':int(np.linalg.matrix_rank(jp[:,cols],tol=1e-8))}
height={side:[] for side in ['l','r']}
for _ in range(300):
 s.step((.25,0,0))
 for side in height:height[side].append(float(s.data.xpos[s.model.body('ankle_'+side).id,2]))
out['walking_foot_vertical_range_m']={side:max(v)-min(v) for side,v in height.items()}
p=Path(__file__).resolve().parent/'artifacts/baseline_diagnosis.json';p.write_text(json.dumps(out,indent=2),encoding='utf-8');print(json.dumps(out,indent=2))
assert min(x['foot_position_rank'] for x in out['legs'].values())==3, 'Cannot move a foot laterally: all three leg axes are parallel'
