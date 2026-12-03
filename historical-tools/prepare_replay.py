import json
import mujoco
from runtime import WalkingSimulation,P
s=WalkingSimulation();rows=json.loads((P/'artifacts/forward_poses.json').read_text(encoding='utf-8'))
out={'qpos_addresses':{n:int(s.model.joint(n).qposadr[0]) for n in s.names},'samples':[]}
for frame in [1,80,105,165,210,250,320]:
 s.data.qpos[:]=rows[frame-1]['qpos'];mujoco.mj_forward(s.model,s.data)
 out['samples'].append({'frame':frame,'positions':{n:s.data.xpos[s.model.body(n).id].tolist() for n in ['pelvis']+s.names}})
(P/'artifacts/replay_joint_map.json').write_text(json.dumps(out),encoding='utf-8')
