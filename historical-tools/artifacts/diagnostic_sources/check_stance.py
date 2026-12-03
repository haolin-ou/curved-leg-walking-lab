import json,numpy as np
from pathlib import Path
P=Path(__file__).resolve().parent
for name in ['forward','backward','stiff','slow']:
 rows=json.loads((P/'artifacts'/f'{name}_trace.json').read_text(encoding='utf-8'));segments=[]
 for side in ['l','r']:
  start=None;peak=0;dt=0
  for r in rows:
   pos=np.array(r['feet'][side])[:2]
   if r['loads'][side]>.3:
    if start is None:start=pos
    peak=max(peak,float(np.linalg.norm(pos-start)));dt+=.05
   elif start is not None:
    if dt>.3:segments.append((side,peak,dt))
    start=None;peak=0;dt=0
 print(name,'stance peak max',max(v[1] for v in segments),'median',np.median([v[1] for v in segments]))


