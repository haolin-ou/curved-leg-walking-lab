import json
import numpy as np
r=json.load(open(__file__.replace('stats.py','artifacts/probe.json'),encoding='utf-8'))
for side in ['l','r']:
 v=np.array([x['feet'][side] for x in r]);print(side,'lift',v[:,2].max()-v[:,2].min(),'delta',v[-1]-v[0])
