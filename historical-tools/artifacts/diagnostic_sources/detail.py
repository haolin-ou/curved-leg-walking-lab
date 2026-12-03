exec(open(__file__.replace('detail.py','probe.py'),encoding='utf-8-sig').read().split('rows=[]')[0])
for i in range(1100):
 s.step((.25,0,0))
 if i in [199,269,319,379,539,599,659,999,1099]:
  print('T',s.data.time,s.stage,'yaw',s.yaw())
  print('base plan',s.plan.qpos[:3],'actual',s.data.qpos[:3])
  print('feet desired',s.feet,'actual',{k:s.data.xpos[v] for k,v in s.foot_ids.items()})
  print('angles',{n:round(s.commanded[i],3) for i,n in enumerate(s.names)})
  print('com plan',s.plan.subtree_com[1],'actual',s.data.subtree_com[1])
