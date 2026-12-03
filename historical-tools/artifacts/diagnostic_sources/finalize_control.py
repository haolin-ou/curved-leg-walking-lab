from pathlib import Path
P=Path(__file__).resolve().parent
p=P/'runtime.py';s=p.read_text(encoding='utf-8-sig')
s='"""Slow free-base walking with orthogonal hip/ankle joints.\n\nOnly reset writes the live qpos. Kinematic planning uses a separate MjData;\nall live motion comes from finite motor torque and floor contact.\n"""\n'+s
s=s.replace("'shift':1.3","'shift':2.4").replace("'center':1.3","'center':2.4")
s=s.replace("self.feet={s:self.data.xpos[b].copy() for s,b in self.foot_ids.items()}","yaw=self.yaw();c,s=math.cos(yaw),math.sin(yaw)\n  self.heading=np.array([[c,s,0],[-s,c,0],[0,0,1.]])\n  self.feet={side:self.heading@self.data.xpos[b] for side,b in self.foot_ids.items()}")
s=s.replace("self.com=self.data.subtree_com[self.trunk_id,:2].copy()","self.com=(self.heading@self.data.subtree_com[self.trunk_id])[:2].copy()")
s=s.replace("moving=abs(command[0])>.02","command=np.asarray(command,dtype=float)\n  if command.shape!=(3,) or not np.isfinite(command).all():raise ValueError('Expected three finite command values')\n  moving=abs(command[0])>.02")
s=s.replace("self.count+=1;self.next_side=self.support","self.count+=1;self.next_side=self.support\n     if moving:self.direction=1 if command[0]>=0 else -1")
s=s.replace("self.mode='walk_'+self.stage","self.mode='walk_'+self.stage if self.stage!='idle' else 'stand'")
s=s.replace("self.commanded+=np.clip(target-self.commanded", "target=np.clip(target,self.model.jnt_range[self.ids,0],self.model.jnt_range[self.ids,1])\n  self.commanded+=np.clip(target-self.commanded")
p.write_text(s,encoding='utf-8')
p=P/'verify_walking.py';s=p.read_text(encoding='utf-8-sig')
s=s.replace("report={'name':name", "stance_slips=[]\n for side in ['l','r']:\n  start=None;peak=0.;contact_time=0.\n  for r in rows:\n   pos=np.array(r['feet'][side])[:2]\n   if r['loads'][side]>.3:\n    if start is None:start=pos\n    peak=max(peak,float(np.linalg.norm(pos-start)));contact_time+=.05\n   elif start is not None:\n    if contact_time>.3:stance_slips.append(peak)\n    start=None;peak=0.;contact_time=0.\n  if start is not None and contact_time>.3:stance_slips.append(peak)\n report={'max_whole_stance_slip_m':max(stance_slips,default=0.),'median_whole_stance_slip_m':float(np.median(stance_slips)) if stance_slips else 0.,'name':name")
s=s.replace("'stance_slip':max(x['peak_support_slip'] for x in steps)<.006", "'single_support_slip':max(x['peak_support_slip'] for x in steps)<.003,'whole_stance_slip':report['max_whole_stance_slip_m']<.008")
p.write_text(s,encoding='utf-8')
