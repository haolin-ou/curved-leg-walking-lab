from runtime import *
s=WalkingSimulation()
for _ in range(200):s.step()
for i in range(330):s.step((.25,0,0))
print('desired feet',s.feet)
print('plan feet',{k:s.plan.xpos[v] for k,v in s.foot_ids.items()})
print('qerr',dict(zip(s.names,np.round(s.data.qpos[s.qadr]-s.plan.qpos[s.qadr],4))))
print('plan/actual R',s.plan.xmat[1],s.data.xmat[1])
print('ranges',s.model.jnt_range[s.ids]);print('torques',dict(zip(s.names,np.round(s.data.actuator_force,4))))
print('contacts')
for i,c in enumerate(s.data.contact):
 f=np.zeros(6);mujoco.mj_contactForce(s.model,s.data,i,f)
 if f[0]>.1:print(s.model.body(s.model.geom_bodyid[c.geom1]).name,s.model.body(s.model.geom_bodyid[c.geom2]).name,round(c.dist*1000,2),np.round(f[:3],3))
