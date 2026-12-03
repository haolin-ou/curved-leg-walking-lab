"""Build a free-base MuJoCo model from the actual exported Blender hinge frames."""
from pathlib import Path
import json,math,hashlib,xml.etree.ElementTree as ET
import numpy as np
import trimesh,mujoco
HERE=Path(__file__).resolve().parent;OUT=HERE/'model'
src=json.loads((OUT/'blender_export.json').read_text(encoding='utf-8'))
def srgb(v):return 12.92*v if v<=.0031308 else 1.055*v**(1/2.4)-.055
def vec(v):return ' '.join(f'{float(x):.10g}' for x in v)
def add(p,tag,**kw):return ET.SubElement(p,tag,{k:str(v) for k,v in kw.items()})
m=ET.Element('mujoco',model='Blender curved robot')
add(m,'compiler',angle='radian',meshdir='assets',inertiafromgeom='false',autolimits='true',boundmass='0.000001',boundinertia='0.000000001')
add(m,'option',timestep='.001',gravity='0 0 -9.81',integrator='implicitfast',solver='Newton',iterations='80',tolerance='1e-9',cone='elliptic')
add(m,'size',memory='64M')
vis=add(m,'visual');add(vis,'global',offwidth='1600',offheight='1100');add(vis,'headlight',diffuse='.75 .75 .75',ambient='.35 .35 .35',specular='.2 .2 .2')
add(vis,'map',znear='.005',zfar='20');add(vis,'quality',shadowsize='2048')
default=add(m,'default')
add(default,'joint',axis='0 1 0',damping='.008',armature='.00002',frictionloss='.003')
add(default,'geom',solref='.012 1',solimp='.95 .99 .001',margin='.00015',condim='4',friction='.9 .005 .0001')
asset=add(m,'asset')
add(asset,'texture',type='skybox',builtin='gradient',rgb1='.25 .30 .38',rgb2='.08 .11 .16',width='512',height='3072')
add(asset,'texture',name='grid',type='2d',builtin='checker',rgb1='.22 .24 .26',rgb2='.29 .31 .34',width='512',height='512')
add(asset,'material',name='floor_mat',texture='grid',texrepeat='12 12',reflectance='.03')
for mat in src['materials']:
 add(asset,'material',name=mat['name'],rgba=vec([srgb(c) for c in mat['rgba'][:3]]+[mat['rgba'][3]]),specular=str(.12+.5*mat['metallic']),shininess=str(1-mat['roughness']))
for i,mesh in enumerate(src['meshes']):
 mesh['asset']='visual_'+str(i)
 add(asset,'mesh',name=mesh['asset'],file=mesh['file'])
world=add(m,'worldbody')
add(world,'light',pos='.5 -.5 1.3',dir='-.3 .3 -1',diffuse='.65 .65 .65',castshadow='true')
add(world,'light',pos='-.5 .5 1',dir='.2 -.2 -1',diffuse='.3 .3 .3',castshadow='false')
add(world,'geom',name='floor',type='plane',size='3 3 .05',material='floor_mat',contype='1',conaffinity='2',group='0',density='0')
mass={'pelvis':.065,'hip_roll_l':.010,'hip_roll_r':.010,'ankle_roll_l':.055,'ankle_roll_r':.055,'torso_pitch':.200,'hip_l':.052,'hip_r':.052,'knee_l':.040,'knee_r':.040,
      'ankle_l':.030,'ankle_r':.030,'neck_fold':.042,'head_pitch':.180,'loop':.008}
limits={'torso_pitch':(-1,1.4),'neck_fold':(-1.7,2),'head_pitch':(-1.7,1.7),'loop':(-1.9,.2)}
bodies={};ranges={}
for b in src['bodies']:
 name=b['name'];parent=bodies[b['parent']] if b['parent'] else world
 body=add(parent,'body',name=name,pos=vec(b['pos']),quat=vec(b['quat']));bodies[name]=body
 if b['parent']:
  lim=(-.7,.7) if '_roll_' in name else limits.get(name,(-2.65,1.25) if name.startswith('knee') else (-1.6,1.6) if name.startswith('ankle') else (-1.7,1.7))
  ranges[name]=lim;add(body,'joint',name=name,type='hinge',axis=vec(b.get('axis',[0,1,0])),range=vec(lim))
 else:add(body,'freejoint',name='root')
 if name in src['body_bounds']:
  lo,hi=np.array(src['body_bounds'][name]);center=(lo+hi)/2;size=np.maximum(hi-lo,.008)
 else:center=np.zeros(3);size=np.array([.030,.085,.020])
 inertia=mass[name]/12*np.array([size[1]**2+size[2]**2,size[0]**2+size[2]**2,size[0]**2+size[1]**2])
 add(body,'inertial',pos=vec(center),mass=mass[name],diaginertia=vec(inertia))
for mesh in src['meshes']:
 add(bodies[mesh['body']],'geom',name=mesh['asset'],type='mesh',mesh=mesh['asset'],material=mesh['material'],
     group=mesh['group'],contype='0',conaffinity='0',density='0')
for i,col in enumerate(src['collisions']):
 cloud=np.array(col['vertices'])
 hull=trimesh.convex.convex_hull(cloud)
 name='collision_'+str(i)
 add(asset,'mesh',name=name,vertex=vec(hull.vertices.reshape(-1)),face=' '.join(map(str,hull.faces.reshape(-1))))
 add(bodies[col['body']],'geom',name=name,type='mesh',mesh=name,rgba='.15 .75 .45 .28',
     group='3',contype='2',conaffinity='3',density='0',friction=f"{col['friction']} .005 .0001")
# Four coplanar patches inside each existing flat rubber sole improve the
# contact manifold without changing the visible shape or adding a support.
scale=abs(next(b for b in src['bodies'] if b['name']=='knee_l')['pos'][2]/.055)
for side in ['l','r']:
 for x in [-.014,.032]:
  for y in [-.018,.018]:
   add(bodies['ankle_roll_'+side],'geom',name=f'sole_patch_{side}_{x}_{y}',
       type='box',pos=vec(np.array([x,y,-.0235])*scale),size=vec(np.array([.007,.006,.0015])*scale),
       group='3',rgba='.1 .7 .2 .3',contype='0',conaffinity='1',density='0',friction='1.1 .005 .0001')

contacts=add(m,'contact')
# These two torso/hip mount interfaces share the hidden pelvis carrier.
# Normal parent-child exclusions also remain MuJoCo's standard joint treatment.
for side in ['l','r']:add(contacts,'exclude',body1='torso_pitch',body2='hip_'+side)
for side in ['l','r']:
 for a,b in [('pelvis','hip_'+side),('knee_'+side,'ankle_roll_'+side),('torso_pitch','hip_roll_'+side)]:add(contacts,'exclude',body1=a,body2=b)
act=add(m,'actuator')
for name,lim in ranges.items():
 if name=='loop':kp,kv,force=.25,.006,.035
 elif name=='head_pitch':kp,kv,force=9,.12,.45
 elif name=='neck_fold':kp,kv,force=14,.2,.75
 elif name=='torso_pitch':kp,kv,force=20,.3,.96
 elif '_roll_' in name:kp,kv,force=28,.4,.96
 else:kp,kv,force=22,.3,.96
 add(act,'position',name=name,joint=name,kp=kp,kv=kv,ctrllimited='true',ctrlrange=vec(lim),
     forcelimited='true',forcerange=vec((-force,force)))
ET.indent(m)
path=OUT/'scene.xml';ET.ElementTree(m).write(path,encoding='utf-8',xml_declaration=True)
model=mujoco.MjModel.from_xml_string(path.read_text(encoding='utf-8'),assets={'assets/'+p.name:p.read_bytes() for p in (OUT/'assets').glob('*.obj')});data=mujoco.MjData(model);mujoco.mj_forward(model,data)
report={'model':str(path),'model_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
 'source_blend_sha256':src['source_sha256'],'nbody':model.nbody,'nq':model.nq,'nv':model.nv,'nu':model.nu,'ngeom':model.ngeom,
 'mass_kg':float(model.body_mass.sum()),'body_mass_assumptions_kg':mass,'mass_method':'749 g original budget + four 30 g gimbal assemblies; geometry box inertias; not measured hardware',
 'controller':'bounded MuJoCo position servos, not original 14-action ONNX/BAM',
 'free_root':True,'self_collision':True,'mount_interface_exclusions':[c.get('body1')+' / '+c.get('body2') for c in contacts],
 'parent_child_clearance':'standard MuJoCo exclusions; not a manufacturing clearance audit',
 'collision_method':'short convex strips on actual curved plates, convex outer covers and feet',
 'visual_meshes':len(src['meshes']),'blender_parts':len(src['parts']),'collision_pieces':len(src['collisions'])}
(OUT/'model_info.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))


