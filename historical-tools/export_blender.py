"""Export exact evaluated Blender parts in the local frames of their real hinges."""
import bpy,json,math,hashlib,re
from pathlib import Path
from mathutils import Vector
HERE=Path(__file__).resolve().parent
SRC=HERE/'walking_robot.blend'
OUT=HERE/'model';ASSET=OUT/'assets'
bpy.ops.wm.open_mainfile(filepath=str(SRC))
sc=bpy.data.scenes['01 - Articulated Robot'];bpy.context.window.scene=sc;sc.frame_set(1)
root=bpy.data.objects['A_ROOT'];items=[root]+list(root.children_recursive)
joints=[o for o in items if o==root or '_J_' in o.name]
def name(o):return 'pelvis' if o==root else o.name.split('_J_')[1].lower()
def parent_joint(o):
 p=o.parent
 while p and p not in joints:p=p.parent
 return p
def closest_joint(o):
 while o not in joints:o=o.parent
 return o
def frame(o):return o.matrix_world.translation.copy(),o.matrix_world.to_quaternion().normalized()
bpy.context.view_layer.update();deps=bpy.context.evaluated_depsgraph_get()
bodies=[]
for o in joints:
 p,R=frame(o);parent=parent_joint(o)
 if parent:
  pp,pr=frame(parent);lp=pr.inverted()@(p-pp);lq=pr.inverted()@R
 else:lp=p;lq=R
 bodies.append({'name':name(o),'parent':name(parent) if parent else None,'pos':list(lp),'quat':list(lq),'blender_object':o.name,'axis':list(o.get('joint_axis',[0,1,0]))})
groups={};collisions=[];parts=[]
materials={};bounds={}
def local_points(ob,coords):
 j=closest_joint(ob);p,q=frame(j);inv=q.inverted()
 return [tuple(inv@(ob.matrix_world@Vector(v)-p)) for v in coords]
for ob in items:
 if ob.type not in {'MESH','CURVE'}:continue
 body=name(closest_joint(ob));ev=ob.evaluated_get(deps);m=ev.to_mesh();m.calc_loop_triangles()
 vs=local_points(ob,[v.co for v in m.vertices])
 mat=ob.data.materials[0]
 if mat.name not in materials:
  idx=len(materials);node=mat.node_tree.nodes.get('Principled BSDF')
  materials[mat.name]={'name':'material_'+str(idx),'rgba':list(mat.diffuse_color),
   'roughness':float(node.inputs['Roughness'].default_value),'metallic':float(node.inputs['Metallic'].default_value)}
 mn=materials[mat.name]['name']
 shell=any(x in ob.name for x in ['HEAD ivory','HEAD lavender','HEAD side gasket','TORSO ivory','TORSO lavender','Dorsal seam'])
 key=(body,mn,1 if shell else 2)
 g=groups.setdefault(key,{'v':[],'n':[],'f':[],'objects':[]});vo=len(g['v']);no=len(g['n'])
 g['v'].extend(vs);g['objects'].append(ob.name)
 q=frame(closest_joint(ob))[1].inverted()
 normalmat=ob.matrix_world.to_3x3().inverted().transposed()
 for n in m.corner_normals:g['n'].append(tuple((q@(normalmat@n.vector)).normalized()))
 for t in m.loop_triangles:g['f'].append([(vo+v+1,no+l+1) for v,l in zip(t.vertices,t.loops)])
 bounds.setdefault(body,[]).extend(vs)
 parts.append({'name':ob.name,'body':body,'vertices':len(vs),'material':mn})
 # Preserve the open C shape with short convex strips from the actual authored plate.
 ribbon=any(x in ob.name for x in ['UPPER ','LOWER ','Neck yoke'])
 if ribbon:
  base=ob.data;n=len(base.vertices)//2
  if n!=80:raise ValueError(('unexpected link topology',ob.name,n))
  inds=[]
  for start in range(0,32,4):
   ids=list(range(start,start+5))+[72-i for i in range(start,start+5)]
   inds.append(ids+[i+n for i in ids])
  for ids in [list(range(32,41)),list(range(72,80))+[0]]:inds.append(ids+[i+n for i in ids])
  for k,ids in enumerate(inds):
   collisions.append({'body':body,'source':ob.name,'kind':'curved_plate_segment',
    'vertices':local_points(ob,[base.vertices[i].co for i in ids]),'friction':.7})
 elif any(x in ob.name for x in ['HEAD ivory shell','TORSO ivory shell','FOOT rubber','FOOT bumper','FOOT shell','ankle saddle','motor drum','motor case','roll cradle','Mouth coral','Jaw crossbar','Loop socket']):
  collisions.append({'body':body,'source':ob.name,'kind':'convex_part','vertices':vs,'friction':1.1 if 'FOOT rubber' in ob.name else .65})
 ev.to_mesh_clear()
meshes=[]
for (body,mat,group),g in groups.items():
 filename=f'{body}_{mat}_{group}.obj';p=ASSET/filename
 with p.open('w',encoding='ascii') as f:
  f.write('# Evaluated Blender geometry in hinge-local metres\n')
  for v in g['v']:f.write('v '+' '.join(f'{x:.9g}' for x in v)+'\n')
  for v in g['n']:f.write('vn '+' '.join(f'{x:.7g}' for x in v)+'\n')
  for face in g['f']:f.write('f '+' '.join(f'{v}//{n}' for v,n in face)+'\n')
 meshes.append({'body':body,'material':mat,'group':group,'file':filename,'source_objects':g['objects'],'vertices':len(g['v'])})
body_bounds={k:[[min(p[i] for p in v) for i in range(3)],[max(p[i] for p in v) for i in range(3)]] for k,v in bounds.items()}
poses=[]
for fr in [1]:
 sc.frame_set(fr);bpy.context.view_layer.update()
 p,q=frame(root)
 poses.append({'frame':fr,'root_position':list(p),'root_quaternion':list(q),
 'joint_angles':{name(o):float(o.rotation_euler.x if '_ROLL_' in o.name else o.rotation_euler.y) for o in joints if o!=root},
 'joint_world_positions':{name(o):list(o.matrix_world.translation) for o in joints}})
report={'source_blend':str(SRC),'source_sha256':hashlib.sha256(SRC.read_bytes()).hexdigest(),
 'blender_version':bpy.app.version_string,'bodies':bodies,'meshes':meshes,'materials':list(materials.values()),
 'parts':parts,'body_bounds':body_bounds,'collisions':collisions,'poses':poses}
(OUT/'blender_export.json').write_text(json.dumps(report,ensure_ascii=False,separators=(',',':')),encoding='utf-8')
print('EXPORTED',len(parts),'parts',len(meshes),'visual meshes',len(collisions),'collision pieces')

