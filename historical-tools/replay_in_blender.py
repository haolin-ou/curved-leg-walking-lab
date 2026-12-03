"""Round-trip verified MuJoCo gait back into editable Blender joint animation."""
import bpy,json,sys
from pathlib import Path
from mathutils import Vector,Quaternion
P=Path(__file__).resolve().parent
bpy.ops.wm.open_mainfile(filepath=str(P/'walking_robot.blend'))
scene=bpy.data.scenes['01 - Articulated Robot'];bpy.context.window.scene=scene
rows=json.loads((P/'artifacts/forward_poses.json').read_text(encoding='utf-8'))
meta=json.loads((P/'artifacts/replay_joint_map.json').read_text(encoding='utf-8'))
root=bpy.data.objects['A_ROOT'];root.rotation_mode='QUATERNION';camera=scene.camera
scene.render.fps=25
for frame,row in enumerate(rows,1):
 if row['t']>15.5:break
 q=row['qpos'];root.location=q[:3];root.rotation_quaternion=q[3:7]
 root.keyframe_insert('location',frame=frame);root.keyframe_insert('rotation_quaternion',frame=frame)
 for name,adr in meta['qpos_addresses'].items():
  ob=bpy.data.objects['A_J_'+name.upper()];ob.rotation_euler=(q[adr],0,0) if '_roll_' in name else (0,q[adr],0)
  ob.keyframe_insert('rotation_euler',frame=frame)
 camera.location=(q[0]+.52,-.68,.36);camera.rotation_euler=(Vector((q[0],0,.148))-camera.location).to_track_quat('-Z','Y').to_euler()
 camera.keyframe_insert('location',frame=frame);camera.keyframe_insert('rotation_euler',frame=frame)
 scene.frame_end=frame
for ob in [root,camera]+list(root.children_recursive):
 if ob.animation_data and ob.animation_data.action:
  for fc in ob.animation_data.action.fcurves:
   for k in fc.keyframe_points:k.interpolation='LINEAR'
scene.frame_start=1;scene.frame_set(1)
notes=bpy.data.texts.new('PHYSICS REPLAY - not a hand-authored walk')
notes.write('This animation replays the MuJoCo forward-test qpos log at 25 fps.\nLive simulation uses a free root, gravity, self collision and limited joint torques.\nThe Blender animation itself is a preview, not a physics solver.\nPress Space to play; open walking_robot.blend for the neutral editable structure.\n')
# Round-trip positions checked against MuJoCo reference points at actual samples.
err=0
for sample in meta['samples']:
 scene.frame_set(sample['frame']);bpy.context.view_layer.update()
 for name,point in sample['positions'].items():
  ob=root if name=='pelvis' else bpy.data.objects['A_J_'+name.upper()]
  err=max(err,(ob.matrix_world.translation-Vector(point)).length)
assert err<3e-6,err
scene.frame_set(1)
bpy.ops.wm.save_as_mainfile(filepath=str(P/'walking_physics_replay.blend'))
(P/'artifacts/replay_verification.json').write_text(json.dumps({'frames':scene.frame_end,'fps':25,'max_joint_position_error_m':err}),encoding='utf-8')
print('REPLAY_VERIFIED',scene.frame_end,err)
