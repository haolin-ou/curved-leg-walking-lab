"""Add actual orthogonal hip/ankle gimbals to the approved curved-leg Blender model."""
from pathlib import Path
import sys,bpy,json,math
from mathutils import Vector
P=Path(__file__).resolve().parent
sys.path.insert(0,str(P.parent/'blender_concept'))
from geometry import empty,cube,cyl,torus,bounds
SRC=P.parent/'blender_concept/output/curved_robot.blend'
bpy.ops.wm.open_mainfile(filepath=str(SRC))
scene=bpy.data.scenes['01 - Articulated Robot'];bpy.context.window.scene=scene;scene.frame_set(1)
for sc in list(bpy.data.scenes):
 if sc!=scene:bpy.data.scenes.remove(sc)
root=bpy.data.objects['A_ROOT']
for o in [root]+list(root.children_recursive):o.animation_data_clear()
black=bpy.data.materials['Structure - graphite'];purple=bpy.data.materials['Panels - soft lavender'];silver=bpy.data.materials['Fasteners - titanium'];ivory=bpy.data.materials['Shell - warm porcelain']
for side,sign in [('L',1),('R',-1)]:
 hip=bpy.data.objects['A_J_HIP_'+side]
 hr=empty('A_J_HIP_ROLL_'+side,hip.location.copy(),root);hr['axis']='Local X; lateral weight transfer';hr['range_deg']='-40 to 40'
 hip.parent=hr;hip.location=(0,0,0)
 # Motor stays on pelvis. Its forward offset avoids the existing pitch motor.
 cyl('A_'+side+' hip roll motor case',(.029,sign*.050,0),.0125,.020,black,root,(1,0,0))
 cyl('A_'+side+' hip roll lavender endcap',(.0395,sign*.050,0),.0115,.002,purple,root,(1,0,0))
 cyl('A_'+side+' hip roll shaft',(.012,sign*.050,0),.004,.017,silver,root,(1,0,0))
 for x in [-.019,.018]:
  torus('A_'+side+' hip roll bearing',(x,0,0),.008,.002,silver,hr,(1,0,0))
  cube('A_'+side+' hip roll cradle',(x,0,-.004),(.005,.037,.028),black,hr,.003)
 cube('A_'+side+' hip roll cradle bridge',(0,0,-.018),(.039,.034,.005),black,hr,.001)
 ankle=bpy.data.objects['A_J_ANKLE_'+side];old=list(ankle.children)
 ar=empty('A_J_ANKLE_ROLL_'+side,(0,0,0),ankle);ar['axis']='Local X; keep round sole level';ar['range_deg']='-40 to 40'
 for o in old:o.parent=ar
 cyl('A_'+side+' ankle roll motor case',(.024,0,0),.008,.019,black,ankle,(1,0,0))
 cyl('A_'+side+' ankle roll lavender endcap',(.034,0,0),.0075,.0015,purple,ankle,(1,0,0))
 for x in [-.014,.013]:
  torus('A_'+side+' ankle roll bearing',(x,0,0),.0055,.0015,silver,ar,(1,0,0))
  cube('A_'+side+' ankle roll cradle',(x,0,-.005),(.004,.022,.014),black,ar,.0015)
 # Annotate every real joint so the export cannot silently assume parallel axes.
for o in root.children_recursive:
 if '_J_' in o.name:o['joint_axis']=[1,0,0] if '_ROLL_' in o.name else [0,1,0]
root['purpose']='Walking revision: real articulated gimbals; MuJoCo validates dynamics separately'
root['physics_verified']=False
scene.frame_start=1;scene.frame_end=1
for marker in list(scene.timeline_markers):scene.timeline_markers.remove(marker)
notes=bpy.data.texts.new('WALKING REVISION - mechanical changes')
notes.write('Four added lateral axes: hip roll and ankle roll on each leg.\nEach leg: hip roll -> hip pitch -> knee pitch -> ankle pitch -> ankle roll.\nCurved upper/lower plates, axis distances, round soles and body scale preserved.\nForward-offset motor housings and bearing cradles represent a packaging proposal, not hardware CAD.\nFour added motor assemblies budgeted at 30 g each; motor torque limit 0.96 Nm is an assumption.\nMotion preview, when loaded, comes from free-root MuJoCo contacts and motor torques.\n')
scene.render.resolution_x=1500;scene.render.resolution_y=1400
scene.render.filepath=str(P/'artifacts/walking_structure.png')
bpy.context.view_layer.update()
bpy.ops.wm.save_as_mainfile(filepath=str(P/'walking_robot.blend'))
bpy.ops.render.render(write_still=True)
print('WALKING_BLENDER_SAVED',len([o for o in root.children_recursive if '_J_' in o.name]))
