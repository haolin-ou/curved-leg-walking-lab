from pathlib import Path
import xml.etree.ElementTree as E
P=Path(__file__).resolve().parent
root=E.parse(P.parent/'curved_sim/model/scene.xml').getroot()
root.set('model','Curved robot - walking revision')
def el(p,t,**kw):return E.SubElement(p,t,{k:str(v) for k,v in kw.items()})
pelvis=root.find(".//body[@name='pelvis']")
act=root.find('actuator')
for side in ['l','r']:
 hip=pelvis.find("body[@name='hip_"+side+"']")
 roll=el(pelvis,'body',name='hip_roll_'+side,pos=hip.get('pos'))
 pelvis.remove(hip);roll.append(hip);hip.set('pos','0 0 0')
 el(roll,'joint',name='hip_roll_'+side,axis='1 0 0',range='-.7 .7')
 el(roll,'inertial',pos='0 0 0',mass='.030',diaginertia='0.000004 0.000004 0.000004')
 ankle=root.find(".//body[@name='ankle_"+side+"']")
 foot=el(ankle,'body',name='ankle_roll_'+side,pos='0 0 0')
 el(foot,'joint',name='ankle_roll_'+side,axis='1 0 0',range='-.7 .7')
 for child in list(ankle):
  if child.tag in ['geom','inertial']:ankle.remove(child);foot.append(child)
 el(ankle,'inertial',pos='0 0 0',mass='.030',diaginertia='0.000004 0.000004 0.000004')
 for n in ['hip_roll_'+side,'ankle_roll_'+side]:
  el(act,'position',name=n,joint=n,kp='28',kv='.4',ctrllimited='true',ctrlrange='-.7 .7',forcelimited='true',forcerange='-.96 .96')
 # Interfaces previously parent/child become grandparent due to the gimbal.
 for a,b in [('pelvis','hip_'+side),('knee_'+side,'ankle_roll_'+side),('torso_pitch','hip_roll_'+side)]:
  el(root.find('contact'),'exclude',body1=a,body2=b)
E.indent(root);E.ElementTree(root).write(P/'model/scene.xml',encoding='utf-8',xml_declaration=True)
