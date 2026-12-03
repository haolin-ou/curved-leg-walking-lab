from pathlib import Path
P=Path(__file__).resolve().parent
s=(P.parent/'curved_sim/viewer.py').read_text(encoding='utf-8-sig')
s=s.replace('def run(sim,max_frames=None,screenshot=None):','def run(sim,max_frames=None,screenshot=None,auto_walk=False):')
s=s.replace('Blender Curved Robot - MuJoCo','Curved Robot - Walking Structure V2')
s=s.replace("state={'paused':False", "state={'auto_walk':auto_walk,'paused':False")
s=s.replace("elif key==glfw.KEY_T:sim.trigger_roll()\n                elif key==glfw.KEY_F:sim.toggle_fold()\n                elif key==glfw.KEY_B:sim.crouch()", "elif key==glfw.KEY_G:state['auto_walk']=not state['auto_walk']\n                elif key==glfw.KEY_SPACE:state['auto_walk']=False")
s=s.replace("state['error']='';state['paused']=False", "state['error']='';state['paused']=False;state['auto_walk']=False")
s=s.replace("command[2]=.7*(int(down(glfw.KEY_A) or down(glfw.KEY_LEFT))-int(down(glfw.KEY_D) or down(glfw.KEY_RIGHT)))", "if state['auto_walk'] and command[0]==0:command[0]=.25")
s=s.replace("title=f'BLENDER CURVED ROBOT / PHYSICS\\n{status}\\nEst. mass {sim.model.body_mass.sum()*1000:.0f} g | 10 hinges / Blender geometry | Time {sim.data.time:.1f} s'", "title=f'CURVED ROBOT / WALKING STRUCTURE V2\\n{status} | Steps {sim.count}\\nEst. mass {sim.model.body_mass.sum()*1000:.0f} g | 5 axes per leg | Time {sim.data.time:.1f} s'" )
s=s.replace("helptext='W / S: gait trial | A / D: steering trial | Space: stop\\nF: fold / unfold | B: crouch | T: roll trial | R: reset\\nC: shell on/off | P: pause | X: collisions | Home: view\\nMouse drag: orbit | Scroll: zoom | Esc: exit\\nActual Blender parts and hinge positions | estimated masses\\nStanding + short gait tested | Full roll NOT PASSED'", "helptext='W / S: forward / backward | G: automatic walking\\nSpace: finish step, bring feet together and stand | R: reset\\nC: shell on/off | P: pause | X: collisions | Home: view\\nMouse drag: orbit | Scroll: zoom | Esc: exit\\nHip roll + ankle roll: shift weight, lift, swing, land\\nSlow level-ground gait | Turning / rolling not validated'" )
(P/'viewer.py').write_text(s,encoding='utf-8')
