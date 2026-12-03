"""Real MuJoCo renders of the imported robot, including a stepped crouch."""
from pathlib import Path
import numpy as np
import mujoco
from PIL import Image
from runtime import CurvedSimulation
OUT=Path(__file__).resolve().parent/'artifacts'
s=CurvedSimulation()
option=mujoco.MjvOption();option.geomgroup[3]=0
camera=mujoco.MjvCamera();camera.type=mujoco.mjtCamera.mjCAMERA_FREE
camera.distance=.61;camera.azimuth=125;camera.elevation=-14
renderer=mujoco.Renderer(s.model,1000,1200)
try:
 for name in ['standing','crouch','fold']:
  s.reset()
  for _ in range(100):s.step()
  if name=='crouch':s.crouch()
  elif name=='fold':s.toggle_fold()
  if name!='standing':
   for _ in range(250):s.step()
  camera.lookat[:]=[s.data.qpos[0],s.data.qpos[1],.155 if name=='standing' else .10]
  renderer.update_scene(s.data,camera,option)
  Image.fromarray(renderer.render()).save(OUT/('simulation_'+name+'.png'))
finally:renderer.close()
print('MUJOCO_RENDERS_SAVED')


