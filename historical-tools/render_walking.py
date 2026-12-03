"""Render a 1x video and three poses from the recorded, validated physical trajectory."""
from pathlib import Path
import json,subprocess
import numpy as np
import mujoco,imageio_ffmpeg
from PIL import Image,ImageDraw,ImageFont
from runtime import WalkingSimulation,P
s=WalkingSimulation();rows=json.loads((P/'artifacts/forward_poses.json').read_text(encoding='utf-8'))
W,H=960,800
renderer=mujoco.Renderer(s.model,height=H,width=W)
option=mujoco.MjvOption();option.geomgroup[3]=0;option.sitegroup[:]=0
cam=mujoco.MjvCamera();cam.type=mujoco.mjtCamera.mjCAMERA_FREE;cam.distance=.68;cam.azimuth=125;cam.elevation=-12
font=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',23);small=ImageFont.truetype('C:/Windows/Fonts/msyh.ttc',17)
def render(row):
 s.data.qpos[:]=row['qpos'];mujoco.mj_forward(s.model,s.data)
 cam.lookat[:]=[s.data.qpos[0],s.data.qpos[1]*.25,.145]
 renderer.update_scene(s.data,camera=cam,scene_option=option)
 return Image.fromarray(renderer.render().copy())
video=P/'artifacts/walking_physics.mp4'
cmd=[imageio_ffmpeg.get_ffmpeg_exe(),'-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r','25','-i','-','-an','-c:v','libx264','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(video)]
video_frames=0
with (P/'artifacts/video_encode.log').open('wb') as log:
 process=subprocess.Popen(cmd,stdin=subprocess.PIPE,stderr=log)
 try:
  for i,row in enumerate(rows):
   if row['t']>15.5:break
   im=render(row);draw=ImageDraw.Draw(im)
   draw.rectangle([0,0,W,78],fill=(24,31,42));draw.text((22,12),'弯腿机器人 · 行走结构改版',font=font,fill=(237,231,249))
   stage={'lower':'降低重心','shift':'转移重心','swing':'抬脚迈步','land':'落脚','center':'重心居中','idle':'站立'}[row['stage']]
   draw.text((22,47),f'真实物理仿真记录 · 原速回放 · {stage} · {row["t"]-2:.1f} s',font=small,fill=(184,193,209))
   process.stdin.write(np.asarray(im).tobytes());video_frames+=1
  process.stdin.close();code=process.wait()
  if code:raise RuntimeError(f'ffmpeg exit {code}')
 finally:
  if process.poll() is None:process.terminate();process.wait()
# Use phases in the same physical run, never arranged foot poses.
shots=[(2.01,'双脚站立'),(6.17,'右脚支撑 · 左脚离地'),(10.37,'左脚支撑 · 右脚离地')]
canvas=Image.new('RGB',(W*3,H+86),(24,31,42));draw=ImageDraw.Draw(canvas)
for i,(t,label) in enumerate(shots):
 row=min(rows,key=lambda r:abs(r['t']-t));canvas.paste(render(row),(i*W,0));draw.text((i*W+30,H+20),label,font=font,fill=(237,231,249))
canvas.resize((1920,591),Image.Resampling.LANCZOS).save(P/'artifacts/walking_sequence.png')
renderer.close();print('VIDEO',video,'frames',video_frames,flush=True)
