from pathlib import Path
import json,xml.etree.ElementTree as E
P=Path(__file__).resolve().parent
p=P/'build_model.py';s=p.read_text(encoding='utf-8-sig').replace("'mount_interface_exclusions':['torso_pitch / hip_l','torso_pitch / hip_r']","'mount_interface_exclusions':[c.get('body1')+' / '+c.get('body2') for c in contacts]")
p.write_text(s,encoding='utf-8')
p=P/'model/model_info.json';r=json.loads(p.read_text(encoding='utf-8'));r['mount_interface_exclusions']=[c.get('body1')+' / '+c.get('body2') for c in E.parse(P/'model/scene.xml').findall('contact/exclude')];p.write_text(json.dumps(r,indent=2),encoding='utf-8')
p=P/'render_walking.py';s=p.read_text(encoding='utf-8-sig').replace("with (P/'artifacts/video_encode.log')", "video_frames=0\nwith (P/'artifacts/video_encode.log')").replace("process.stdin.write(np.asarray(im).tobytes())","process.stdin.write(np.asarray(im).tobytes());video_frames+=1").replace("'frames',i,flush=True","'frames',video_frames,flush=True");p.write_text(s,encoding='utf-8')
