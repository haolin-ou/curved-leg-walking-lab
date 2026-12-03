from pathlib import Path
import verify_walking as v
ns={'__file__':str(Path(__file__).with_name('runtime.py'))}
s=Path(ns['__file__']).read_text(encoding='utf-8-sig').replace("'shift':1.3","'shift':2.4").replace("'center':1.3","'center':2.4")
exec(compile(s,ns['__file__'],'exec'),ns)
v.WalkingSimulation=ns['WalkingSimulation']
v.trial('slow',32,(.25,0,0))
