"""Open the actual Blender robot in the existing MuJoCo interaction style."""
import argparse,traceback
from pathlib import Path
from runtime import CurvedSimulation
from viewer import run
HERE=Path(__file__).resolve().parent
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--frames',type=int);p.add_argument('--screenshot',type=Path);args=p.parse_args()
 try:
  sim=CurvedSimulation()
  for _ in range(100):sim.step()
  run(sim,max_frames=args.frames,screenshot=args.screenshot)
 except Exception:
  (HERE/'artifacts/last-error.txt').write_text(traceback.format_exc(),encoding='utf-8')
  raise

