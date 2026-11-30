"""Interactive entry for the actual Blender walking revision."""
import argparse,traceback
from pathlib import Path
from runtime import WalkingSimulation
from viewer import run
P=Path(__file__).resolve().parent
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--frames',type=int);p.add_argument('--screenshot',type=Path);p.add_argument('--demo',action='store_true');args=p.parse_args()
 try:
  sim=WalkingSimulation()
  for _ in range(200):sim.step()
  run(sim,max_frames=args.frames,screenshot=args.screenshot,auto_walk=args.demo)
 except Exception:
  (P/'artifacts/last-error.txt').write_text(traceback.format_exc(),encoding='utf-8');raise
