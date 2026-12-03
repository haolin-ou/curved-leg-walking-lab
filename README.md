# Curved-leg Walking Lab

A free-base MuJoCo walking prototype: diagnosing a rank-deficient leg mechanism, adding lateral hip/ankle joints, and checking actual alternating foot support. Developed with AI assistance from a local Blender concept model; this is a simulation experiment, not a physical robot or a trained policy.

![Standing and alternating support](evidence/historical/walking_sequence.png)

[Original recorded simulation video](evidence/historical/walking_physics.mp4)

![Excerpt of the historical simulation recording](media/walking-preview.gif)

## Mechanical and control changes

The earlier three-parallel-axis leg had only two independent foot-position directions. The recorded baseline Jacobian has rank 2 and approximately 2.5–2.7 mm of vertical foot motion; this was not accepted as normal walking. Each revised leg uses hip roll → hip pitch → knee pitch → ankle pitch → ankle roll. Four added joints increase the whole model from 10 to 14 actuators.

The controller shifts the centre of mass, lifts a foot, advances it, places it down and alternates support. Stopping includes a closing step. The free root retains gravity and contact dynamics; IK uses a separate planning state, and live stepping applies bounded joint torques. No ONNX policy, reinforcement learning, root locking or hidden external support is used.

Mass is an **assumed 0.869 kg** (previous 0.749 kg budget plus four assumed 30 g assemblies), not a weighing result. Torque limit is 0.96 Nm. Collision exclusions and approximate inertias are model assumptions, not manufacturing or hardware safety validation.

## Reproduce the supported simulation

Tested with Windows x64 and Python 3.11.15. From this repository root:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -B test_structure.py
.\.venv\Scripts\python.exe -B verify_walking.py
.\.venv\Scripts\python.exe -B verify_restart.py
```

The checked-in scene and OBJ meshes are sufficient for these tests; Blender and the missing `D:/Microduck` environment are not required. `verify_walking.py` writes JSON reports to `artifacts/`; inspect each scenario's `passed` field, since its process exit code alone does not assert success. Historical reports are preserved separately in `evidence/historical/`.

Optional interactive viewer (needs an available OpenGL display):

```powershell
.\.venv\Scripts\python.exe run.py --demo
```

The viewer has not been revalidated as part of this publication. W/S request forward/backward, Space stops after closing the current step, G toggles automatic walking, R resets and P pauses. No turning controller is provided.

## Evidence and limitations

Historical forward trial: 45 s command plus 13 s settling, 12 steps, approximately 0.2956 m forward. Backward: 32 s plus 13 s settling, 9 steps, approximately 0.2345 m backward. Foot clearance minima were about 10.47 / 9.98 mm and maximum stance slip about 5.26 / 6.52 mm. These are flat-ground simulation measurements, including the stop phase. See `evidence/current/` for this release's fresh results once present and `docs/VALIDATION.md` for the exact checks run.

The original workspace also contains a memory-allocation launch error and failed early structure behaviour; these are documented in `docs/PROVENANCE.md`. No physical build, load calibration, terrain adaptation, turning, rolling, long-run robustness, or independent reproduction on another OS is claimed.

## Provenance

`runtime.py`, original test scripts, scene geometry and existing media come from the local `walking_robot` project. `SOURCE_MANIFEST.json` retains their hashes and records the removal of a private absolute source path. The scene/controller hashes match the historical walking report. Existing evidence was not re-rendered to suggest a new hardware result.

This is separate from [Microduck Gait Lab](https://github.com/haolin-ou/microduck-gait-lab). Its custom joint controller does not deploy Microduck ONNX/BAM. The visual starting point was a user-provided cream/lavender robot concept image; the author of that reference has not been established. The reference image itself is not redistributed, and this project does not claim invention or exclusive ownership of that appearance. See `docs/PROVENANCE.md` for scope and third-party attribution.

## Recovered Blender source and historical replay

`models/blender/walking_robot.blend` and `walking_physics_replay.blend` were recovered from the original archive. Both reopened in Blender 4.5.4 LTS after making render paths relative and using native compression. Each retains 444 objects; the replay retains 16 actions. The scene text identifies it as a historical physics replay; this recovery is not a new dynamics run. Existing simulation validation elsewhere in this repository remains separately documented. Source and published hashes are in `models/blender/provenance.json`. No packed reference images or linked external libraries were found.
