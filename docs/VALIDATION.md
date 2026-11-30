# Fresh validation — 2026-11-30

Environment: Windows x64, CPython 3.11.15, MuJoCo 3.10.0, NumPy 2.3.5. Full resolved package versions are in `requirements-lock.txt`. Validation ran in an isolated environment against this release copy, without modifying the original project.

Commands and observed results:

| Check | Result |
|---|---|
| `python -B test_structure.py` | 4 tests passed: rank-3 foot translation, exported frame/axis alignment, level-foot lateral transfer, free fall/no hidden support/bounded forces |
| `python -B verify_walking.py` | Standing, forward and backward scenarios all have `passed: true` |
| `python -B verify_restart.py` | Forward-stop-backward sequence: both legs of the sequence passed |

Fresh forward measurement: 12 steps, X displacement 0.2955575448 m. Backward: 9 steps, X displacement -0.2345236351 m. Sequence-restart displacement: +0.1192747266 m then -0.1273166862 m. The reports include stopped-state checks, actual contact loads, clearance, slip and torque bounds. These are simulated distances, not hardware tests. Fresh values match the stored historical reports on this machine.

Fresh summary JSON is in `evidence/current/`; original reports remain in `evidence/historical/`. Both model and controller hashes match the historical report. Numerical geometry is unchanged; only the `source_blend` absolute path in export metadata was replaced with a basename to remove the local username, with original/published hashes recorded in `SOURCE_MANIFEST.json`.

The interactive OpenGL viewer, full Blender rebuilding, turning, non-flat terrain, rolling and any physical robot were not rerun or certified. Old rank-deficient behaviour and the historical memory allocation error remain documented in PROVENANCE. No training or paid service was used.

Media preview: the existing simulation video at 8–14 seconds, transcoded to 480 px wide and 8 fps; unchanged sequence order, no synthetic frames. It illustrates an older simulation recording, not today's new physics run.
