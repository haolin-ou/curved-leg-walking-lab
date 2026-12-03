# Full historical walking records

Twelve original JSON files (5,080,705 bytes) recovered from the walking robot archive: five trace/pose pairs, an exploratory probe and the saved replay joint map. `manifest.json` records source paths and unchanged hashes. This extends the historical evidence for the later walking model; it is distinct from the earlier 10-actuator prototype and its fold/roll failures.

Run `python audit.py` with Python 3.11. All twelve hashes and numeric-finiteness checks pass. The five paired experiments have strictly increasing sample timestamps and a consistent 21-value qpos width. The audit derives the table below from stored trace endpoints; it does not run physics or load a policy. Trace and pose streams have different sample rates and end times. Endpoint displacements do not necessarily use the same origin as the original experiment summary.

| Stored scenario | Trace samples | Pose samples | Recorded X displacement (m) | Minimum recorded uprightness |
|---|---:|---:|---:|---:|
| standing | 460 | 575 | -0.000000023 | 0.999995209 |
| forward | 1160 | 1450 | 0.295509720 | 0.998879553 |
| backward | 900 | 1125 | -0.234571522 | 0.998680907 |
| slow | 800 | 1000 | 0.208339408 | 0.998423900 |
| stiff | 800 | 1000 | 0.172161034 | 0.998145047 |

All five stored traces have zero entries in their `self_penetrations` arrays. This describes retained sampled records, not continuous collision freedom, ground clearance, hardware safety or proof of successful general locomotion. The complete trial acceptance criteria and limitations remain in the main repository README. No new physics, training, hardware or expensive rendering was performed for this recovery.

The exploratory `probe.json` and replay joint map are preserved for provenance and numerical inspection; the audit does not prove their exact runtime/model revision or establish complete replay compatibility. They must not be combined into a controlled benchmark with the five named trials without additional evidence.

`last-error.txt` retains a historical MuJoCo `Could not allocate memory` failure during initialization. The private project path was removed; this failure was not reproduced or diagnosed during recovery and is not claimed resolved. It is separate from the saved successful trace generation.
