"""Audit saved trajectories; do not execute or claim a new simulation."""
from pathlib import Path
import hashlib
import json
import math

ROOT = Path(__file__).resolve().parent

def finite(value):
    if isinstance(value, dict):
        return all(finite(child) for child in value.values())
    if isinstance(value, list):
        return all(finite(child) for child in value)
    return not isinstance(value, (float, int)) or math.isfinite(value)

manifest = json.loads((ROOT / 'manifest.json').read_text())
for row in manifest:
    data = (ROOT / row['path']).read_bytes()
    assert hashlib.sha256(data).hexdigest() == row['published_sha256'], row['path']
    if row['path'].endswith('.json'):
        assert finite(json.loads(data)), row['path']
results = []
for scenario in ('standing', 'forward', 'backward', 'slow', 'stiff'):
    trace = json.loads((ROOT / (scenario + '_trace.json')).read_text())
    poses = json.loads((ROOT / (scenario + '_poses.json')).read_text())
    for records in (trace, poses):
        assert records and all(a['t'] < b['t'] for a, b in zip(records, records[1:]))
    assert len({len(row['qpos']) for row in poses}) == 1
    results.append({'scenario': scenario, 'trace_samples': len(trace), 'pose_samples': len(poses),
                    'trace_time_s': [trace[0]['t'], trace[-1]['t']],
                    'pose_time_s': [poses[0]['t'], poses[-1]['t']],
                    'qpos_width': len(poses[0]['qpos']),
                    'first_to_last_recorded_displacement_m': [trace[-1]['pos'][i] - trace[0]['pos'][i] for i in range(3)],
                    'minimum_recorded_uprightness': min(row['upright'] for row in trace),
                    'maximum_recorded_absolute_torque': max(abs(row['torque']) for row in trace),
                    'recorded_penetration_entries': sum(len(row['self_penetrations']) for row in trace)})
print(json.dumps({'verified_files': len(manifest), 'records': results,
                  'physics_rerun': False,
                  'scope': 'Stored sample consistency; trace and pose streams may have different time ranges. Displacement is between retained endpoints, not necessarily the original trial origin.'}, indent=2))
