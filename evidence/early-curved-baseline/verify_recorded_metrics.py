"""Check stored trace/report consistency; does not run a simulation."""
from pathlib import Path
import hashlib, json, math
ROOT = Path(__file__).resolve().parent
report = json.loads((ROOT / "motion_report.json").read_text())
for row in json.loads((ROOT / "provenance.json").read_text()):
    assert hashlib.sha256((ROOT / row["file"]).read_bytes()).hexdigest() == row["sha256"], row["file"]
for name, expected in report["scenarios"].items():
    trace = json.loads((ROOT / (name + "_trace.json")).read_text())
    dt = 1 / report["control_hz"]
    actual = {
        "duration_s": len(trace) * dt,
        "min_upright": min(r["upright"] for r in trace),
        "final_upright": trace[-1]["upright"],
        "max_torque_Nm": max(r["torque"] for r in trace),
        "net_pitch_rotation_deg": math.degrees(trace[-1]["rotation"]),
        "foot_support_fraction": sum(any(r["support"]) for r in trace) / len(trace),
        "max_joint_change_rad": max(abs(v - trace[0]["joints"][i]) for r in trace for i, v in enumerate(r["joints"]))
    }
    for key, value in actual.items():
        assert math.isclose(value, expected[key], rel_tol=1e-9, abs_tol=1e-9), (name, key)
    for side in (0, 1):
        single = sum(r["support"][side] and not r["support"][1-side] for r in trace) * dt
        assert math.isclose(single, expected["single_support_s"][side], abs_tol=1e-9)
    pairs = sorted({p for r in trace for p in r["self_pairs"]})
    assert pairs == expected["self_penetration_pairs_over_0p5mm"]
    print(name, "stored metrics consistent; historical passed =", expected["passed"])
print("Verified hashes and 10 stored metrics per scenario. No new dynamics run.")
