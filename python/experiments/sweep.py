"""Run one delivery with module constants overridden, and print the A/B summary.

    PYTHONPATH=. python experiments/sweep.py ELBOW_CLIP_ALWAYS=True ELBOW_TRACK_UNTIL_FRAC=0.55

Overrides are applied to `pitchlab.fullbody` (or `pitchlab.literature` when the
name is not found there) before the model is built. Values are parsed as Python
literals. Several runs can be given, separated by `--`.
"""

from __future__ import annotations

import ast
import sys

import numpy as np

import pitchlab.fullbody as fb
import pitchlab.literature as lit
from pitchlab import bodyreport
from pitchlab.constants import TIMESTEP_S
from pitchlab.filters import lowpass

sys.path.insert(0, __file__.rsplit("experiments", 1)[0] + "experiments")
from measure import a_rows, b_rows  # noqa: E402


def apply(spec: str) -> dict:
    out = {}
    for item in spec.split():
        name, _, value = item.partition("=")
        target = fb if hasattr(fb, name) else lit
        setattr(target, name, eval(value, {"frozenset": frozenset, "set": set, "tuple": tuple}))
        out[name] = getattr(target, name)
    return out


def run(label: str) -> None:
    motion = fb.default_motion()
    r = fb.simulate_delivery("four-seam", motion)
    a = a_rows(r)
    b = b_rows(r, motion)
    npass = sum(row["pass"] for row in a)
    over = sum(row["over"] for row in a)
    judged = [row for row in b if not row["assumed"] and row["sd"]]
    inside = sum(1 for row in judged if row["inside"])
    print(f"{label}: A {npass}/{len(a)} over {over:.3f} | B {inside}/{len(judged)} | "
          f"launch {r.launch_deg:+.1f}/{r.launch_horizontal_deg:+.1f} {r.speed_m_s:.1f} m/s "
          f"{r.spin_rpm:.0f} rpm {r.clock} elbow {r.elbow_at_release_deg:.1f} "
          f"varus {bodyreport._model_load(r, 'elbow varus moment'):.0f} "
          f"IR {bodyreport._model_load(r, 'shoulder IR moment'):.0f} "
          f"fing {r.finger_force_parts.get('index', {}).get('khz_max_n', float('nan')):.0f}"
          f"/{r.finger_force_parts.get('middle', {}).get('khz_max_n', float('nan')):.0f}")
    for row in a:
        if not row["pass"]:
            print(f"    FAIL {row['name']:20} {row['value']:9.2f} over {row['over']:.3f}")
    for row in judged:
        if not row["inside"]:
            print(f"    OUT  {row['name']:32} {row['value']:9.2f} vs {row['mean']:8.2f} ± {row['sd']:6.2f} "
                  f"z {row['z']:+.2f}")


def main() -> None:
    specs = " ".join(sys.argv[1:]).split("--")
    for spec in specs:
        label = spec.strip() or "baseline"
        apply(spec)
        run(label)


if __name__ == "__main__":
    main()
