"""Sweep one entry of the single pitcher's z vector and report A and B.

    PYTHONPATH=. python experiments/zsweep.py 28 -1.0 -0.5 0.0 0.5 1.0

Each value is one full delivery. The z vector is the calibrated one from
`single_pitcher.json`; only the named index moves.
"""

from __future__ import annotations

import sys

import numpy as np

from pitchlab import bodyreport
from pitchlab.fullbody import simulate_delivery
from pitchlab.literature import literature_motion, single_pitcher_z

sys.path.insert(0, __file__.rsplit("experiments", 1)[0] + "experiments")
from measure import a_rows, b_rows  # noqa: E402


def main() -> None:
    index = int(sys.argv[1])
    values = [float(v) for v in sys.argv[2:]]
    base = single_pitcher_z()
    for value in values:
        z = base.copy()
        z[index] = value
        motion = literature_motion(z=z)
        r = simulate_delivery("four-seam", motion)
        a = a_rows(r)
        b = b_rows(r, motion)
        judged = [row for row in b if not row["assumed"] and row["sd"]]
        print(f"z[{index}]={value:+.2f}: A {sum(row['pass'] for row in a)}/10 "
              f"over {sum(row['over'] for row in a):.3f} | B {sum(1 for row in judged if row['inside'])}/{len(judged)} | "
              f"launch {r.launch_deg:+.1f}/{r.launch_horizontal_deg:+.1f} {r.speed_m_s:.1f} m/s "
              f"{r.spin_rpm:.0f} rpm {r.clock} elbow {r.elbow_at_release_deg:.1f} "
              f"varus {bodyreport._model_load(r, 'elbow varus moment'):.0f} "
              f"IR {bodyreport._model_load(r, 'shoulder IR moment'):.0f} "
              f"fing {r.finger_force_parts.get('index', {}).get('khz_max_n', float('nan')):.0f}")
        for row in a:
            if not row["pass"]:
                print(f"    FAIL {row['name']:20} {row['value']:9.2f} over {row['over']:.3f}")


if __name__ == "__main__":
    main()
