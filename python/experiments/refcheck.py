"""How far the reference curve sits from each published target it was fitted to.

The model tracks the reference to a few hundredths of a degree, so a target the
reference misses is a target the model cannot hit. This prints every target in
`literature._targets` with the reference's own value at that instant, in SD
units. `fit` is a weighted least squares, so a target can be missed; `fit_exact`
holds them.
"""

from __future__ import annotations

import numpy as np

from pitchlab.curvefit import Target
from pitchlab.literature import CYCLE_S, _Deviations, _targets, _build


def main() -> None:
    T = CYCLE_S[0]
    t0, t1 = -0.12, T + 0.12
    targets = _targets(T, _Deviations(), t0, t1)
    motion, _ = _build(_Deviations(), 1.85, 88.0, 1000.0)
    # Rebuild the curves the same way `_build` does, then read them.
    from pitchlab.curvefit import fit, fit_exact
    from pitchlab.literature import EXACT_MINIMUM_JERK

    worst = []
    for name, (rows, scale) in targets.items():
        curve = (fit_exact if name in EXACT_MINIMUM_JERK else fit)(name, rows, t0, t1, dt=0.0005, jerk_scale=scale)
        grid = curve.t0 + curve.dt * np.arange(len(curve.angle))
        for row in rows:
            if "assumed" in row.source:
                continue
            if row.kind == "angle":
                value = float(np.interp(row.t, grid, curve.angle))
            elif row.kind == "rate":
                value = float(np.interp(row.t, grid, np.gradient(curve.angle, curve.dt)))
            else:
                value = float(np.interp(row.t, grid, np.gradient(np.gradient(curve.angle, curve.dt), curve.dt)))
            z = (value - row.mean) / row.sd if row.sd else float("nan")
            worst.append((abs(z) if np.isfinite(z) else 0.0, name, row, value, z))
    worst.sort(reverse=True, key=lambda r: r[0])
    print(f"{'joint':20} {'kind':6} {'t/T':>6} {'ref':>10} {'target':>10} {'sd':>8} {'z':>7}  source")
    for _, name, row, value, z in worst:
        print(f"{name:20} {row.kind:6} {row.t / T:6.2f} {value:10.2f} {row.mean:10.2f} {row.sd:8.2f} "
              f"{z:+7.2f}  {row.source}")
    out = [r for r in worst if np.isfinite(r[4]) and abs(r[4]) > 1.0]
    print(f"\n{len(out)} of {len(worst)} published targets are outside 1 SD on the reference itself")


if __name__ == "__main__":
    main()
