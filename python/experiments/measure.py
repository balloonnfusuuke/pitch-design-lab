"""One delivery, judged on A (stage-1 criteria) and B (every published value).

Run from `python/`:

    PYTHONPATH=. python experiments/measure.py [--json out.json]

A is the ten stage-1 rows. B is every published mean in `literature.py` that
carries an SD, compared with the model's own measurement of the same quantity
at the same instant. `z` is (model - mean) / SD; |z| <= 1 is inside the SD.
Rows whose source says "assumed" are printed but not judged.

The score is (A passes, then the summed A overshoot ratio, lower better), so
two runs can be compared without reading the tables.
"""

from __future__ import annotations

import argparse
import json
import math

import numpy as np

from pitchlab import bodyreport
from pitchlab.constants import TIMESTEP_S
from pitchlab.filters import lowpass
from pitchlab.fullbody import default_motion, simulate_delivery
from pitchlab.literature import CYCLE_S, MER_FRAC, KINETIC_FRAC, COMPRESSIVE_FRAC, STRIDE_FRAC


def _at(times: np.ndarray, series: np.ndarray, t: float) -> float:
    return float(np.interp(t, times, series))


def _peak(times: np.ndarray, series: np.ndarray, lo: float, hi: float, how: str = "max") -> tuple[float, float]:
    m = (times >= lo) & (times <= hi)
    if not np.any(m):
        return float("nan"), float("nan")
    seg = series[m]
    k = int(np.argmax(seg) if how == "max" else np.argmin(seg))
    return float(seg[k]), float(times[m][k] * 1000.0)


def a_rows(r) -> list[dict]:
    """The ten stage-1 rows, with the overshoot ratio outside the band."""
    rows = []

    def add(name, value, lo, hi, unit, source=""):
        if lo <= value <= hi:
            over = 0.0
        else:
            span = max(hi - lo, 1e-9)
            over = (lo - value) / span if value < lo else (value - hi) / span
        rows.append({"name": name, "value": value, "lo": lo, "hi": hi, "unit": unit,
                     "pass": lo <= value <= hi, "over": over, "source": source})

    add("launch vertical", r.launch_deg, -5.0, 0.0, "deg")
    add("launch lateral", r.launch_horizontal_deg, -5.0, 5.0, "deg")
    add("ball speed", r.speed_m_s, 37.5, 41.7, "m/s")
    add("spin rate", r.spin_rpm, 2100.0, 2500.0, "rpm")
    add("spin axis", bodyreport._clock_minutes(r.clock), -30.0, 30.0, "min")
    add("shoulder IR", bodyreport._model_load(r, "shoulder IR moment")
        / bodyreport._load_reference(r, "shoulder IR moment")[0], 0.0, 1.5, "x", "Roach 2013")
    add("elbow varus", bodyreport._model_load(r, "elbow varus moment")
        / bodyreport._load_reference(r, "elbow varus moment")[0], 0.0, 1.5, "x", "Fleisig 1995")
    add("elbow at release", r.elbow_at_release_deg, 14.0, 30.0, "deg", "Fleisig Table 2")
    for finger, mean, sd in (("index", 95.6, 14.5), ("middle", 89.6, 18.5)):
        parts = r.finger_force_parts.get(finger) if r.finger_force_parts else None
        v = parts["khz_max_n"] if parts is not None else r.finger_force_n.get(finger, float("nan"))
        add(f"{finger} force", v, 67.0 if finger == "index" else 53.0,
            125.0 if finger == "index" else 127.0, "N", "Kinoshita 2017")
    return rows


def b_rows(r, motion) -> list[dict]:
    """Every published mean in `literature.py` with an SD, against the model."""
    s = r.series
    t = s["t"]
    T = CYCLE_S[0]
    rel = r.release_ms / 1000.0
    rows = []

    def add(name, value, mean, sd, source, assumed=False):
        z = (value - mean) / sd if sd else float("nan")
        rows.append({"name": name, "value": value, "mean": mean, "sd": sd, "z": z,
                     "inside": bool(abs(z) <= 1.0) if not assumed else None,
                     "source": source, "assumed": assumed})

    # --- pelvis and shoulder-line closure, and their rates -------------------
    add("pelvis closure at FC", _at(t, s["pel_closure"], 0.0), 57.0, 10.0, "Fleisig ISBS 2010")
    pk, pkt = _peak(t, s["pelvis_w"], -0.02, rel + 0.02)
    add("pelvis rotation peak", pk, 640.0, 98.0, "Fleisig Table 2")
    add("pelvis rotation peak time", pkt, 0.29 * T * 1000.0, 0.0, "Fleisig Table 2 (no SD)")
    add("pelvis closure at MER", _at(t, s["pel_closure"], MER_FRAC * T), 5.0, 5.4, "Stodden 2001")
    add("pelvis closure at release", _at(t, s["pel_closure"], rel), 1.0, 5.8, "Stodden 2001")
    add("shoulder closure at FC", _at(t, s["sh_closure"], 0.0), 105.0, 10.0, "Fleisig ISBS 2010")
    tk, tkt = _peak(t, s["trunk_w"], -0.02, rel + 0.02)
    add("trunk rotation peak", tk, 1233.0, 86.0, "Fleisig Table 2")
    add("trunk rotation peak time", tkt, 0.50 * T * 1000.0, 0.0, "Fleisig Table 2 (no SD)")
    add("shoulder closure at MER", _at(t, s["sh_closure"], MER_FRAC * T), 2.0, 6.3, "Stodden 2001")
    add("shoulder closure at release", _at(t, s["sh_closure"], rel), -21.0, 7.3, "Stodden 2001")

    # --- trunk tilt ----------------------------------------------------------
    add("trunk forward at FC", _at(t, s["fwd"], 0.0), 4.0, 7.0, "Fleisig ISBS 2010")
    add("trunk forward at release", _at(t, s["fwd"], rel), 37.0, 6.0, "Fleisig Table 2")
    fr, frt = _peak(t, np.gradient(s["fwd"], t), -0.02, rel + 0.02)
    add("trunk forward rate peak", fr, 393.0, 55.0, "Fleisig Table 2")
    add("trunk forward rate peak time", frt, 0.93 * T * 1000.0, 0.0, "Fleisig Table 2 (no SD)")
    add("trunk lateral at release", _at(t, s["lat"], rel), 31.0, 9.0, "Fleisig Table 2")

    # --- elbow ---------------------------------------------------------------
    add("elbow at FC", _at(t, s["elbow_deg"], 0.0), 87.0, 13.0, "Fleisig Table 2")
    add("elbow at 0.55T", _at(t, s["elbow_deg"], 0.55 * T), 99.0, 11.0, "Fleisig Table 2")
    add("elbow at 0.62T", _at(t, s["elbow_deg"], KINETIC_FRAC * T), 96.0, 10.0, "Fleisig 1995")
    ek, ekt = _peak(t, s["elbow_w"], -0.02, rel + 0.02)
    add("elbow extension peak", ek, 2394.0, 312.0, "Fleisig Table 2")
    add("elbow extension peak time", ekt, 0.91 * T * 1000.0, 0.0, "Fleisig Table 2 (no SD)")
    add("elbow at release", _at(t, s["elbow_deg"], rel), 22.0, 4.0, "Fleisig Table 2")
    add("elbow at 1.03T", _at(t, s["elbow_deg"], 1.03 * T), 19.0, 4.0, "Fleisig Table 2")
    add("elbow at 1.08T", _at(t, s["elbow_deg"], COMPRESSIVE_FRAC * T), 25.0, 10.0, "Fleisig 1995")

    # --- shoulder ------------------------------------------------------------
    add("ER at FC", _at(t, s["fer"], 0.0), 56.0, 25.0, "Fleisig Table 2")
    add("ER at 0.62T", _at(t, s["fer"], KINETIC_FRAC * T), 165.0, 11.0, "Fleisig 1995")
    add("ER at MER", r.mer_deg, 179.0, 8.0, "Fleisig Table 2")
    add("ER at release", _at(t, s["fer"], rel), 105.0, 5.0, "Fleisig review")
    irk, irkt = _peak(t, s["ir_w"], -0.02, rel + 0.02)
    # Roach 2013 measured at 25 Hz, so the model's rate is filtered the same
    # way before it is compared. Unfiltered it is the reference's own 7,519.
    ir25 = lowpass(s["ir_w"], 1.0 / TIMESTEP_S, 25.0)
    irk25, irkt25 = _peak(t, ir25, -0.02, rel + 0.02)
    add("IR peak, 25 Hz", irk25, 4290.0, 651.0, "Roach 2013, Suppl. Note 23")
    add("IR peak time", irkt25, 1.03 * T * 1000.0, 0.0, "Fleisig Table 2 (no SD)")
    add("ER at 1.08T", _at(t, s["fer"], COMPRESSIVE_FRAC * T), 64.0, 35.0, "Fleisig 1995")
    add("abduction at FC", _at(t, s["abd"], 0.0), 91.0, 8.0, "Fleisig Table 2")
    add("abduction at 0.62T", _at(t, s["abd"], KINETIC_FRAC * T), 94.0, 21.0, "Fleisig 1995")
    add("abduction at 0.9T", _at(t, s["abd"], 0.9 * T), 94.0, 9.0, "Fleisig Table 2")
    add("abduction at 1.08T", _at(t, s["abd"], COMPRESSIVE_FRAC * T), 93.0, 10.0, "Fleisig 1995")
    add("horizontal adduction at FC", _at(t, s["hadd"], 0.0), -22.0, 14.0, "Fleisig Table 2")
    add("horizontal adduction at 0.62T", _at(t, s["hadd"], KINETIC_FRAC * T), 11.0, 11.0, "Fleisig 1995")
    add("horizontal adduction at 0.80T", _at(t, s["hadd"], 0.80 * T), 18.0, 7.0, "Fleisig Table 2")
    add("horizontal adduction at 1.08T", _at(t, s["hadd"], COMPRESSIVE_FRAC * T), 6.0, 8.0, "Fleisig 1995")

    # --- legs and wrist ------------------------------------------------------
    add("lead knee at FC", _at(t, s["lead_knee_deg"], 0.0), 51.0, 9.0, "Fleisig Table 2")
    add("lead knee at release", _at(t, s["lead_knee_deg"], rel), 33.0, 14.0, "Fleisig Table 2")
    add("stride, fraction of height", motion.reference_metrics["stride_frac"], STRIDE_FRAC, 0.04,
        "Fleisig ISBS 2010")
    wk, wkt = _peak(t, s["wrist_w"], -0.02, rel + 0.05)
    add("wrist flexion peak", wk, 2954.0, 789.0, "Barrentine 1998")
    add("wrist flexion peak time", wkt, (T + 0.003) * 1000.0, 14.0, "Barrentine 1998")

    # --- kinetics ------------------------------------------------------------
    # Each load against the source the criterion uses: the shoulder against
    # Roach 2013 at 25 Hz, the elbow against Fleisig 1995 at 13.4 Hz.
    add("shoulder IR moment, 25 Hz", r.roach_loads["shoulder IR moment"][0], 206.0, 42.0, "Roach 2013")
    add("elbow varus moment, 13.4 Hz", r.fleisig_loads["elbow varus moment"][0], 64.0, 12.0, "Fleisig 1995")
    add("shoulder compression", r.fleisig_loads["shoulder compression"][0], 1090.0, 110.0, "Fleisig 1995")
    return rows


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default="")
    ap.add_argument("--motion", default="literature")
    args = ap.parse_args()
    motion = default_motion()
    r = simulate_delivery("four-seam", motion)
    a = a_rows(r)
    b = b_rows(r, motion)
    npass = sum(row["pass"] for row in a)
    over = sum(row["over"] for row in a)
    print(f"A: {npass}/{len(a)} pass, overshoot {over:.3f}")
    for row in a:
        print(f"  {'PASS' if row['pass'] else 'FAIL':4} {row['name']:20} {row['value']:9.2f} "
              f"[{row['lo']:g}, {row['hi']:g}] {row['unit']:4} over {row['over']:.3f}")
    judged = [row for row in b if not row["assumed"] and row["sd"]]
    inside = sum(1 for row in judged if row["inside"])
    print(f"B: {inside}/{len(judged)} inside 1 SD")
    for row in b:
        tag = "  --  " if row["assumed"] else ("IN " if row["inside"] else "OUT")
        z = f"{row['z']:+6.2f}" if row["sd"] else "   n/a"
        print(f"  {tag} {row['name']:32} {row['value']:9.2f} vs {row['mean']:8.2f} ± {row['sd']:6.2f} "
              f"z {z}  {row['source']}")
    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump({"a": a, "b": b, "a_pass": npass, "a_over": over,
                       "b_inside": inside, "b_total": len(judged)}, fh, indent=2)


if __name__ == "__main__":
    main()
