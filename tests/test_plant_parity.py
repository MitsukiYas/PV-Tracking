"""Numerical parity test between Simulink (model/tracker_plant.slx) and the Python RK4 plant copy
in tests/sil_loop.py, used by the live tests.

Compares identical 120 s deterministic inputs (calm slew, 20.83 m/s reversing wind hold,
18 m/s opposing stow, 16 A motor jam) executed in MATLAB R2026a ode4 (dt = 5 ms) vs.
Python step_rk4 (dt = 5 ms).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import numpy as np
import pytest
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tests"))

from sil_loop import P, at_rest, plant_ode, step_rk4


def run_python_parity_trajectory() -> pd.DataFrame:
    """Reproduce the exact 120 s input schedule of model/check_python_simulink_parity.m."""
    dt = P["dt"]  # 0.005 s
    t_end = 120.0
    n_steps = int(round(t_end / dt))
    y = np.zeros(5, dtype=float)  # th_r, w_r, th_g, w_m, incl_f

    rows = []
    for k in range(n_steps + 1):
        t = k * dt
        if t < 30.0:
            u_cmd, wind, wdir, jam = 1.0, 2.0, 1.0, False
        elif t < 45.0:
            u_cmd, wind, wdir, jam = 0.0, 20.83, (1.0 if t < 37.5 else -1.0), False
        elif t < 100.0:
            u_cmd, wind, wdir, jam = -1.0, 18.0, 1.0, False
        elif t < 115.0:
            u_cmd, wind, wdir, jam = 1.0, 2.0, 1.0, True
        else:
            u_cmd, wind, wdir, jam = 0.0, 2.0, 1.0, False

        _, i_now, p_now = plant_ode(y, u_cmd, wind, wdir, jam)
        if k % 20 == 0:
            incl_meas = round((y[4] + P["incl_offset"]) * 100.0) / 100.0
            rows.append({
                "t_s": round(t, 4),
                "theta_real_deg": math.degrees(y[0]),
                "incl_meas_deg": incl_meas,
                "I_real_A": i_now,
                "P_elec_W": p_now,
            })

        if k < n_steps:
            y, _, _ = step_rk4(y, u_cmd, wind, wdir, dt, motor_jam=jam)

    return pd.DataFrame(rows)


def compute_parity_metrics() -> dict:
    ref_path = ROOT / "tests" / "e5_simulink_parity_ref.csv"
    assert ref_path.exists(), f"Missing Simulink reference CSV: {ref_path}"
    df_slx = pd.read_csv(ref_path)
    df_py = run_python_parity_trajectory()
    assert len(df_slx) == len(df_py)

    d_th = df_py["theta_real_deg"].values - df_slx["theta_real_deg"].values
    d_incl = df_py["incl_meas_deg"].values - df_slx["incl_meas_deg"].values
    d_i = df_py["I_real_A"].values - df_slx["I_real_A"].values
    # Exclude exact step-discontinuity timestamps (t=30, 45, 100, 115 s) for instantaneous current/power comparison
    t_vals = df_slx["t_s"].values
    non_step = ~np.isin(np.round(t_vals, 2), [0.0, 30.0, 45.0, 100.0, 115.0])
    d_i_ns = d_i[non_step]
    d_p_ns = (df_py["P_elec_W"].values - df_slx["P_elec_W"].values)[non_step]

    metrics = {
        "duration_s": 120.0,
        "dt_s": P["dt"],
        "n_samples": int(len(df_slx)),
        "theta_rms_diff_deg": round(float(np.sqrt(np.mean(d_th ** 2))), 6),
        "theta_max_diff_deg": round(float(np.max(np.abs(d_th))), 6),
        "incl_rms_diff_deg": round(float(np.sqrt(np.mean(d_incl ** 2))), 6),
        "current_rms_diff_A": round(float(np.sqrt(np.mean(d_i_ns ** 2))), 6),
        "current_max_diff_A": round(float(np.max(np.abs(d_i_ns))), 6),
        "power_rms_diff_W": round(float(np.sqrt(np.mean(d_p_ns ** 2))), 6),
        "simulink_max_theta_deg": round(float(df_slx["theta_real_deg"].max()), 4),
        "python_max_theta_deg": round(float(df_py["theta_real_deg"].max()), 4),
        "simulink_min_theta_deg": round(float(df_slx["theta_real_deg"].min()), 4),
        "python_min_theta_deg": round(float(df_py["theta_real_deg"].min()), 4),
    }
    (ROOT / "tests" / "e5_plant_parity.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")
    return metrics


def test_python_plant_matches_simulink_tracker_plant():
    """Verify Python RK4 plant matches Simulink tracker_plant.slx across slew, wind hold, stow, and jam."""
    m = compute_parity_metrics()
    assert m["theta_rms_diff_deg"] < 0.05, f"Angle RMS diff too high: {m}"
    assert m["theta_max_diff_deg"] < 0.10, f"Angle max diff too high: {m}"
    assert m["current_rms_diff_A"] < 0.10, f"Current RMS diff too high: {m}"
    assert m["power_rms_diff_W"] < 2.5, f"Power RMS diff too high: {m}"


def test_row_stopped_at_55deg_holds_in_storm_but_sees_high_torque():
    """Numbers quoted in docs/plc_design.md for a row left in FAULT at 55 deg (20.83 m/s reversing wind)."""
    v = 20.83

    def wind_torque(deg):
        cm = P["Cm_stow"] + (P["Cm_sin"] - P["Cm_stow"]) * min(1.0, abs(math.sin(math.radians(deg))) / math.sin(P["soft_rad"]))
        return cm * 0.5 * P["rho_air"] * v ** 2 * P["area"] * P["W"]

    y = np.array([math.radians(55.0), 0.0, math.radians(55.0), 0.0, 55.0])
    drift = 0.0
    for direction in (1.0, -1.0):
        for _ in range(80):
            y, _, _ = step_rk4(y, 0.0, v, direction, 0.25)
            drift = max(drift, abs(math.degrees(y[0]) - 55.0))
    assert 0.4 < drift < 0.6
    assert abs(wind_torque(55.0) - 7186) < 20
    assert abs(wind_torque(0.0) - 1143) < 10


@pytest.mark.parametrize("wind_kmh", [75, 90, 130])
def test_stowed_row_holds_at_the_wind_speeds_of_norma_e020(wind_kmh):
    """REQ-09. 75 km/h is the minimum of Norma E.020 (12.3); 130 km/h is the highest value on its wind map."""
    y, drift = at_rest(0.0), 0.0
    for k in range(12):  # 60 s, the wind reverses every 5 s
        for _ in range(100):
            y, _, _ = step_rk4(y, 0.0, wind_kmh / 3.6, 1.0 if k % 2 == 0 else -1.0, 0.05)
            drift = max(drift, abs(math.degrees(y[0])))
    assert drift <= 0.5


if __name__ == "__main__":
    m = compute_parity_metrics()
    print(json.dumps(m, indent=2))
