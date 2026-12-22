"""Build docs/index.html, the results page, from the saved results. It runs no tests.

    python docs/build_showcase.py

The page is one file with its data inside (only the SCADA pictures are separate), so it opens from disk and works in
GitHub Pages with /docs as the source. Style: docs/DESIGN.md.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from tracking.solar_position import SiteConfig, get_pvlib_solar_position
from tracking.target_angle import compute_backtracking_angle, compute_ideal_angle_unclamped, compute_shaded_fraction

SLOPE = 10.0
DAYS = {"nt2_slope_mar20": ("20 March", "2026-03-20"), "nt3a_jun21": ("21 June", "2026-06-21"),
        "nt3c_sep22": ("22 September", "2026-09-22"), "nt3b_dec21": ("21 December", "2026-12-21")}


def day_data(run: str, name: str, date: str, series) -> dict:
    """One day every 2 minutes: the sun, the target that the PLC followed in the test, and the angle of the usual formula.
    shLevel is the shade that this formula gives on flat ground, and shFlat the one it gives on the slope.
    rowShade: minutes of shade on the row as it really moved, in steps of the motor."""
    site, hours = SiteConfig(), np.arange(5.0, 19.0 + 1e-9, 1 / 30)
    sp = get_pvlib_solar_position(pd.Timestamp(date, tz=site.timezone) + pd.to_timedelta(np.round(hours * 3600), unit="s"), site)
    zen, az, el = sp["apparent_zenith"].to_numpy(), sp["azimuth"].to_numpy(), sp["apparent_elevation"].to_numpy()
    sun = np.asarray(compute_ideal_angle_unclamped(zen, az))
    t, th, tg, st = (series[f"{run}_{k}"] for k in ("t", "th", "tg", "st"))
    ours, row = np.interp(hours, t, tg), np.interp(hours, t, th)
    flat = np.asarray(compute_backtracking_angle(zen, az, cross_axis_tilt=0.0, max_angle=55.0, min_elevation=2.0))
    lit = (el >= 2.0) & (np.abs(sun - SLOPE) < 89.0)  # the sun is over the plane of the ground
    shade = lambda angle: np.where(lit, compute_shaded_fraction(angle, zen, az, cross_axis_tilt=SLOPE), 0.0)
    # Error after the first 3 minutes of tracking: lowest and highest value in every 4 minutes
    on = (st == 2) & (t >= t[st == 2][0] + 0.05)
    err, slot = (th - tg)[on], np.floor(t[on] * 15).astype(int)
    band = [[int(k), round(float(err[slot == k].min()), 2), round(float(err[slot == k].max()), 2)] for k in np.unique(slot)]
    return {"name": name, "h": [round(float(h), 3) for h in hours], "el": np.round(el, 1).tolist(), "sun": np.round(sun, 2).tolist(), "lit": lit.astype(int).tolist(),
            "ours": np.round(ours, 2).tolist(), "flat": np.round(flat, 2).tolist(),
            "lit0": (el >= 2.0).astype(int).tolist(), "shLevel": np.round(np.where(el >= 2.0, compute_shaded_fraction(flat, zen, az, cross_axis_tilt=0.0), 0.0), 3).tolist(),
            "shOurs": np.round(shade(ours), 3).tolist(), "rowShade": 2 * int((shade(row) > 0.005).sum()), "shFlat": np.round(shade(flat), 3).tolist(), "err": band}


def main() -> None:
    normal = json.loads((ROOT / "tests" / "e5_normal_results.json").read_text(encoding="utf-8"))
    fault = json.loads((ROOT / "tests" / "e5_fault_results.json").read_text(encoding="utf-8"))
    energy = json.loads((ROOT / "tracking" / "e5_4_results.json").read_text(encoding="utf-8"))
    simulink = json.loads((ROOT / "tests" / "e5_nt4_day.json").read_text(encoding="utf-8"))["runs"]
    series = np.load(ROOT / "tests" / "e5_normal_timeseries.npz")
    year, plant = energy["arequipa_annual_energy"], energy["pvdaq_sr_co"]
    cfg, sens = year["configs"], year["shading_model_sensitivity_vs_flat_bt"]
    runs = [normal[k] for k in ("nt1_flat_mar20", *DAYS)]
    sensor = normal["nt7_sensor_error"].values()
    kwh = lambda k: cfg[k]["yield_halfcut_portrait_kWh_kWp"]
    f = {k: v for k, v in fault.items() if k.startswith("ft")}
    span = lambda values, d: f"{min(values):.{d}f}" if round(min(values), d) == round(max(values), d) else f"{min(values):.{d}f} to {max(values):.{d}f}"
    data = {
        "days": [day_data(run, name, date, series) for run, (name, date) in DAYS.items()],
        "maxErr": [normal[k]["max_err_deg"] for k in DAYS],
        "energy": [["Fixed structure", kwh("fixed_16N"), 0, "grey"], ["Facing the sun, no backtracking", kwh("true_tracking"), cfg["true_tracking"]["shaded_hours_yr"], "grey"],
                   ["Flat-ground formula", kwh("flat_bt_on_slope"), cfg["flat_bt_on_slope"]["shaded_hours_yr"], "sun"], ["Slope-aware formula", kwh("sloped_bt_ours"), 0, "row"]],
    }
    text = {
        "NET_GAIN": f"{year['net_gain_vs_fixed_pct']:.1f}", "FLAT_GAIN": f"{sens['halfcut_portrait_primary_pct']:.1f}",
        # The motor and the controller take the same from both estimates of the light
        "ERBS_GAIN": f"{year['direct_light_sensitivity']['erbs_driesse_from_ghi']['vs_fixed_pct'] - year['gain_vs_fixed_pct'] + year['net_gain_vs_fixed_pct']:.1f}",
        "SENS_LO": f"{min(sens.values()):.1f}", "SENS_HI": f"{max(sens.values()):.1f}", "FLAT_HOURS": str(cfg["flat_bt_on_slope"]["shaded_hours_yr"]),
        "MAX_ERR": f"{max(r['max_err_deg'] for r in runs):.2f}", "SENSOR_ERR": f"{max(r['max_err_deg'] for r in sensor):.2f}", "RMS": span([r["rms_err_deg"] for r in runs], 2),
        "STARTS": span([r["starts"] for r in runs], 0), "FAULTS": f"{sum(v['passed'] for v in f.values())} of {len(f)}",
        "SL_ERR": f"{simulink['max_error_to_target_deg']:.2f}", "SL_STARTS": str(simulink["starts"]), "SL_MIN": f"{simulink['wall_s'] / 60:.0f}",
        "PY_ERR": f"{normal['nt2_slope_mar20']['max_err_deg']:.2f}", "PY_STARTS": str(normal["nt2_slope_mar20"]["starts"]),
        "PLANT": " to ".join(f"{v:.2f}" for v in plant["nominal_10day_mae_range_deg"]),
        "FT01": f"{f['ft01']['opposing_stow_time_s']:g}", "FT02": f"{f['ft02']['trip_s']:g}", "FT03": f"{f['ft03']['blocked_row_noisy_sensor_s']:g}",
        "FT04": f"{f['ft04']['response_worst_ms']:.0f}", "FT05A": f"{f['ft05']['plant_heartbeat_fault_s']:g}", "FT05B": f"{f['ft05']['stow_time_s']:g}", "FT05C": f"{f['ft05']['stow_start_deg']:.0f}",
        "FT07": f"{f['ft07']['healthy']['start_check_s']:g}", "FT08": f"{f['ft08']['fault_after_jam_s']:g}", "FT09": f"{f['ft09']['west']['end_deg']:.0f}", "FT10": f"{f['ft10']['wait_after_sensor_s']:g}",
        "ALARMS": str(fault["scada_record"]["alarm_records"]),
    }
    page = (ROOT / "docs" / "showcase_template.html").read_text(encoding="utf-8")
    for key, value in text.items():
        assert f"%{key}%" in page, f"{key} is not used in the template"
        page = page.replace(f"%{key}%", value)
    page = page.replace("/*DATA*/null", json.dumps(data, separators=(",", ":")))
    (ROOT / "docs" / "index.html").write_text(page, encoding="utf-8")
    print(f"docs/index.html, {len(page) // 1024} KB", {k: text[k] for k in ("NET_GAIN", "ERBS_GAIN", "MAX_ERR", "SENSOR_ERR", "STARTS", "FAULTS")})


if __name__ == "__main__":
    main()
