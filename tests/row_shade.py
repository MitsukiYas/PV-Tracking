"""Shade on the row as it really moved in the 24-hour runs, on a clear day (reads tests/e5_normal_timeseries.npz).

The target angle has no shade, but the control lets the row be up to about 1.4 deg away from it. When the row is
steeper than the target during backtracking, it shades its neighbour a little.

    python tests/row_shade.py
"""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np
import pandas as pd
import pvlib

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from tracking.solar_position import SiteConfig, get_pvlib_solar_position
from tracking.target_angle import compute_backtracking_angle, compute_ideal_angle_unclamped, compute_shaded_fraction

RUNS = {"nt1_flat_mar20": ("2026-03-20", 0.0), "nt2_slope_mar20": ("2026-03-20", 10.0), "nt3a_jun21": ("2026-06-21", 10.0),
        "nt3b_dec21": ("2026-12-21", 10.0), "nt3c_sep22": ("2026-09-22", 10.0)}


def main() -> None:
    site, series = SiteConfig(), np.load(ROOT / "tests" / "e5_normal_timeseries.npz")
    for run, (date, slope) in RUNS.items():
        t = series[f"{run}_t"]
        hours = np.arange(5.0, 18.5, 1.0 / 3600.0)
        row = np.interp(hours, t if t.max() < 30.0 else t / 60.0, series[f"{run}_th"])
        sp = get_pvlib_solar_position(pd.Timestamp(date, tz=site.timezone) + pd.to_timedelta(hours * 3600.0, unit="s"), site)
        sp = sp[(sp["apparent_elevation"] >= 2.0).to_numpy()]
        row = np.interp(sp.index.hour + sp.index.minute / 60.0 + sp.index.second / 3600.0, hours, row)
        zen, az = sp["apparent_zenith"].to_numpy(), sp["azimuth"].to_numpy()
        air = pvlib.atmosphere.get_absolute_airmass(pvlib.atmosphere.get_relative_airmass(zen), site.pressure_pa)
        sky = pvlib.clearsky.ineichen(zen, air, 3.0, altitude=site.altitude_m)
        across, sun = np.hypot(np.sin(np.radians(zen)) * np.sin(np.radians(az)), np.cos(np.radians(zen))), compute_ideal_angle_unclamped(zen, az)
        over_ground = np.abs(sun - slope) < 90.0

        def energy(angle):
            shade = np.where(over_ground, compute_shaded_fraction(angle, zen, az, cross_axis_tilt=slope), 0.0)
            beam = np.where(over_ground, sky["dni"] * across * np.cos(np.radians(sun - angle)).clip(0.0), 0.0)
            diffuse = sky["dhi"] * (1.0 + np.cos(np.radians(angle))) / 2.0
            half_cut = np.where(shade > 0.5, 1.0, np.where(shade > 0.005, 0.5, 0.0))
            return (beam * (1 - half_cut) + diffuse).sum(), (beam * (1 - shade) + diffuse).sum(), (shade > 0.005).sum() / 60.0, shade.max()

        ideal, real = energy(compute_backtracking_angle(zen, az, cross_axis_tilt=slope, clamp_sub_slope=slope != 0.0)), energy(row)
        print(f"{run:16s} shaded {real[2]:3.0f} min, at most {100 * real[3]:3.0f}% of the row; light lost against the ideal angle: "
              f"{100 * (1 - real[0] / ideal[0]):.2f}% (half-cut modules), {100 * (1 - real[1] / ideal[1]):.2f}% (proportional)")


if __name__ == "__main__":
    main()
