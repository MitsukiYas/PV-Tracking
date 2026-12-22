"""Generate all Phase E1 figures, PLC lookup tables, and executed Jupyter notebook."""

from __future__ import annotations

import json
import sys
from pathlib import Path
import numpy as np
import pandas as pd
import pvlib

from tracking.plot_style import ASH, BASALT, FAULT, HAIR, INDIGO, INDIGO_SOFT, OCHRE, OCHRE_SOFT, TEAL, degrees, heading, hillside, hours, limit, name_line, panel, plt
from tracking.solar_position import (
    DEFAULT_SITE,
    REPRESENTATIVE_DAYS,
    get_noaa_solar_position,
    get_pvlib_solar_position,
)
from tracking.target_angle import (
    DEFAULT_TRACKER,
    build_plc_lookup_tables,
    compute_backtracking_angle,
    compute_ideal_angle_unclamped,
    compute_shaded_fraction,
    compute_true_tracking_angle,
)

ROOT = Path(__file__).resolve().parent.parent
FIG_DIR = ROOT / "tracking" / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)

DAY_LABELS = {"mar_equinox": "20 March", "jun_solstice": "21 June", "sep_equinox": "22 September", "dec_solstice": "21 December"}


def _day(day_str: str, freq: str = "1min"):
    times = pd.date_range(f"{day_str} 05:30", f"{day_str} 18:30", freq=freq, tz=DEFAULT_SITE.timezone)
    return times, times.hour + times.minute / 60.0, get_pvlib_solar_position(times, DEFAULT_SITE)


def make_e1_1_figure():
    """E1.1: Solar position for Arequipa + Southern Hemisphere flip + NOAA cross-check."""
    fig, axes = plt.subplots(1, 3, figsize=(15, 5.4), gridspec_kw={"width_ratios": [1.15, 1.15, 0.9]})
    heading(fig, "The sun over Arequipa", "16.27° S, 2,530 m. It passes north of the site in June and south of it in December.")
    look = {"dec_solstice": (OCHRE, 2.4), "mar_equinox": (ASH, 1.6), "sep_equinox": (ASH, 1.6), "jun_solstice": (INDIGO, 2.4)}
    for key, day_str in REPRESENTATIVE_DAYS.items():
        _, hrs, sp = _day(day_str, "2min")
        color, lw = look[key]
        el = sp["apparent_elevation"].to_numpy()
        up = el > 0
        axes[0].plot(np.where(up, hrs, np.nan), el, color=color, lw=lw)
        az = ((sp["azimuth"].to_numpy() + 180.0) % 360.0) - 180.0
        az, e = az[up], el[up]
        jump = np.where(np.abs(np.diff(az)) > 90)[0]
        axes[1].plot(np.insert(az, jump + 1, np.nan), np.insert(e, jump + 1, np.nan), color=color, lw=lw)
        k = int(np.argmax(el))
        if key in ("dec_solstice", "jun_solstice"):
            name_line(axes[0], hrs[k], el[k], f"{DAY_LABELS[key]}, {el[k]:.0f}°", color, 0, 14 if key == "dec_solstice" else -16, "center")
    axes[0].annotate("March and\nSeptember", (15.2, 38), (14, 6), textcoords="offset points", fontsize=10.5)
    panel(axes[0], "Height of the sun", "degrees over the horizon, local time")
    hours(axes[0], 6, 18, 3); axes[0].set_ylim(0, 96); axes[0].set_yticks([0, 30, 60, 90], ["0°", "30°", "60°", "90°"])
    panel(axes[1], "Where it is in the sky", "height against compass direction")
    axes[1].set_xticks([-180, -90, 0, 90, 180], ["South", "West", "North", "East", "South"]); axes[1].set_xlim(180, -180)
    axes[1].set_ylim(0, 96); axes[1].set_yticks([0, 30, 60, 90], ["0°", "30°", "60°", "90°"])

    yr = pd.date_range("2026-01-01 00:00", "2026-12-31 23:00", freq="2h", tz=DEFAULT_SITE.timezone)
    sp_pv, sp_no = get_pvlib_solar_position(yr, DEFAULT_SITE), get_noaa_solar_position(yr, DEFAULT_SITE)
    day_m = sp_pv["apparent_elevation"] > 5.0
    zen_err = (sp_pv.loc[day_m, "apparent_zenith"] - sp_no.loc[day_m, "apparent_zenith"]).to_numpy()
    az_err = (((sp_pv.loc[day_m, "azimuth"] - sp_no.loc[day_m, "azimuth"] + 180.0) % 360.0) - 180.0).to_numpy()
    ax = axes[2]
    for y, err, name in ((1, zen_err, "Height"), (0, az_err, "Direction")):
        lo, q1, q3, hi = np.percentile(err, [1, 25, 75, 99])
        ax.plot([lo, hi], [y, y], color=INDIGO, lw=1.6); ax.plot([q1, q3], [y, y], color=INDIGO, lw=9, solid_capstyle="butt")
        ax.annotate(f"{name}: {np.mean(np.abs(err)):.4f}° on average", (0, y), (0, 16), xycoords=("axes fraction", "data"), textcoords="offset points", fontsize=10.5)
    ax.axvline(0, color=HAIR, lw=1, zorder=0); ax.grid(False); ax.set_yticks([]); ax.set_ylim(-0.6, 1.7)
    ax.set_xlabel("pvlib minus the NOAA formula, degrees")
    panel(ax, "Two methods agree", "one year; thick: middle half, thin: 98%")
    fig.subplots_adjust(left=0.05, right=0.98, top=0.70, bottom=0.13, wspace=0.18)
    fig.savefig(FIG_DIR / "e1_1_solar_position_arequipa.png"); plt.close(fig)


def make_e1_2_figure():
    """E1.2: True tracking target angle vs pvlib across representative days."""
    fig, axes = plt.subplots(1, 4, figsize=(15, 5.0), sharey=True)
    worst = 0.0
    for k, (key, day_str) in enumerate(REPRESENTATIVE_DAYS.items()):
        _, hrs, sp = _day(day_str, "2min")
        ours = compute_true_tracking_angle(sp["apparent_zenith"], sp["azimuth"], max_angle=55.0)
        ref = pvlib.tracking.singleaxis(sp["apparent_zenith"], sp["azimuth"], axis_tilt=0, axis_azimuth=180, max_angle=55.0,
                                        backtrack=False)["tracker_theta"].to_numpy()
        ok = np.isfinite(ours) & np.isfinite(ref)
        worst = max(worst, float(np.max(np.abs(ours[ok] - ref[ok]))))
        top = axes[k]
        top.plot(hrs, ours, color=INDIGO, lw=2.4); panel(top, DAY_LABELS[key]); degrees(top); hours(top, 6, 18, 4)
        for v in (-55, 55):
            top.axhline(v, color=ASH, lw=1.1, ls=(0, (5, 3.5)))
    axes[0].annotate("limit 55°", (6, 55), (0, -13), textcoords="offset points", fontsize=10, color=ASH)
    heading(fig, "Facing the sun, without backtracking", "Angle of the row on four dates. " + ("It is equal to the one of pvlib." if worst < 1e-9 else f"It is within {worst:.1g}° of pvlib."))
    fig.subplots_adjust(left=0.045, right=0.985, top=0.74, bottom=0.08, wspace=0.08)
    fig.savefig(FIG_DIR / "e1_2_true_tracking_validation.png"); plt.close(fig)


def _comparison(name: str, title: str, subtitle: str, slope: float, clock: str, worse, better, labels: tuple) -> None:
    """Two methods on the same ground: sections at one moment, then angle and shade along the day."""
    day_str = REPRESENTATIVE_DAYS["mar_equinox"]
    _, hrs, sp = _day(day_str)
    zen, az = sp["apparent_zenith"].to_numpy(), sp["azimuth"].to_numpy()
    # Direct light reaches the rows only when the sun is over the plane of the ground
    day_m = (sp["apparent_elevation"].to_numpy() >= DEFAULT_TRACKER.min_elevation) & (np.abs(compute_ideal_angle_unclamped(zen, az) - slope) < 89.0)
    fig = plt.figure(figsize=(15, 9.4))
    heading(fig, title, subtitle)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.22, 1], left=0.045, right=0.985, top=0.855, bottom=0.06, wspace=0.09, hspace=0.24)
    now = get_pvlib_solar_position(pd.DatetimeIndex([pd.Timestamp(f"{day_str} {clock}", tz=DEFAULT_SITE.timezone)]), DEFAULT_SITE)
    z1, a1 = now["apparent_zenith"].to_numpy(), now["azimuth"].to_numpy()
    sun = float(compute_ideal_angle_unclamped(z1, a1)[0])
    ax_ang, ax_sh = fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])
    size = {"width_m": DEFAULT_TRACKER.width_m, "pitch_m": DEFAULT_TRACKER.pitch_m, "cross_axis_tilt": slope}
    snap = int(clock[:2]) + int(clock[3:]) / 60.0
    for k, (method, color, label) in enumerate(((worse, OCHRE, labels[0]), (better, INDIGO, labels[1]))):
        angle, shade = method(zen, az), compute_shaded_fraction(method(zen, az), zen, az, **size)
        th1 = method(z1, a1)
        sh1 = float(compute_shaded_fraction(th1, z1, a1, **size)[0])
        ax = fig.add_subplot(gs[0, k])
        hillside(ax, float(th1[0]), sun, slope, sh1)
        ax.set_title(f"{label}", loc="left", fontsize=15, pad=20)
        ax.annotate(f"{clock}, row at {th1[0]:.0f}°, ".replace("-", "−") + (f"{100 * sh1:.0f}% of it in shade" if sh1 > 1e-3 else "no shade"), (0, 1), (0, 6),
                    xycoords="axes fraction", textcoords="offset points", fontsize=11.5, color=ASH)
        ax_ang.plot(hrs, angle, color=color, lw=2.2, label=label, zorder=2 + k)
        minutes, peak = int(np.sum(shade[day_m] > 1e-4)), 100 * shade[day_m].max()
        ax_sh.fill_between(hrs, 0, np.where(day_m, 100 * shade, 0), color=OCHRE_SOFT if k == 0 else INDIGO_SOFT, lw=0)
        ax_sh.plot(np.where(day_m, hrs, np.nan), 100 * shade, color=color, lw=2.2, label=f"{label}: " + (f"{minutes} minutes, up to {peak:.0f}%" if minutes else "none"), zorder=2 + k)
    for ax in (ax_ang, ax_sh):
        ax.axvline(snap, color=ASH, lw=1); hours(ax)
        ax.annotate(clock, (snap, 1), (4, -10), xycoords=("data", "axes fraction"), textcoords="offset points", fontsize=10, color=ASH)
    degrees(ax_ang); ax_sh.set_ylim(0, 108); ax_sh.set_yticks([0, 50, 100], ["0%", "50%", "100%"])
    panel(ax_ang, "Angle of the row, 20 March"); panel(ax_sh, "Part of the row in shade")
    ax_ang.legend(loc="lower right"); ax_sh.legend(loc="upper center")
    fig.savefig(FIG_DIR / name); plt.close(fig)


def _backtrack(slope: float):
    return lambda zen, az: np.asarray(compute_backtracking_angle(zen, az, gcr=DEFAULT_TRACKER.gcr, cross_axis_tilt=slope, max_angle=55.0,
                                                                 min_elevation=DEFAULT_TRACKER.min_elevation, clamp_sub_slope=slope != 0.0))


def make_e1_3_figure():
    """E1.3: Flat backtracking curves + 2D geometric ray-trace verification."""
    _comparison("e1_3_backtracking_flat_and_rays.png", "Backtracking on flat ground",
                "With a low sun, a row that faces it shades the next one. Turning back a little avoids it.", 0.0, "06:45",
                lambda zen, az: np.asarray(compute_true_tracking_angle(zen, az, max_angle=55.0)), _backtrack(0.0), ("Facing the sun", "Backtracking"))


def make_e1_4_figure():
    """E1.4: 10-deg sloped ground adaptation vs ignoring slope."""
    _comparison("e1_4_sloped_ground_comparison.png", "The same formula fails on a hillside",
                "10° slope down to the West. The usual formula assumes flat ground and shades the rows every morning; the one of this project uses the slope.",
                10.0, "07:15", _backtrack(0.0), _backtrack(10.0), ("Flat-ground formula", "Slope-aware formula"))


def build_notebook():
    """Create tracking/e1_solar_tracking.ipynb summarizing E1.1 - E1.4."""
    nb = {
        "nbformat": 4,
        "nbformat_minor": 5,
        "metadata": {
            "kernelspec": {"display_name": "Python 3", "language": "python", "name": "python3"},
            "language_info": {"name": "python", "version": "3.12"},
        },
        "cells": [
            {
                "cell_type": "markdown",
                "metadata": {},
                "source": [
                    "# Phase E1 — Solar Position, Backtracking & Sloped-Ground Adaptation\n\n",
                    "**Site Model:** Hypothetical `+10.0°` sloped HSAT site using the Yura / Arequipa, Peru climate (`16.268° S`, `71.686° W`, `2530 m`, `UTC-5`).\n\n",
                    "**Tracker:** Horizontal single-axis (HSAT), `axis_azimuth = 180°`, `axis_tilt = 0°`, `W = 2.28 m`, `P = 5.70 m` (`GCR = 0.40`), `max_angle = ±55°`, `cross_axis_tilt = +10.0°` (West-down slope).\n\n",
                    "**Sign convention:** `θ < 0°` = tilted East (morning), `θ = 0°` = horizontal, `θ > 0°` = tilted West (afternoon)."
                ],
            },
            {
                "cell_type": "code",
                "execution_count": None,
                "metadata": {},
                "outputs": [],
                "source": [
                    "import sys\n",
                    "from pathlib import Path\n",
                    "sys.path.insert(0, str(Path.cwd().parent))\n\n",
                    "import numpy as np\n",
                    "import pandas as pd\n",
                    "import pvlib\n",
                    "from IPython.display import Image, display\n\n",
                    "from tracking.solar_position import DEFAULT_SITE, REPRESENTATIVE_DAYS, get_pvlib_solar_position, get_noaa_solar_position\n",
                    "from tracking.target_angle import DEFAULT_TRACKER, compute_true_tracking_angle, compute_backtracking_angle, compute_ideal_angle_unclamped, compute_shaded_fraction\n",
                    "print('Site:', DEFAULT_SITE)\n",
                    "print('Tracker:', DEFAULT_TRACKER, 'GCR =', DEFAULT_TRACKER.gcr)\n",
                ],
            },
            {
                "cell_type": "markdown",
                "metadata": {},
                "source": ["## E1.1 — Solar Position & Southern Hemisphere Verification"],
            },
            {
                "cell_type": "code",
                "execution_count": None,
                "metadata": {},
                "outputs": [],
                "source": [
                    "yr = pd.date_range('2026-01-01 00:00', '2026-12-31 23:00', freq='1h', tz=DEFAULT_SITE.timezone)\n",
                    "sp_pv = get_pvlib_solar_position(yr, DEFAULT_SITE)\n",
                    "sp_no = get_noaa_solar_position(yr, DEFAULT_SITE)\n",
                    "m = sp_pv['apparent_elevation'] > 5.0\n",
                    "zen_mae = np.mean(np.abs(sp_pv.loc[m, 'apparent_zenith'] - sp_no.loc[m, 'apparent_zenith']))\n",
                    "az_diff = ((sp_pv.loc[m, 'azimuth'] - sp_no.loc[m, 'azimuth'] + 180) % 360) - 180\n",
                    "print(f'Full-year SPA vs NOAA cross-check (elev > 5 deg): Zenith MAE = {zen_mae:.4f} deg, Azimuth MAE = {np.mean(np.abs(az_diff)):.4f} deg')\n",
                    "display(Image(filename='figures/e1_1_solar_position_arequipa.png'))\n",
                ],
            },
            {
                "cell_type": "markdown",
                "metadata": {},
                "source": ["## E1.2 — Flat-Ground True Tracking Validation vs. `pvlib`"],
            },
            {
                "cell_type": "code",
                "execution_count": None,
                "metadata": {},
                "outputs": [],
                "source": [
                    "ours_true = compute_true_tracking_angle(sp_pv['apparent_zenith'], sp_pv['azimuth'], max_angle=55.0)\n",
                    "ref_true = pvlib.tracking.singleaxis(sp_pv['apparent_zenith'], sp_pv['azimuth'], axis_tilt=0, axis_azimuth=180, max_angle=55.0, backtrack=False)['tracker_theta'].to_numpy()\n",
                    "ok = np.isfinite(ours_true) & np.isfinite(ref_true)\n",
                    "print(f'Full-year True Tracking max |custom - pvlib| = {np.max(np.abs(ours_true[ok] - ref_true[ok])):.2e} deg')\n",
                    "display(Image(filename='figures/e1_2_true_tracking_validation.png'))\n",
                ],
            },
            {
                "cell_type": "markdown",
                "metadata": {},
                "source": ["## E1.3 — Flat-Ground Backtracking & Independent 2D Ray-Trace"],
            },
            {
                "cell_type": "code",
                "execution_count": None,
                "metadata": {},
                "outputs": [],
                "source": ["display(Image(filename='figures/e1_3_backtracking_flat_and_rays.png'))\n"],
            },
            {
                "cell_type": "markdown",
                "metadata": {},
                "source": ["## E1.4 — Sloped-Ground Adaptation (`+10°` Cross-Axis Slope) & Benefit Quantification"],
            },
            {
                "cell_type": "code",
                "execution_count": None,
                "metadata": {},
                "outputs": [],
                "source": [
                    "rows = []\n",
                    "for key, day_str in REPRESENTATIVE_DAYS.items():\n",
                    "    ts = pd.date_range(f'{day_str} 00:00', f'{day_str} 23:59', freq='1min', tz=DEFAULT_SITE.timezone)\n",
                    "    sp = get_pvlib_solar_position(ts, DEFAULT_SITE)\n",
                    "    sun = compute_ideal_angle_unclamped(sp['apparent_zenith'].to_numpy(), sp['azimuth'].to_numpy())\n",
                    "    day_m = (sp['apparent_elevation'].to_numpy() >= DEFAULT_TRACKER.min_elevation) & (np.abs(sun - 10.0) < 89.0)  # sun over the plane of the slope\n",
                    "    th_flat = compute_backtracking_angle(sp['apparent_zenith'], sp['azimuth'], gcr=0.40, cross_axis_tilt=0.0, max_angle=55.0, min_elevation=2.0)\n",
                    "    th_slp  = compute_backtracking_angle(sp['apparent_zenith'], sp['azimuth'], gcr=0.40, cross_axis_tilt=10.0, max_angle=55.0, min_elevation=2.0)\n",
                    "    sh_ign  = compute_shaded_fraction(th_flat[day_m], sp['apparent_zenith'].to_numpy()[day_m], sp['azimuth'].to_numpy()[day_m], cross_axis_tilt=10.0)\n",
                    "    sh_ok   = compute_shaded_fraction(th_slp[day_m],  sp['apparent_zenith'].to_numpy()[day_m], sp['azimuth'].to_numpy()[day_m], cross_axis_tilt=10.0)\n",
                    "    rows.append({\n",
                    "        'Day': day_str,\n",
                    "        'Shaded_min_if_slope_ignored': int(np.sum(sh_ign > 1e-4)),\n",
                    "        'Max_shade_pct_if_ignored': round(float(sh_ign.max() * 100), 1),\n",
                    "        'Shaded_min_slope_aware': int(np.sum(sh_ok > 1e-4)),\n",
                    "        'Max_angle_diff_deg': round(float(np.max(np.abs(th_slp[day_m] - th_flat[day_m]))), 1),\n",
                    "    })\n",
                    "display(pd.DataFrame(rows))\n",
                    "display(Image(filename='figures/e1_4_sloped_ground_comparison.png'))\n",
                ],
            },
        ],
    }
    nb_path = ROOT / "tracking" / "e1_solar_tracking.ipynb"
    nb_path.write_text(json.dumps(nb, indent=2), encoding="utf-8")
    return nb_path


def main(figures_only: bool = False):
    if figures_only:
        for make in (make_e1_1_figure, make_e1_2_figure, make_e1_3_figure, make_e1_4_figure):
            make()
        return
    print("Generating PLC lookup tables (1-minute resolution)...")
    df = build_plc_lookup_tables(
        REPRESENTATIVE_DAYS,
        DEFAULT_SITE,
        DEFAULT_TRACKER,
        step_minutes=1,
        csv_path=ROOT / "tracking" / "plc_angle_table.csv",
        st_path=ROOT / "tracking" / "plc_angle_table.st",
    )
    print(f"  Saved plc_angle_table.csv ({len(df)} rows) and plc_angle_table.st")

    print("Generating E1 figures...")
    make_e1_1_figure()
    make_e1_2_figure()
    make_e1_3_figure()
    make_e1_4_figure()
    print(f"  Saved 4 figures to {FIG_DIR}")

    nb_path = build_notebook()
    print(f"  Created notebook {nb_path}")

    # Print summary metrics for all 4 seasonal days on +10 deg slope
    print("\n=== E1.4 Sloped-Ground (+10 deg) Benefit Summary ===")
    for key, day_str in REPRESENTATIVE_DAYS.items():
        ts = pd.date_range(f"{day_str} 00:00", f"{day_str} 23:59", freq="1min", tz=DEFAULT_SITE.timezone)
        sp = get_pvlib_solar_position(ts, DEFAULT_SITE)
        sun = np.asarray(compute_ideal_angle_unclamped(sp["apparent_zenith"].to_numpy(), sp["azimuth"].to_numpy()))
        day_m = (sp["apparent_elevation"].to_numpy() >= DEFAULT_TRACKER.min_elevation) & (np.abs(sun - 10.0) < 89.0)
        th_flat = compute_backtracking_angle(
            sp["apparent_zenith"], sp["azimuth"], gcr=0.40, cross_axis_tilt=0.0, max_angle=55.0, min_elevation=2.0
        )
        th_slp = compute_backtracking_angle(
            sp["apparent_zenith"], sp["azimuth"], gcr=0.40, cross_axis_tilt=10.0, max_angle=55.0, min_elevation=2.0
        )
        sh_ign = compute_shaded_fraction(
            th_flat[day_m], sp["apparent_zenith"].to_numpy()[day_m], sp["azimuth"].to_numpy()[day_m], cross_axis_tilt=10.0
        )
        sh_ok = compute_shaded_fraction(
            th_slp[day_m], sp["apparent_zenith"].to_numpy()[day_m], sp["azimuth"].to_numpy()[day_m], cross_axis_tilt=10.0
        )
        print(
            f"  {day_str} ({key:12s}): slope ignored -> {int(np.sum(sh_ign > 1e-4)):3d} min shaded "
            f"(max {sh_ign.max()*100:4.1f}%) | slope-aware -> {int(np.sum(sh_ok > 1e-4))} min shaded "
            f"| max |Δθ| = {np.max(np.abs(th_slp[day_m] - th_flat[day_m])):4.1f}°"
        )


if __name__ == "__main__":
    main("--figures-only" in sys.argv)
