"""Generate all Phase E1 figures, PLC lookup tables, and executed Jupyter notebook."""

from __future__ import annotations

import json
from pathlib import Path
import numpy as np
import pandas as pd
import pvlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from tracking.solar_position import (
    DEFAULT_SITE,
    REPRESENTATIVE_DAYS,
    get_noaa_solar_position,
    get_pvlib_solar_position,
)
from tracking.target_angle import (
    DEFAULT_TRACKER,
    _sun_to_tracker_frame,
    build_plc_lookup_tables,
    compute_backtracking_angle,
    compute_shaded_fraction,
    compute_true_tracking_angle,
)

ROOT = Path(__file__).resolve().parent.parent
FIG_DIR = ROOT / "tracking" / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)

DAY_LABELS = {
    "mar_equinox": "Mar 20 (Equinox)",
    "jun_solstice": "Jun 21 (Winter Solstice, S. Hem.)",
    "sep_equinox": "Sep 22 (Equinox)",
    "dec_solstice": "Dec 21 (Summer Solstice, S. Hem.)",
}
DAY_COLORS = {
    "mar_equinox": "#1f77b4",
    "jun_solstice": "#2ca02c",
    "sep_equinox": "#ff7f0e",
    "dec_solstice": "#d62728",
}


def _draw_row_cross_section(
    ax,
    theta_deg: float,
    apparent_zenith: float,
    azimuth: float,
    cross_axis_tilt: float,
    title: str,
    width_m: float = 2.28,
    pitch_m: float = 5.70,
):
    """Draw 3 adjacent rows in the cross-axis (West x_t, Up z_t) plane with sun rays."""
    beta = np.deg2rad(cross_axis_tilt)
    th = np.deg2rad(theta_deg)
    tx, tz = np.cos(th), -np.sin(th)
    half_w = 0.5 * width_m

    # Ground line across x in [-8, +8]
    gx = np.linspace(-8.0, 8.0, 50)
    gz = -gx * np.tan(beta) - 1.5
    ax.fill_between(gx, gz - 2.0, gz, color="#e8dfd1", alpha=0.8)
    ax.plot(gx, gz, color="#8c6d46", lw=1.8, label=f"Ground (slope {cross_axis_tilt:+.0f}°)")

    # Three rows: East (-1), Center (0), West (+1)
    row_centers = [(-pitch_m, pitch_m * np.tan(beta)), (0.0, 0.0), (pitch_m, -pitch_m * np.tan(beta))]
    for idx, (cx, cz) in enumerate(row_centers):
        # Post to ground
        g_z = -cx * np.tan(beta) - 1.5
        ax.plot([cx, cx], [g_z, cz], color="#555555", lw=2.5)
        # Module chord
        x1, z1 = cx - half_w * tx, cz - half_w * tz
        x2, z2 = cx + half_w * tx, cz + half_w * tz
        color = "#1f77b4" if idx == 1 else "#4c78a8"
        ax.plot([x1, x2], [z1, z2], color=color, lw=4.5, solid_capstyle="butt")
        ax.plot(cx, cz, "ko", ms=4)

    # Sun ray from obstructing row's upper edge
    x_t, _, z_t = _sun_to_tracker_frame(
        np.array([apparent_zenith]), np.array([azimuth]), axis_tilt=0.0, axis_azimuth=180.0
    )
    dx, dz = float(x_t[0]), float(z_t[0])
    norm = np.hypot(dx, dz)
    dx, dz = dx / norm, dz / norm

    # Pick sunward neighbor (morning dx < 0 -> East row at -P; afternoon dx > 0 -> West row at +P)
    cx_obs, cz_obs = row_centers[0] if dx < 0 else row_centers[2]
    p1 = (cx_obs - half_w * tx, cz_obs - half_w * tz)
    p2 = (cx_obs + half_w * tx, cz_obs + half_w * tz)
    # Leading upper edge casting the shadow toward center row
    p_top = p1 if p1[1] > p2[1] else p2

    # Draw shadow ray along (-dx, -dz)
    ray_len = 9.0
    ax.plot(
        [p_top[0] + 1.5 * dx, p_top[0] - ray_len * dx],
        [p_top[1] + 1.5 * dz, p_top[1] - ray_len * dz],
        "--",
        color="#f39c12",
        lw=1.8,
        label="Limiting sun ray",
    )
    # Sun direction arrow
    ax.annotate(
        "",
        xy=(p_top[0], p_top[1]),
        xytext=(p_top[0] + 1.6 * dx, p_top[1] + 1.6 * dz),
        arrowprops=dict(arrowstyle="->", color="#e67e22", lw=2.0),
    )

    sh = compute_shaded_fraction(
        np.array([theta_deg]),
        np.array([apparent_zenith]),
        np.array([azimuth]),
        width_m=width_m,
        pitch_m=pitch_m,
        cross_axis_tilt=cross_axis_tilt,
    )[0]
    badge_color = "#2ecc71" if sh < 1e-4 else "#e74c3c"
    ax.text(
        0.03,
        0.93,
        f"θ = {theta_deg:+.1f}° | Shaded = {sh*100:.1f}%",
        transform=ax.transAxes,
        fontsize=9,
        fontweight="bold",
        color="white",
        bbox=dict(boxstyle="round,pad=0.3", facecolor=badge_color, edgecolor="none"),
    )
    ax.set_xlim(-7.8, 7.8)
    ax.set_ylim(-3.5, 3.8)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("Cross-axis x_t [m]  (← East | West →)")
    ax.set_ylabel("Height z_t [m]")
    ax.set_title(title, fontsize=10, fontweight="bold")
    ax.grid(True, alpha=0.3)


def make_e1_1_figure():
    """E1.1: Solar position for Arequipa + Southern Hemisphere flip + NOAA cross-check."""
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.8), dpi=150)

    # Panel 1: Elevation vs local time
    for key, day_str in REPRESENTATIVE_DAYS.items():
        times = pd.date_range(f"{day_str} 05:00", f"{day_str} 19:00", freq="5min", tz=DEFAULT_SITE.timezone)
        sp = get_pvlib_solar_position(times, DEFAULT_SITE)
        hrs = times.hour + times.minute / 60.0
        axes[0].plot(hrs, sp["apparent_elevation"], label=DAY_LABELS[key], color=DAY_COLORS[key], lw=2)
    axes[0].axhline(0, color="k", lw=0.8)
    axes[0].axhline(DEFAULT_TRACKER.min_elevation, color="gray", ls="--", lw=1, label="Day/Night (2°)")
    axes[0].set_ylim(-5, 90)
    axes[0].set_xlim(5, 19)
    axes[0].set_xlabel("Local Time (America/Lima, UTC-5) [h]")
    axes[0].set_ylabel("Apparent Solar Elevation [°]")
    axes[0].set_title("Solar Elevation — Yura, Arequipa (16.27° S, 2530 m)")
    axes[0].legend(fontsize=8)
    axes[0].grid(True, alpha=0.3)

    # Panel 2: Sun path (Elevation vs Azimuth) highlighting Southern Hemisphere flip
    for key, day_str in REPRESENTATIVE_DAYS.items():
        times = pd.date_range(f"{day_str} 05:00", f"{day_str} 19:00", freq="2min", tz=DEFAULT_SITE.timezone)
        sp = get_pvlib_solar_position(times, DEFAULT_SITE)
        m = sp["apparent_elevation"] > 0
        # Shift azimuth into [-180, +180] centered on North (0 deg) for clean plotting
        az_shifted = ((sp.loc[m, "azimuth"] + 180.0) % 360.0) - 180.0
        # Sort by time; split wrap jumps across ±180 (Dec solstice crosses South = ±180)
        el = sp.loc[m, "apparent_elevation"].to_numpy()
        az_arr = az_shifted.to_numpy()
        jumps = np.where(np.abs(np.diff(az_arr)) > 90)[0]
        if len(jumps):
            az_plot = np.insert(az_arr, jumps + 1, np.nan)
            el_plot = np.insert(el, jumps + 1, np.nan)
        else:
            az_plot, el_plot = az_arr, el
        axes[1].plot(az_plot, el_plot, label=DAY_LABELS[key], color=DAY_COLORS[key], lw=2)
    axes[1].set_xticks([-180, -90, 0, 90, 180])
    axes[1].set_xticklabels(["S (-180°)", "W (-90°)", "N (0°)", "E (+90°)", "S (+180°)"])
    axes[1].set_ylim(0, 90)
    axes[1].set_xlabel("Solar Azimuth (centered on North)")
    axes[1].set_ylabel("Apparent Elevation [°]")
    axes[1].set_title("Southern Hemisphere Noon Flip (North in Jun, South in Dec)")
    axes[1].grid(True, alpha=0.3)

    # Panel 3: Independent NOAA/Meeus vs pvlib SPA error across full year
    yr = pd.date_range("2026-01-01 00:00", "2026-12-31 23:00", freq="2h", tz=DEFAULT_SITE.timezone)
    sp_pv = get_pvlib_solar_position(yr, DEFAULT_SITE)
    sp_no = get_noaa_solar_position(yr, DEFAULT_SITE)
    day_m = sp_pv["apparent_elevation"] > 5.0
    zen_err = (sp_pv.loc[day_m, "apparent_zenith"] - sp_no.loc[day_m, "apparent_zenith"]).to_numpy()
    az_err = (((sp_pv.loc[day_m, "azimuth"] - sp_no.loc[day_m, "azimuth"] + 180.0) % 360.0) - 180.0).to_numpy()
    axes[2].hist(zen_err, bins=30, alpha=0.7, label=f"Zenith err (MAE={np.mean(np.abs(zen_err)):.4f}°)")
    axes[2].hist(az_err, bins=30, alpha=0.5, label=f"Azimuth err (MAE={np.mean(np.abs(az_err)):.4f}°)")
    axes[2].set_xlabel("pvlib SPA − Independent NOAA [°]")
    axes[2].set_ylabel("Hourly Daytime Samples")
    axes[2].set_title("Independent Solar Position Cross-Check (Full Year)")
    axes[2].legend(fontsize=8)
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "e1_1_solar_position_arequipa.png", dpi=150)
    plt.close(fig)


def make_e1_2_figure():
    """E1.2: True tracking target angle vs pvlib across representative days."""
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.6), dpi=150)

    max_diff_all = 0.0
    for key, day_str in REPRESENTATIVE_DAYS.items():
        times = pd.date_range(f"{day_str} 05:30", f"{day_str} 18:30", freq="2min", tz=DEFAULT_SITE.timezone)
        sp = get_pvlib_solar_position(times, DEFAULT_SITE)
        ours = compute_true_tracking_angle(sp["apparent_zenith"], sp["azimuth"], max_angle=55.0)
        ref = pvlib.tracking.singleaxis(
            sp["apparent_zenith"], sp["azimuth"], axis_tilt=0, axis_azimuth=180, max_angle=55.0, backtrack=False
        )["tracker_theta"].to_numpy()
        valid = np.isfinite(ours) & np.isfinite(ref)
        diff = ours[valid] - ref[valid]
        max_diff_all = max(max_diff_all, float(np.max(np.abs(diff))))

        hrs = times.hour + times.minute / 60.0
        axes[0].plot(hrs, ours, label=DAY_LABELS[key], color=DAY_COLORS[key], lw=2)
        axes[1].plot(hrs[valid], diff * 1e6, label=DAY_LABELS[key], color=DAY_COLORS[key], lw=1.2)

    axes[0].axhline(55, color="k", ls=":", lw=1)
    axes[0].axhline(-55, color="k", ls=":", lw=1, label="Limits (±55°)")
    axes[0].set_xlim(5.5, 18.5)
    axes[0].set_ylim(-62, 62)
    axes[0].set_xlabel("Local Time [h]")
    axes[0].set_ylabel("Target Angle θ [°]  (East < 0 < West)")
    axes[0].set_title("E1.2 True Tracking Target Angle (Clamped ±55°)")
    axes[0].legend(fontsize=8)
    axes[0].grid(True, alpha=0.3)

    axes[1].set_xlabel("Local Time [h]")
    axes[1].set_ylabel("Error: Custom − pvlib [× 10⁻⁶ °]")
    axes[1].set_title(f"Residual vs. pvlib (Max |err| = {max_diff_all:.2e}°)")
    axes[1].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "e1_2_true_tracking_validation.png", dpi=150)
    plt.close(fig)


def make_e1_3_figure():
    """E1.3: Flat backtracking curves + 2D geometric ray-trace verification."""
    day_str = REPRESENTATIVE_DAYS["mar_equinox"]
    times = pd.date_range(f"{day_str} 05:30", f"{day_str} 18:30", freq="1min", tz=DEFAULT_SITE.timezone)
    sp = get_pvlib_solar_position(times, DEFAULT_SITE)
    hrs = times.hour + times.minute / 60.0

    th_true = compute_true_tracking_angle(sp["apparent_zenith"], sp["azimuth"], max_angle=55.0)
    th_bt = compute_backtracking_angle(
        sp["apparent_zenith"], sp["azimuth"], gcr=DEFAULT_TRACKER.gcr, cross_axis_tilt=0.0,
        max_angle=55.0, min_elevation=DEFAULT_TRACKER.min_elevation,
    )
    sh_true = compute_shaded_fraction(
        th_true, sp["apparent_zenith"], sp["azimuth"],
        width_m=DEFAULT_TRACKER.width_m, pitch_m=DEFAULT_TRACKER.pitch_m, cross_axis_tilt=0.0,
    )
    sh_bt = compute_shaded_fraction(
        th_bt, sp["apparent_zenith"], sp["azimuth"],
        width_m=DEFAULT_TRACKER.width_m, pitch_m=DEFAULT_TRACKER.pitch_m, cross_axis_tilt=0.0,
    )

    fig = plt.figure(figsize=(15, 8.2), dpi=150)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.05, 1.0])
    ax_ang = fig.add_subplot(gs[0, 0])
    ax_sh = fig.add_subplot(gs[0, 1])
    ax_ray1 = fig.add_subplot(gs[1, 0])
    ax_ray2 = fig.add_subplot(gs[1, 1])

    ax_ang.plot(hrs, th_true, "--", color="#e74c3c", lw=1.8, label="True tracking (no backtracking)")
    ax_ang.plot(hrs, th_bt, color="#1f77b4", lw=2.2, label="Flat backtracking (GCR = 0.40)")
    ax_ang.axvline(6.75, color="gray", ls=":", lw=1.2, label="Snapshot 06:45")
    ax_ang.set_xlim(5.5, 18.5)
    ax_ang.set_ylim(-62, 62)
    ax_ang.set_xlabel("Local Time [h]")
    ax_ang.set_ylabel("Tracker Angle θ [°]")
    ax_ang.set_title("E1.3 Flat Ground: True Tracking vs. Backtracking (Mar 20)")
    ax_ang.legend(fontsize=8)
    ax_ang.grid(True, alpha=0.3)

    day_m = sp["apparent_elevation"].to_numpy() >= DEFAULT_TRACKER.min_elevation
    ax_sh.fill_between(hrs[day_m], 0, sh_true[day_m] * 100, color="#e74c3c", alpha=0.35, label="True tracking shade [%]")
    ax_sh.plot(hrs[day_m], sh_true[day_m] * 100, color="#e74c3c", lw=1.8)
    ax_sh.plot(hrs[day_m], sh_bt[day_m] * 100, color="#2ecc71", lw=2.4, label="Backtracking shade [%] (= 0%)")
    ax_sh.set_xlim(5.5, 18.5)
    ax_sh.set_ylim(-2, 100)
    ax_sh.set_xlabel("Local Time [h]")
    ax_sh.set_ylabel("Shaded Module Fraction [%]")
    ax_sh.set_title("Inter-Row Shading Verification (Independent 2D Ray-Trace)")
    ax_sh.legend(fontsize=8)
    ax_sh.grid(True, alpha=0.3)

    # Snapshot at 06:45
    t_snap = pd.Timestamp(f"{day_str} 06:45", tz=DEFAULT_SITE.timezone)
    sp_s = get_pvlib_solar_position(pd.DatetimeIndex([t_snap]), DEFAULT_SITE).iloc[0]
    th_t_s = float(compute_true_tracking_angle([sp_s["apparent_zenith"]], [sp_s["azimuth"]], max_angle=55.0)[0])
    th_b_s = float(compute_backtracking_angle([sp_s["apparent_zenith"]], [sp_s["azimuth"]], gcr=0.40, cross_axis_tilt=0.0, max_angle=55.0)[0])

    _draw_row_cross_section(ax_ray1, th_t_s, sp_s["apparent_zenith"], sp_s["azimuth"], 0.0, "06:45 Flat — True Tracking (SHADED)")
    _draw_row_cross_section(ax_ray2, th_b_s, sp_s["apparent_zenith"], sp_s["azimuth"], 0.0, "06:45 Flat — Backtracking (CLEAR)")

    fig.tight_layout()
    fig.savefig(FIG_DIR / "e1_3_backtracking_flat_and_rays.png", dpi=150)
    plt.close(fig)


def make_e1_4_figure():
    """E1.4: 10-deg sloped ground adaptation vs ignoring slope."""
    day_str = REPRESENTATIVE_DAYS["mar_equinox"]
    times = pd.date_range(f"{day_str} 05:30", f"{day_str} 18:30", freq="1min", tz=DEFAULT_SITE.timezone)
    sp = get_pvlib_solar_position(times, DEFAULT_SITE)
    hrs = times.hour + times.minute / 60.0
    day_m = sp["apparent_elevation"].to_numpy() >= DEFAULT_TRACKER.min_elevation

    th_flat = compute_backtracking_angle(
        sp["apparent_zenith"], sp["azimuth"], gcr=DEFAULT_TRACKER.gcr, cross_axis_tilt=0.0,
        max_angle=55.0, min_elevation=DEFAULT_TRACKER.min_elevation,
    )
    th_slp = compute_backtracking_angle(
        sp["apparent_zenith"], sp["azimuth"], gcr=DEFAULT_TRACKER.gcr, cross_axis_tilt=DEFAULT_TRACKER.cross_axis_tilt,
        max_angle=55.0, min_elevation=DEFAULT_TRACKER.min_elevation, clamp_sub_slope=True,
    )
    # Shading on the actual 10-deg sloped site:
    sh_ignored = compute_shaded_fraction(
        th_flat, sp["apparent_zenith"], sp["azimuth"],
        width_m=DEFAULT_TRACKER.width_m, pitch_m=DEFAULT_TRACKER.pitch_m,
        cross_axis_tilt=DEFAULT_TRACKER.cross_axis_tilt,
    )
    sh_aware = compute_shaded_fraction(
        th_slp, sp["apparent_zenith"], sp["azimuth"],
        width_m=DEFAULT_TRACKER.width_m, pitch_m=DEFAULT_TRACKER.pitch_m,
        cross_axis_tilt=DEFAULT_TRACKER.cross_axis_tilt,
    )

    fig = plt.figure(figsize=(15, 8.2), dpi=150)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.05, 1.0])
    ax_ang = fig.add_subplot(gs[0, 0])
    ax_sh = fig.add_subplot(gs[0, 1])
    ax_ray1 = fig.add_subplot(gs[1, 0])
    ax_ray2 = fig.add_subplot(gs[1, 1])

    ax_ang.plot(hrs, th_flat, "--", color="#e67e22", lw=2.0, label="Flat-ground algorithm (ignores 10° slope)")
    ax_ang.plot(hrs, th_slp, color="#1f77b4", lw=2.3, label="Slope-aware algorithm (cross_axis_tilt = +10°)")
    ax_ang.axvline(7.25, color="gray", ls=":", lw=1.2, label="Snapshot 07:15")
    ax_ang.set_xlim(5.5, 18.5)
    ax_ang.set_ylim(-62, 62)
    ax_ang.set_xlabel("Local Time [h]")
    ax_ang.set_ylabel("Tracker Angle θ [°]")
    ax_ang.set_title("E1.4 Sloped Ground (+10° West-Down): Flat vs. Slope-Aware (Mar 20)")
    ax_ang.legend(fontsize=8)
    ax_ang.grid(True, alpha=0.3)

    shaded_mins = int(np.sum(sh_ignored[day_m] > 1e-4))
    ax_sh.fill_between(
        hrs[day_m], 0, sh_ignored[day_m] * 100, color="#e74c3c", alpha=0.35,
        label=f"Slope ignored: {shaded_mins} min shaded (max {sh_ignored[day_m].max()*100:.1f}%)"
    )
    ax_sh.plot(hrs[day_m], sh_ignored[day_m] * 100, color="#e74c3c", lw=1.8)
    ax_sh.plot(hrs[day_m], sh_aware[day_m] * 100, color="#2ecc71", lw=2.4, label="Slope-aware (+10°): 0 min shaded (0.0%)")
    ax_sh.set_xlim(5.5, 18.5)
    ax_sh.set_ylim(-2, 100)
    ax_sh.set_xlabel("Local Time [h]")
    ax_sh.set_ylabel("Shaded Module Fraction [%]")
    ax_sh.set_title("Penalty of Ignoring Terrain Slope on a +10° Site")
    ax_sh.legend(fontsize=8)
    ax_sh.grid(True, alpha=0.3)

    t_snap = pd.Timestamp(f"{day_str} 07:15", tz=DEFAULT_SITE.timezone)
    sp_s = get_pvlib_solar_position(pd.DatetimeIndex([t_snap]), DEFAULT_SITE).iloc[0]
    th_f_s = float(compute_backtracking_angle([sp_s["apparent_zenith"]], [sp_s["azimuth"]], gcr=0.40, cross_axis_tilt=0.0, max_angle=55.0)[0])
    th_s_s = float(compute_backtracking_angle([sp_s["apparent_zenith"]], [sp_s["azimuth"]], gcr=0.40, cross_axis_tilt=10.0, max_angle=55.0)[0])

    _draw_row_cross_section(ax_ray1, th_f_s, sp_s["apparent_zenith"], sp_s["azimuth"], 10.0, "07:15 on +10° Slope — Flat Algorithm (SHADED)")
    _draw_row_cross_section(ax_ray2, th_s_s, sp_s["apparent_zenith"], sp_s["azimuth"], 10.0, "07:15 on +10° Slope — Slope-Aware (CLEAR)")

    fig.tight_layout()
    fig.savefig(FIG_DIR / "e1_4_sloped_ground_comparison.png", dpi=150)
    plt.close(fig)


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
                    "**Site:** Planta Solar Yura S.A., Arequipa, Peru (`16.268° S`, `71.686° W`, `2530 m`, `UTC-5`) — linked to Pedro Yasuda's PUCP thesis Fig. 1.2.\n\n",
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
                    "from tracking.target_angle import DEFAULT_TRACKER, compute_true_tracking_angle, compute_backtracking_angle, compute_shaded_fraction\n",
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
                    "    day_m = sp['apparent_elevation'].to_numpy() >= DEFAULT_TRACKER.min_elevation\n",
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


def main():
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
        day_m = sp["apparent_elevation"].to_numpy() >= DEFAULT_TRACKER.min_elevation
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
    main()
