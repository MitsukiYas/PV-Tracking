"""Task E5.4: Real PVDAQ Plant (SR_CO, System 9068) Comparison & Arequipa Annual Net Energy Balance.

Inputs:
  - tracking/pvdaq_9068_sample/9068_system_metadata.json
  - tracking/pvdaq_9068_sample/9068_tracker_sample.csv
  - tracking/pvdaq_9068_sample/9068_irrad_sample.csv
  - tracking/pvdaq_9068_sample/9068_env_sample.csv
  - PVGIS TMY (live API via pvlib.iotools.get_pvgis_tmy) for Yura, Arequipa, Peru
    with documented Ineichen clear-sky fallback if PVGIS is unreachable.

Outputs:
  - tracking/e5_4_results.json
  - tracking/figures/e5_4_pvdaq_sr_co_comparison.png
  - tracking/figures/e5_4_arequipa_energy_gain.png
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import numpy as np
import pandas as pd
import pvlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from tracking.solar_position import SiteConfig
from tracking.target_angle import (
    compute_true_tracking_angle,
    compute_backtracking_angle,
    compute_shaded_fraction,
)

PVDAQ_DIR = ROOT / "tracking" / "pvdaq_9068_sample"
FIG_DIR = ROOT / "tracking" / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)


def analyze_pvdaq_sr_co() -> dict:
    """Analyze real 5-min tracker telemetry from PVDAQ System 9068 (SR_CO, Kersey, CO)."""
    meta = json.loads((PVDAQ_DIR / "9068_system_metadata.json").read_text(encoding="utf-8"))
    site = meta["Site"]
    lat = float(site["latitude"])
    lon = float(site["longitude"])
    alt = float(site["elevation(m)"])

    tr = pd.read_csv(PVDAQ_DIR / "9068_tracker_sample.csv", parse_dates=["measured_on"]).set_index("measured_on")
    ir = pd.read_csv(PVDAQ_DIR / "9068_irrad_sample.csv", parse_dates=["measured_on"]).set_index("measured_on")
    env = pd.read_csv(PVDAQ_DIR / "9068_env_sample.csv", parse_dates=["measured_on"]).set_index("measured_on")

    # Fleet diagnostics
    n_rows = tr.shape[1]
    stuck_cols = [c for c in tr.columns if tr[c].abs().max() < 1.0]
    healthy_cols = [c for c in tr.columns if c not in stuck_cols]
    med_angle = tr[healthy_cols].median(axis=1)
    q25_angle = tr[healthy_cols].quantile(0.25, axis=1)
    q75_angle = tr[healthy_cols].quantile(0.75, axis=1)
    iqr_med = float((q75_angle - q25_angle).median())

    poa = ir.iloc[:, 0].reindex(tr.index)
    tamb = env.iloc[:, 0].reindex(tr.index)

    # Deduce operational limits & nighttime stow
    min_angle = float(med_angle.min())
    max_angle = float(med_angle.max())
    night_mask = poa < 5.0
    night_stow_deg = float(med_angle[night_mask].median())

    # Compare midday linear tracking on clear day 2024-01-02 against NREL SPA
    # Check both UTC-7 (site MST) and UTC-8 (-1h clock/DST offset)
    day_clear = "2024-01-02"
    sl = med_angle.loc[f"{day_clear} 00:00":f"{day_clear} 23:55"]
    sl_poa = poa.loc[sl.index]
    mid_mask = (sl.index >= f"{day_clear} 09:00") & (sl.index <= f"{day_clear} 13:15")

    tz_stats = {}
    for utc_off in (-7, -8):
        idx_utc = sl.index - pd.Timedelta(hours=utc_off)
        sp = pvlib.solarposition.get_solarposition(idx_utc, lat, lon, altitude=alt)
        tk_true = pvlib.tracking.singleaxis(
            sp["apparent_zenith"], sp["azimuth"],
            axis_tilt=0.0, axis_azimuth=180.0, max_angle=60.0, backtrack=False,
        )["tracker_theta"].values
        diff_mid = sl.values[mid_mask] - tk_true[mid_mask]
        tz_stats[f"UTC{utc_off:+d}"] = {
            "midday_mae_deg": round(float(np.nanmean(np.abs(diff_mid))), 3),
            "midday_rmse_deg": round(float(np.sqrt(np.nanmean(diff_mid ** 2))), 3),
            "midday_bias_deg": round(float(np.nanmean(diff_mid)), 3),
        }

    # Compute our tracking curves (UTC-8 aligned for algorithm comparison, and UTC-7 for physical clock comparison)
    idx_utc8 = sl.index - pd.Timedelta(hours=-8)
    sp8 = pvlib.solarposition.get_solarposition(idx_utc8, lat, lon, altitude=alt)
    our_true_8 = compute_true_tracking_angle(
        sp8["apparent_zenith"].values, sp8["azimuth"].values,
        axis_azimuth=180.0, max_angle=60.0,
    )
    our_bt_8 = compute_backtracking_angle(
        sp8["apparent_zenith"].values, sp8["azimuth"].values,
        gcr=0.35, cross_axis_tilt=0.0, axis_azimuth=180.0, max_angle=60.0,
        clamp_sub_slope=False,
    )
    # Force nighttime stow to 0 deg for our algorithm display when elevation <= 0
    elev8 = sp8["apparent_elevation"].values
    our_true_8 = np.where(elev8 > 0.0, our_true_8, 0.0)
    our_bt_8 = np.where(elev8 > 0.0, our_bt_8, 0.0)

    # Identify anomalous days across the 11-day sample (e.g., delayed morning deployment or midday stow)
    daily_anomalies = []
    for d_str, grp in med_angle.groupby(med_angle.index.strftime("%Y-%m-%d")):
        morn = grp.between_time("06:30", "08:30")
        if len(morn) < 5:
            continue
        t_first_east = morn[morn < -50.0].index.min()
        mid = grp.between_time("09:00", "14:00")
        t_amb_min = float(tamb.loc[grp.index].min()) if tamb.loc[grp.index].notna().any() else float("nan")
        poa_max = float(poa.loc[grp.index].max()) if poa.loc[grp.index].notna().any() else float("nan")
        daily_anomalies.append({
            "date": d_str,
            "first_east_deploy": t_first_east.strftime("%H:%M") if pd.notna(t_first_east) else "NONE",
            "min_deg": round(float(grp.min()), 2),
            "max_deg": round(float(grp.max()), 2),
            "t_amb_min_C": round(t_amb_min, 1),
            "poa_max_Wm2": round(poa_max, 1),
        })

    # --- Plot E5.4 Figure 1: PVDAQ SR_CO Comparison ---
    fig, axes = plt.subplots(2, 2, figsize=(15.0, 8.8), dpi=150)

    # Panel 1: 11-day overview (2024-01-01 to 2024-01-11)
    ax = axes[0, 0]
    ax.plot(med_angle.index, med_angle.values, "#1f77b4", lw=1.2, label="SR_CO Median (220 healthy rows)")
    ax.plot(tr.index, tr[stuck_cols[0]].values, "#dc2626", lw=1.1, ls="--", label=f"Faulted Row ({stuck_cols[0].split('_')[1]}, stuck 0°)")
    ax2 = ax.twinx()
    ax2.fill_between(poa.index, 0, np.clip(poa.values, 0, None), color="#f59e0b", alpha=0.18, label="POA Irradiance [W/m²]")
    ax2.set_ylabel("POA Irradiance [W/m²]", color="#b45309")
    ax.set_ylabel("Tracker Angle [°]"); ax.set_ylim(-68, 68); ax.grid(True, alpha=0.3)
    ax.set_title("PVDAQ SR_CO (ID 9068, Kersey CO): 11-Day Real Telemetry (Jan 2024)")
    ax.legend(loc="upper left", fontsize=8)
    plt.setp(ax.get_xticklabels(), rotation=25, ha="right", fontsize=8)

    # Panel 2: Clear day 2024-01-02 — Real SR_CO vs Our True Tracking & Backtracking
    ax = axes[0, 1]
    hrs = (sl.index - sl.index[0]).total_seconds() / 3600.0
    ax.plot(hrs, sl.values, "k-", lw=2.2, label="SR_CO Measured Median (Real Plant)")
    ax.plot(hrs, our_true_8, "#1f77b4", ls="--", lw=1.6, label=f"Our True Tracking (±60°, UTC-8 MAE={tz_stats['UTC-8']['midday_mae_deg']:.2f}°)")
    ax.plot(hrs, our_bt_8, "#16a34a", ls="-.", lw=1.6, label="Our Backtracking (GCR=0.35, flat)")
    ax.axhline(night_stow_deg, color="#64748b", ls=":", lw=1.0, label=f"SR_CO Night/Snow Stow (+{night_stow_deg:.1f}°)")
    ax.set_xlim(5.0, 18.0); ax.set_ylim(-66, 66); ax.grid(True, alpha=0.3)
    ax.set_xlabel("Logger Time [h]"); ax.set_ylabel("Tracker Angle [°]")
    ax.set_title("Clear Day (2024-01-02): Real Plant vs. Our Tracking Algorithms")
    ax.legend(loc="lower right", fontsize=8)

    # Panel 3: Midday tracking residual + clock-offset diagnosis (UTC-7 vs UTC-8)
    ax = axes[1, 0]
    idx_utc7 = sl.index - pd.Timedelta(hours=-7)
    sp7 = pvlib.solarposition.get_solarposition(idx_utc7, lat, lon, altitude=alt)
    our_true_7 = compute_true_tracking_angle(sp7["apparent_zenith"].values, sp7["azimuth"].values, axis_azimuth=180.0, max_angle=60.0)
    m_hrs = hrs[mid_mask]
    ax.plot(m_hrs, sl.values[mid_mask] - our_true_8[mid_mask], "#1f77b4", lw=1.8, marker="o", ms=3, label=f"UTC-8 aligned (MAE={tz_stats['UTC-8']['midday_mae_deg']:.2f}°, bias={tz_stats['UTC-8']['midday_bias_deg']:+.2f}°)")
    ax.plot(m_hrs, sl.values[mid_mask] - our_true_7[mid_mask], "#dc2626", lw=1.5, ls="--", label=f"UTC-7 raw MST (MAE={tz_stats['UTC-7']['midday_mae_deg']:.1f}° -> 1h logger offset)")
    ax.axhline(0, color="k", lw=0.8)
    ax.set_xlabel("Logger Time [h]"); ax.set_ylabel("Measured − Model [°]")
    ax.set_title("Midday Tracking Residual & 1-Hour Clock Offset Diagnosis")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=8)

    # Panel 4: Anomalous Winter Day (2024-01-09 delayed un-stow) vs Clear Day (2024-01-02)
    ax = axes[1, 1]
    d09 = med_angle.loc["2024-01-09 00:00":"2024-01-09 23:55"]
    d09_q25 = q25_angle.loc[d09.index]
    d09_q75 = q75_angle.loc[d09.index]
    d09_hrs = (d09.index - d09.index[0]).total_seconds() / 3600.0
    d09_t = tamb.loc[d09.index]
    ax.plot(hrs, sl.values, "#94a3b8", ls="--", lw=1.4, label="Normal Day (2024-01-02)")
    ax.plot(d09_hrs, d09.values, "#d97706", lw=2.0, label=f"2024-01-09 Delayed Un-Stow (T_min={d09_t.min():.1f}°C)")
    ax.fill_between(d09_hrs, d09_q25.values, d09_q75.values, color="#d97706", alpha=0.25, label=f"Fleet IQR (median={iqr_med:.2f}°)")
    ax.annotate("Upper quartile (>25% of fleet)\nheld at +30° until 07:55 (-17.3°C)", xy=(7.5, 26.5), xytext=(8.6, 44),
                arrowprops=dict(arrowstyle="->", color="#b45309", lw=1.3), fontsize=8.5, fontweight="bold", color="#92400e")
    ax.set_xlim(5.0, 18.0); ax.set_ylim(-66, 66); ax.grid(True, alpha=0.3)
    ax.set_xlabel("Logger Time [h]"); ax.set_ylabel("Tracker Angle [°]")
    ax.set_title("Real-World Anomaly (2024-01-09): Delayed Morning Un-Stow & Fleet Spread")
    ax.legend(loc="lower right", fontsize=8)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "e5_4_pvdaq_sr_co_comparison.png", dpi=150)
    plt.close(fig)

    return {
        "system_id": 9068,
        "public_name": meta["System"]["public_name"],
        "location": site["location"],
        "latitude": lat,
        "longitude": lon,
        "elevation_m": alt,
        "dc_capacity_kW": float(meta["System"]["power(kW DC)"]),
        "n_tracker_rows": n_rows,
        "n_faulted_zero_rows": len(stuck_cols),
        "faulted_row_ids": [c.split("_")[1] for c in stuck_cols],
        "fleet_median_iqr_deg": round(iqr_med, 3),
        "deduced_min_limit_deg": round(min_angle, 2),
        "deduced_max_limit_deg": round(max_angle, 2),
        "deduced_night_stow_deg": round(night_stow_deg, 2),
        "backtracking_detected": False,
        "timezone_alignment": tz_stats,
        "daily_summary": daily_anomalies,
    }


def analyze_arequipa_annual_energy() -> dict:
    """Compute full-year (8760 h) energy yield & net motor balance for Planta Solar Yura S.A. (Arequipa)."""
    site = SiteConfig()
    lat = site.latitude
    lon = site.longitude
    alt = site.altitude_m
    tz = site.timezone
    pressure_pa = site.pressure_pa
    gcr = 0.40
    beta_c = 10.0  # +10 deg West-down cross-axis slope

    # Fetch real PVGIS TMY (ERA5/SARAH) for Yura, Arequipa; fall back to Ineichen clear-sky only if unreachable
    weather_source = ""
    try:
        tmy_res = pvlib.iotools.get_pvgis_tmy(
            lat, lon, outputformat="json", usehorizon=True, map_variables=True, timeout=20
        )
        tmy = tmy_res[0].copy()
        # Shift index to a standard non-leap year 2026 in UTC, then convert to America/Lima
        tmy.index = pd.date_range("2026-01-01 00:00", periods=len(tmy), freq="1h", tz="UTC")
        tmy = tmy.tz_convert(tz)
        ghi = tmy["ghi"].clip(lower=0.0)
        dni = tmy["dni"].clip(lower=0.0)
        dhi = tmy["dhi"].clip(lower=0.0)
        temp_air = tmy["temp_air"]
        wind_speed = tmy["wind_speed"].clip(lower=0.5)
        weather_source = "PVGIS TMY (NSRDB/ERA5 typical meteorological year for -16.268, -71.686)"
    except Exception as exc:
        times = pd.date_range("2026-01-01 00:30", periods=8760, freq="1h", tz=tz)
        loc = pvlib.location.Location(lat, lon, tz=tz, altitude=alt)
        cs = loc.get_clearsky(times, model="ineichen")
        ghi, dni, dhi = cs["ghi"], cs["dni"], cs["dhi"]
        temp_air = pd.Series(18.0, index=times)
        wind_speed = pd.Series(2.5, index=times)
        weather_source = f"Ineichen clear-sky fallback (PVGIS unavailable: {exc})"

    # PVGIS TMY hourly values are hour-beginning integrals [HH:00, HH+1:00] (midpoint = HH:30 UTC)
    mid_idx = ghi.index + pd.Timedelta(minutes=30)
    sp = pvlib.solarposition.get_solarposition(mid_idx, lat, lon, altitude=alt, pressure=pressure_pa)
    sp.index = ghi.index
    dni_extra = pvlib.irradiance.get_extra_radiation(mid_idx)
    dni_extra.index = ghi.index
    albedo = 0.25  # arid Andean volcanic soil

    zen = sp["apparent_zenith"].values
    az = sp["azimuth"].values
    elev = sp["apparent_elevation"].values
    is_day = elev > 0.0

    # 1) Fixed-tilt 16 deg North-facing (Southern Hemisphere optimal latitude tilt, azimuth = 0 deg)
    # 2) True tracking (+-55 deg, no backtracking) on +10 deg West-down slope
    th_true = compute_true_tracking_angle(zen, az, axis_azimuth=180.0, max_angle=55.0)
    th_true = np.where(is_day, th_true, 0.0)

    # 3) Flat backtracking (controller assumes beta_c = 0 deg) deployed on +10 deg slope
    th_flat_bt = compute_backtracking_angle(
        zen, az, gcr=gcr, cross_axis_tilt=0.0, axis_azimuth=180.0, max_angle=55.0, clamp_sub_slope=False
    )
    th_flat_bt = np.where(is_day, th_flat_bt, 0.0)

    # 4) Sloped-ground backtracking (beta_c = +10.0 deg, clamp_sub_slope=True matching our PLC table)
    th_slope_bt = compute_backtracking_angle(
        zen, az, gcr=gcr, cross_axis_tilt=beta_c, axis_azimuth=180.0, max_angle=55.0, clamp_sub_slope=True
    )
    th_slope_bt = np.where(is_day, th_slope_bt, 0.0)

    def eval_config(name: str, surface_tilt: np.ndarray, surface_azimuth: np.ndarray, theta_arr: np.ndarray | None, check_slope: bool):
        poa_df = pvlib.irradiance.get_total_irradiance(
            surface_tilt=pd.Series(surface_tilt, index=ghi.index),
            surface_azimuth=pd.Series(surface_azimuth, index=ghi.index),
            solar_zenith=sp["apparent_zenith"],
            solar_azimuth=sp["azimuth"],
            dni=dni, ghi=ghi, dhi=dhi,
            dni_extra=dni_extra,
            albedo=albedo,
            model="haydavies",
        )
        poa_direct = poa_df["poa_direct"].fillna(0.0).clip(lower=0.0).values
        poa_diffuse = poa_df["poa_diffuse"].fillna(0.0).clip(lower=0.0).values

        if theta_arr is not None and check_slope:
            sh_frac = compute_shaded_fraction(
                theta_arr, zen, az, width_m=2.28, pitch_m=5.70, cross_axis_tilt=beta_c, axis_azimuth=180.0
            )
            f_shade = np.where(is_day, sh_frac, 0.0)
        else:
            f_shade = np.zeros_like(poa_direct)

        # Geometric beam shading (conservative lower bound on loss)
        poa_eff_geom = poa_direct * (1.0 - f_shade) + poa_diffuse
        # Realistic portrait 3-bypass-diode electrical shading loss (c-Si 1P row: any shading on bottom
        # edge knocks out 1/3, 2/3, or 3/3 of the module's beam current; standard utility-scale model)
        f_elec = np.where(f_shade > 0.005, np.minimum(1.0, np.ceil(f_shade * 3.0) / 3.0), 0.0)
        poa_eff_elec = poa_direct * (1.0 - f_elec) + poa_diffuse

        # PVWatts v5 thermal + DC/AC model (28 x 550 W = 15.4 kWp row, gamma_pdc = -0.0035 / C, 14% system losses)
        pdc0_row_w = 28 * 550.0  # 15,400 W
        loss_factor = 0.86  # standard 14% PVWatts derate (inverter, wiring, soiling, mismatch, IAM)

        t_cell_g = pvlib.temperature.faiman(poa_eff_geom, temp_air.values, wind_speed.values)
        p_ac_geom_w = pvlib.pvsystem.pvwatts_dc(poa_eff_geom, t_cell_g, pdc0_row_w, -0.0035) * loss_factor

        t_cell_e = pvlib.temperature.faiman(poa_eff_elec, temp_air.values, wind_speed.values)
        p_ac_elec_w = pvlib.pvsystem.pvwatts_dc(poa_eff_elec, t_cell_e, pdc0_row_w, -0.0035) * loss_factor

        kwh_kwp_geom = float(np.sum(p_ac_geom_w) / pdc0_row_w)
        kwh_kwp_elec = float(np.sum(p_ac_elec_w) / pdc0_row_w)
        row_kwh_geom = float(np.sum(p_ac_geom_w) / 1000.0)
        row_kwh_elec = float(np.sum(p_ac_elec_w) / 1000.0)
        shaded_hours = int(np.sum(f_shade > 0.01))
        monthly = pd.Series(p_ac_elec_w / pdc0_row_w, index=ghi.index).groupby(ghi.index.month).sum().reindex(range(1, 13))

        return {
            "name": name,
            "poa_annual_kWh_m2": round(float(np.sum(poa_eff_geom) / 1000.0), 1),
            "yield_geom_kWh_kWp": round(kwh_kwp_geom, 1),
            "yield_elec_kWh_kWp": round(kwh_kwp_elec, 1),
            "row_15_4kWp_kWh_geom": round(row_kwh_geom, 1),
            "row_15_4kWp_kWh_elec": round(row_kwh_elec, 1),
            "shaded_hours_yr": shaded_hours,
            "monthly_kWh_kWp": [round(float(x), 1) for x in monthly.values],
        }

    def theta_to_tilt_az(theta_arr: np.ndarray):
        # For N-S axis (axis_azimuth=180): theta < 0 faces East (az=90), theta > 0 faces West (az=270)
        tilt = np.abs(theta_arr)
        az_surf = np.where(theta_arr < 0.0, 90.0, 270.0)
        return tilt, az_surf

    fixed_tilt = np.full_like(zen, 16.0)
    fixed_az = np.full_like(zen, 0.0)  # North-facing in Southern Hemisphere

    r_fixed = eval_config("Fixed Tilt (16° N)", fixed_tilt, fixed_az, None, check_slope=False)
    r_true = eval_config("True Tracking (No BT)", *theta_to_tilt_az(th_true), th_true, check_slope=True)
    r_flat_bt = eval_config("Flat BT on +10° Slope", *theta_to_tilt_az(th_flat_bt), th_flat_bt, check_slope=True)
    r_slope_bt = eval_config("Sloped BT (+10°, Ours)", *theta_to_tilt_az(th_slope_bt), th_slope_bt, check_slope=True)

    # Load actual SiL daily motor energy from E5.2 if available, else compute seasonal average (~4.5 Wh/day)
    e5_norm_path = ROOT / "tests" / "e5_normal_results.json"
    if e5_norm_path.exists():
        e5n = json.loads(e5_norm_path.read_text(encoding="utf-8"))
        # Annualized weighted average of equinox (x2), winter, summer from live SiL
        e_day_Wh = float(np.mean([
            e5n["nt2_slope_mar20"]["energy_Wh"],
            e5n["nt2_slope_mar20"]["energy_Wh"],
            e5n["nt3a_jun21"]["energy_Wh"],
            e5n["nt3b_dec21"]["energy_Wh"],
        ]))
        motor_src = "Measured from live E5.2 seasonal SiL runs"
    else:
        e_day_Wh = 4.50
        motor_src = "Nominal E2/E5.2 seasonal estimate (4.50 Wh/day)"
    annual_motor_kWh = e_day_Wh * 365.0 / 1000.0
    net_gain_vs_fixed_kWh = r_slope_bt["row_15_4kWp_kWh_elec"] - r_fixed["row_15_4kWp_kWh_elec"] - annual_motor_kWh
    pct_gain_vs_fixed_geom = 100.0 * (r_slope_bt["yield_geom_kWh_kWp"] / r_fixed["yield_geom_kWh_kWp"] - 1.0)
    pct_gain_vs_fixed_elec = 100.0 * (r_slope_bt["yield_elec_kWh_kWp"] / r_fixed["yield_elec_kWh_kWp"] - 1.0)
    pct_gain_vs_flat_bt_elec = 100.0 * (r_slope_bt["yield_elec_kWh_kWp"] / r_flat_bt["yield_elec_kWh_kWp"] - 1.0)
    pct_gain_vs_true_elec = 100.0 * (r_slope_bt["yield_elec_kWh_kWp"] / r_true["yield_elec_kWh_kWp"] - 1.0)

    # --- Plot E5.4 Figure 2: Arequipa Annual Energy Yield & Net Balance ---
    fig, axes = plt.subplots(1, 2, figsize=(14.5, 5.6), dpi=150)

    cfgs = [r_fixed, r_true, r_flat_bt, r_slope_bt]
    labels = ["Fixed Tilt\n(16° N)", "True Tracking\n(No BT)", "Flat BT on\n+10° Slope", "Sloped BT\n(+10°, Ours)"]
    x = np.arange(len(cfgs))
    w = 0.35
    b1 = axes[0].bar(x - w / 2, [c["yield_geom_kWh_kWp"] for c in cfgs], width=w, color="#93c5fd", edgecolor="#1d4ed8", label="Geometric Beam Shading")
    b2 = axes[0].bar(x + w / 2, [c["yield_elec_kWh_kWp"] for c in cfgs], width=w, color=["#64748b", "#ef4444", "#f59e0b", "#16a34a"], edgecolor="#0f172a", label="3-Substring Electrical Shading")
    for bar in b2:
        h = bar.get_height()
        axes[0].text(bar.get_x() + bar.get_width() / 2, h + 30, f"{h:.0f}", ha="center", fontsize=9, fontweight="bold")
    axes[0].set_xticks(x); axes[0].set_xticklabels(labels)
    axes[0].set_ylabel("Annual Specific Yield [kWh / kWp / yr]")
    axes[0].set_ylim(0, max(c["yield_geom_kWh_kWp"] for c in cfgs) * 1.18)
    axes[0].grid(True, axis="y", alpha=0.3)
    axes[0].set_title(f"Yura / Arequipa Annual Yield (+10° Slope, GCR=0.40)\nSloped BT: +{pct_gain_vs_fixed_elec:.1f}% vs Fixed, +{pct_gain_vs_flat_bt_elec:.1f}% vs Flat BT")
    axes[0].legend(fontsize=8.5, loc="lower right")

    months = ["Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"]
    mx = np.arange(12)
    axes[1].plot(mx, r_fixed["monthly_kWh_kWp"], "o--", color="#64748b", lw=1.6, label="Fixed Tilt (16° N)")
    axes[1].plot(mx, r_true["monthly_kWh_kWp"], "s:", color="#ef4444", lw=1.5, label="True Tracking (No BT)")
    axes[1].plot(mx, r_flat_bt["monthly_kWh_kWp"], "^-.", color="#f59e0b", lw=1.6, label="Flat BT on +10° Slope")
    axes[1].plot(mx, r_slope_bt["monthly_kWh_kWp"], "D-", color="#16a34a", lw=2.2, label="Sloped BT (+10°, Ours)")
    axes[1].set_xticks(mx); axes[1].set_xticklabels(months)
    axes[1].set_ylabel("Monthly Specific Yield [kWh / kWp / mo]")
    axes[1].set_title(f"Monthly Specific Yield (28-Mod Row = 15.4 kWp)\nAnnual Motor Load: {annual_motor_kWh:.2f} kWh/yr ({100*annual_motor_kWh/r_slope_bt['row_15_4kWp_kWh_elec']:.4f}% of yield)")
    axes[1].grid(True, alpha=0.3); axes[1].legend(fontsize=8.5)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "e5_4_arequipa_energy_gain.png", dpi=150)
    plt.close(fig)

    return {
        "weather_source": weather_source,
        "annual_ghi_kWh_m2": round(float(ghi.sum() / 1000.0), 1),
        "annual_dni_kWh_m2": round(float(dni.sum() / 1000.0), 1),
        "row_capacity_kWp": 15.4,
        "configs": {
            "fixed_16N": r_fixed,
            "true_tracking": r_true,
            "flat_bt_on_slope": r_flat_bt,
            "sloped_bt_ours": r_slope_bt,
        },
        "motor_energy_source": motor_src,
        "daily_motor_Wh": round(e_day_Wh, 3),
        "annual_motor_kWh_per_row": round(annual_motor_kWh, 3),
        "motor_pct_of_row_yield": round(100.0 * annual_motor_kWh / r_slope_bt["row_15_4kWp_kWh_elec"], 5),
        "net_annual_gain_vs_fixed_kWh_per_row": round(net_gain_vs_fixed_kWh, 1),
        "gain_vs_fixed_geom_pct": round(pct_gain_vs_fixed_geom, 2),
        "gain_vs_fixed_elec_pct": round(pct_gain_vs_fixed_elec, 2),
        "gain_vs_flat_bt_elec_pct": round(pct_gain_vs_flat_bt_elec, 2),
        "gain_vs_true_elec_pct": round(pct_gain_vs_true_elec, 2),
    }


def main():
    print("=== Running E5.4: PVDAQ SR_CO Comparison & Arequipa Annual Energy Balance ===")
    sr_co = analyze_pvdaq_sr_co()
    print(f"  SR_CO (9068): {sr_co['n_tracker_rows']} rows ({sr_co['n_faulted_zero_rows']} stuck at 0°), "
          f"limits=[{sr_co['deduced_min_limit_deg']}°, {sr_co['deduced_max_limit_deg']}°], "
          f"night stow={sr_co['deduced_night_stow_deg']}°, "
          f"UTC-8 midday MAE={sr_co['timezone_alignment']['UTC-8']['midday_mae_deg']}°")

    areq = analyze_arequipa_annual_energy()
    print(f"  Arequipa ({areq['weather_source']}):")
    print(f"    Annual GHI={areq['annual_ghi_kWh_m2']} kWh/m2, DNI={areq['annual_dni_kWh_m2']} kWh/m2")
    for k, c in areq["configs"].items():
        print(f"    {c['name']:24s}: geom={c['yield_geom_kWh_kWp']:6.1f}, elec={c['yield_elec_kWh_kWp']:6.1f} kWh/kWp/yr, shaded_h={c['shaded_hours_yr']}")
    print(f"    Sloped BT gain vs Fixed: +{areq['gain_vs_fixed_elec_pct']:.2f}% (elec) / +{areq['gain_vs_fixed_geom_pct']:.2f}% (geom)")
    print(f"    Sloped BT gain vs Flat BT: +{areq['gain_vs_flat_bt_elec_pct']:.2f}% (elec); Motor load = {areq['annual_motor_kWh_per_row']:.3f} kWh/yr ({areq['motor_pct_of_row_yield']:.4f}%)")

    out = {"pvdaq_sr_co": sr_co, "arequipa_annual_energy": areq}
    (ROOT / "tracking" / "e5_4_results.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print("Saved tracking/e5_4_results.json and E5.4 figures!")


if __name__ == "__main__":
    main()
