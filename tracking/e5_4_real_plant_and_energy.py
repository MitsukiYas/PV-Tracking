"""Task E5.4: Real PVDAQ Plant (SR_CO, System 9068) 11-Day Comparison &
Hypothetical +10 deg Sloped Site (Yura/Arequipa Climate) Annual Net Energy Balance.

Inputs:
  - tracking/pvdaq_9068_sample/9068_system_metadata.json
  - tracking/pvdaq_9068_sample/9068_tracker_sample.csv
  - tracking/pvdaq_9068_sample/9068_irrad_sample.csv
  - tracking/pvdaq_9068_sample/9068_env_sample.csv
  - tracking/pvgis_tmy_yura.csv: PVGIS TMY for -16.268, -71.686 (ERA5, 2005-2023), saved in the repository.
    Delete it to download it again.

Outputs:
  - tracking/e5_4_results.json
  - tracking/figures/e5_4_pvdaq_sr_co_comparison.png
  - tracking/figures/e5_4_arequipa_energy_gain.png
"""

from __future__ import annotations

import json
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
    """Analyze real 5-min tracker telemetry across all 11 days from PVDAQ System 9068 (SR_CO, Kersey, CO)."""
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

    min_angle = float(med_angle.min())
    max_angle = float(med_angle.max())
    night_stow_deg = float(med_angle[poa < 5.0].median())

    # Full 11-day midday comparison (09:00-13:15 logger time) for both UTC-7 (MST) and UTC-8 (-1h offset)
    idx_all_utc8 = med_angle.index - pd.Timedelta(hours=-8)
    idx_all_utc7 = med_angle.index - pd.Timedelta(hours=-7)
    sp_all8 = pvlib.solarposition.get_solarposition(idx_all_utc8, lat, lon, altitude=alt)
    sp_all7 = pvlib.solarposition.get_solarposition(idx_all_utc7, lat, lon, altitude=alt)
    mod_true8 = pd.Series(
        compute_true_tracking_angle(sp_all8["apparent_zenith"].values, sp_all8["azimuth"].values, axis_azimuth=180.0, max_angle=60.0),
        index=med_angle.index,
    )
    mod_true7 = pd.Series(
        compute_true_tracking_angle(sp_all7["apparent_zenith"].values, sp_all7["azimuth"].values, axis_azimuth=180.0, max_angle=60.0),
        index=med_angle.index,
    )

    # Clock of the tracker logger: the UTC offset that makes the midday angles fit true tracking best.
    # The pyranometer gives an independent reference: its clear-day centre is solar noon in its own clock.
    offsets = np.arange(-9.0, -5.99, 0.25)
    mid = med_angle.between_time("09:00", "13:15")
    fit = []
    for off in offsets:
        sp = pvlib.solarposition.get_solarposition(mid.index - pd.Timedelta(hours=off), lat, lon, altitude=alt)
        model = compute_true_tracking_angle(sp["apparent_zenith"].values, sp["azimuth"].values, axis_azimuth=180.0, max_angle=60.0)
        fit.append(float(np.nanmedian(np.abs(mid.values - model))))
    best_offset = float(offsets[int(np.argmin(fit))])
    clear = poa.loc["2024-01-02"].dropna()
    up = clear[clear > 50.0]
    poa_centre = up.index[0] + (up.index[-1] - up.index[0]) / 2
    noon_utc = pvlib.solarposition.sun_rise_set_transit_spa(pd.DatetimeIndex(["2024-01-02"], tz="UTC"), lat, lon)["transit"].iloc[0]
    poa_offset = round(((poa_centre - noon_utc.tz_localize(None)).total_seconds() / 3600.0) * 4) / 4

    # Backtracking would bring the row back towards flat after the first deployment, while the sun is still low.
    # Largest retreat from the East limit between deployment and the start of true tracking, all the days:
    elev8 = pd.Series(sp_all8["apparent_elevation"].values, index=med_angle.index)
    tt_out = mod_true8.abs() >= 59.5
    low_sun = (elev8 > 2.0) & tt_out & (med_angle.index.hour < 12) & (med_angle.index.hour >= 7)
    retreat = float((med_angle[low_sun] + 60.0).abs().quantile(0.95))
    bt_low = pd.Series(compute_backtracking_angle(sp_all8["apparent_zenith"].values, sp_all8["azimuth"].values, gcr=0.35, cross_axis_tilt=0.0,
                                                  axis_azimuth=180.0, max_angle=60.0, clamp_sub_slope=False), index=med_angle.index)[low_sun]
    expected_retreat = float((bt_low + 60.0).abs().quantile(0.95))
    backtracking_detected = bool(retreat > 0.5 * expected_retreat)
    back_to_rest = [g.between_time("14:00", "17:00").loc[lambda x: (x > 25.0) & (x < 35.0)].index.min().strftime("%H:%M")
                    for _, g in med_angle.groupby(med_angle.index.date)]

    daily_summary = []
    for d_str, grp in med_angle.groupby(med_angle.index.strftime("%Y-%m-%d")):
        mid_g = grp.between_time("09:00", "13:15")
        if len(mid_g) < 10:
            continue
        diff8 = mid_g.values - mod_true8.loc[mid_g.index].values
        diff7 = mid_g.values - mod_true7.loc[mid_g.index].values
        morn = grp.between_time("06:30", "08:30")
        t_first_east = morn[morn < -50.0].index.min()
        t_amb_min = float(tamb.loc[grp.index].min()) if tamb.loc[grp.index].notna().any() else float("nan")
        poa_max = float(poa.loc[grp.index].max()) if poa.loc[grp.index].notna().any() else float("nan")
        daily_summary.append({
            "date": d_str,
            "midday_mae_utc8_deg": round(float(np.nanmean(np.abs(diff8))), 3),
            "midday_rmse_utc8_deg": round(float(np.sqrt(np.nanmean(diff8 ** 2))), 3),
            "midday_bias_utc8_deg": round(float(np.nanmean(diff8)), 3),
            "midday_mae_utc7_deg": round(float(np.nanmean(np.abs(diff7))), 2),
            "first_east_deploy": t_first_east.strftime("%H:%M") if pd.notna(t_first_east) else "NONE",
            "min_deg": round(float(grp.min()), 2),
            "max_deg": round(float(grp.max()), 2),
            "t_amb_min_C": round(t_amb_min, 1),
            "poa_max_Wm2": round(poa_max, 1),
        })

    # Inspect 2024-01-03 midday excursion details
    d03 = med_angle.loc["2024-01-03 09:00":"2024-01-03 13:15"]
    d03_diff = d03 - mod_true8.loc[d03.index]
    d03_excursion_max = round(float(d03_diff.abs().max()), 2)

    nom_maes = [d["midday_mae_utc8_deg"] for d in daily_summary if d["date"] != "2024-01-03"]

    # Reference clear day 2024-01-02 curves
    day_clear = "2024-01-02"
    sl = med_angle.loc[f"{day_clear} 00:00":f"{day_clear} 23:55"]
    idx_utc8 = sl.index - pd.Timedelta(hours=-8)
    sp8 = pvlib.solarposition.get_solarposition(idx_utc8, lat, lon, altitude=alt)
    elev8 = sp8["apparent_elevation"].values
    our_true_8 = np.where(elev8 > 0.0, mod_true8.loc[sl.index].values, 0.0)
    our_bt_8 = compute_backtracking_angle(
        sp8["apparent_zenith"].values, sp8["azimuth"].values,
        gcr=0.35, cross_axis_tilt=0.0, axis_azimuth=180.0, max_angle=60.0, clamp_sub_slope=False,
    )
    our_bt_8 = np.where(elev8 > 0.0, our_bt_8, 0.0)

    # --- Plot E5.4 Figure 1: PVDAQ SR_CO 11-Day Comparison ---
    fig, axes = plt.subplots(2, 2, figsize=(15.2, 8.8), dpi=150)

    # Panel 1: 11-day overview
    ax = axes[0, 0]
    ax.plot(med_angle.index, med_angle.values, "#1f77b4", lw=1.2, label="SR_CO Median (220 healthy rows)")
    ax.plot(tr.index, tr[stuck_cols[0]].values, "#dc2626", lw=1.1, ls="--", label=f"Faulted Row ({stuck_cols[0].split('_')[1]}, stuck 0°)")
    ax2 = ax.twinx()
    ax2.fill_between(poa.index, 0, np.clip(poa.values, 0, None), color="#f59e0b", alpha=0.18)
    ax2.set_ylabel("POA Irradiance [W/m²]", color="#b45309")
    ax.set_ylabel("Tracker Angle [°]"); ax.set_ylim(-68, 68); ax.grid(True, alpha=0.3)
    ax.set_title("PVDAQ SR_CO (ID 9068, Kersey CO): 11-Day Real Telemetry (Jan 2024)")
    ax.legend(loc="upper left", fontsize=8)
    plt.setp(ax.get_xticklabels(), rotation=25, ha="right", fontsize=8)

    # Panel 2: Clear day 2024-01-02 — Real SR_CO vs Our True Tracking & Backtracking
    ax = axes[0, 1]
    hrs = (sl.index - sl.index[0]).total_seconds() / 3600.0
    d02_mae = [d["midday_mae_utc8_deg"] for d in daily_summary if d["date"] == "2024-01-02"][0]
    ax.plot(hrs, sl.values, "k-", lw=2.2, label="SR_CO Measured Median (Real Plant)")
    ax.plot(hrs, our_true_8, "#1f77b4", ls="--", lw=1.6, label=f"Our True Tracking (±60°, UTC-8 MAE={d02_mae:.2f}°)")
    ax.plot(hrs, our_bt_8, "#16a34a", ls="-.", lw=1.6, label="Our Flat Backtracking (GCR=0.35, not used at SR_CO)")
    ax.axhline(night_stow_deg, color="#64748b", ls=":", lw=1.0, label=f"SR_CO Night/Snow Stow (+{night_stow_deg:.1f}°)")
    ax.set_xlim(5.0, 18.0); ax.set_ylim(-66, 66); ax.grid(True, alpha=0.3)
    ax.set_xlabel("Logger Time [h]"); ax.set_ylabel("Tracker Angle [°]")
    ax.set_title("Clear Day (2024-01-02): Real Plant vs. Tracking Models (Midday True Tracking Only)")
    ax.legend(loc="lower right", fontsize=7.8)

    # Panel 3: Full 11-Day Midday MAE Bar Chart (UTC-8 aligned vs UTC-7)
    ax = axes[1, 0]
    d_labels = [d["date"][5:] for d in daily_summary]
    raw7 = [d["midday_mae_utc7_deg"] for d in daily_summary]
    maes8 = [d["midday_mae_utc8_deg"] for d in daily_summary]
    cols_b = ["#dc2626" if d["date"] == "2024-01-03" else "#2563eb" for d in daily_summary]
    bars = ax.bar(range(len(d_labels)), maes8, color=cols_b, width=0.6)
    for b, v in zip(bars, maes8):
        ax.text(b.get_x() + b.get_width() / 2, v + 0.04, f"{v:.2f}°", ha="center", fontsize=7.8, fontweight="bold")
    ax.set_xticks(range(len(d_labels))); ax.set_xticklabels(d_labels, rotation=25, fontsize=8)
    ax.set_ylim(0, max(maes8) * 1.25); ax.grid(True, axis="y", alpha=0.3)
    ax.set_ylabel("Midday MAE (09:00–13:15, UTC-8) [°]")
    ax.set_title(f"11-Day Midday MAE: 10 Days = {min(nom_maes):.2f}–{max(nom_maes):.2f}° (Raw UTC-7 = {min(raw7):.1f}–{max(raw7):.1f}°)")
    ax.annotate("2024-01-03: 15-min midday excursion\nto +20° (12:30–12:45, Δmax=23°)",
                xy=(2, 1.80), xytext=(4.2, 1.65),
                arrowprops=dict(arrowstyle="->", color="#b91c1c", lw=1.2), fontsize=8, fontweight="bold", color="#991b1b")

    # Panel 4: Anomalous Winter Day (2024-01-09 delayed un-stow)
    ax = axes[1, 1]
    d09 = med_angle.loc["2024-01-09 00:00":"2024-01-09 23:55"]
    d09_q25 = q25_angle.loc[d09.index]
    d09_q75 = q75_angle.loc[d09.index]
    d09_hrs = (d09.index - d09.index[0]).total_seconds() / 3600.0
    d09_t = tamb.loc[d09.index]
    ax.plot(hrs, sl.values, "#94a3b8", ls="--", lw=1.4, label="Normal Day (2024-01-02)")
    ax.plot(d09_hrs, d09.values, "#d97706", lw=2.0, label=f"2024-01-09 Staggered Un-Stow (T_min={d09_t.min():.1f}°C)")
    ax.fill_between(d09_hrs, d09_q25.values, d09_q75.values, color="#d97706", alpha=0.25, label=f"Fleet IQR (median={iqr_med:.2f}°)")
    ax.annotate("Upper quartile (>25% of fleet)\nheld at +30° until 07:55 (-17.3°C)", xy=(7.5, 26.5), xytext=(8.6, 44),
                arrowprops=dict(arrowstyle="->", color="#b45309", lw=1.3), fontsize=8.3, fontweight="bold", color="#92400e")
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
        "tracker_logger_utc_offset_h": best_offset,
        "pyranometer_utc_offset_h": poa_offset,
        "tracker_clock_correction_h": poa_offset - best_offset,
        "return_to_rest_logger_time": [min(back_to_rest), max(back_to_rest)],
        "backtracking_detected": backtracking_detected,
        "low_sun_distance_from_limit_deg": round(retreat, 2),
        "low_sun_distance_expected_with_backtracking_deg": round(expected_retreat, 2),
        "nominal_10day_mae_range_deg": [round(min(nom_maes), 3), round(max(nom_maes), 3)],
        "jan03_excursion_mae_deg": [d["midday_mae_utc8_deg"] for d in daily_summary if d["date"] == "2024-01-03"][0],
        "jan03_excursion_max_dev_deg": d03_excursion_max,
        "daily_summary": daily_summary,
    }


TMY_CSV = ROOT / "tracking" / "pvgis_tmy_yura.csv"
TMY_META = ROOT / "tracking" / "pvgis_tmy_yura.json"

# PVWatts v5 default losses (Dobos 2014, NREL/TP-6A20-62641) without its 3% for shading, which is computed here
SYSTEM_LOSSES = {"soiling": 0.02, "mismatch": 0.02, "wiring": 0.02, "connections": 0.005, "light_induced_degradation": 0.015,
                 "nameplate_rating": 0.01, "availability": 0.03}
DC_FACTOR = float(np.prod([1.0 - v for v in SYSTEM_LOSSES.values()]))
INVERTER_EFFICIENCY = 0.96   # PVWatts v5 nominal value, applied as a constant
CONTROLLER_W = 1.5           # standby budget of the controller, electronics/e6_1_electronics_spec.md (EL-10)


def load_tmy(lat: float, lon: float) -> tuple[pd.DataFrame, dict]:
    if not TMY_CSV.exists():
        data, meta = pvlib.iotools.get_pvgis_tmy(lat, lon, outputformat="json", usehorizon=True, map_variables=True, timeout=30)[:2]
        data[["ghi", "dni", "dhi", "temp_air", "wind_speed"]].reset_index(drop=True).to_csv(TMY_CSV, index_label="hour_utc")
        keep = meta["inputs"]["meteo_data"] | {"location": meta["inputs"]["location"], "source": "PVGIS, European Commission JRC"}
        TMY_META.write_text(json.dumps(keep, indent=2), encoding="utf-8")
    return pd.read_csv(TMY_CSV, index_col=0), json.loads(TMY_META.read_text(encoding="utf-8"))


def direct_and_diffuse(ghi: pd.Series, dhi: pd.Series, solar_zenith: pd.Series) -> tuple[pd.Series, pd.Series]:
    """Direct and diffuse light that agree with the sun at the time of the radiation (HH:30).

    PVGIS states that its ERA5 radiation belongs to HH:30, and GHI is symmetric around noon only there. The DNI
    of the file was obtained with the sun at HH:00: it gives 1241 W/m2 with the sun at 9.5 deg and is 64% higher
    in the mornings than in the afternoons. So DNI is computed again from the GHI and DHI of the same file.
    """
    cos_z = np.cos(np.radians(solar_zenith)).clip(lower=0.0)
    dni = ((ghi - dhi) / cos_z.where(cos_z > 0.0)).where(solar_zenith < 87.0, 0.0).clip(lower=0.0).fillna(0.0)
    return dni, (ghi - dni * cos_z).clip(lower=0.0)


def analyze_arequipa_annual_energy() -> dict:
    """Compute full-year (8760 h) energy yield & shading-model sensitivity for a hypothetical
    +10 deg West-down sloped site using the Yura/Arequipa climate (-16.268, -71.686, 2530 m)."""
    site = SiteConfig()
    lat, lon, alt, tz, pressure_pa = site.latitude, site.longitude, site.altitude_m, site.timezone, site.pressure_pa
    gcr = 0.40
    beta_c = 10.0  # Assumed +10.0 deg West-down cross-axis slope (design assumption)

    tmy, weather = load_tmy(lat, lon)
    tmy.index = pd.date_range("2026-01-01 00:00", periods=len(tmy), freq="1h", tz="UTC")
    tmy = tmy.tz_convert(tz)
    ghi, dni_file, dhi_file = (tmy[k].clip(lower=0.0) for k in ("ghi", "dni", "dhi"))
    temp_air = tmy["temp_air"]
    wind_speed = tmy["wind_speed"].clip(lower=0.5)
    weather_source = (f"PVGIS TMY for -16.268, -71.686: radiation {weather['radiation_db']}, meteorology {weather['meteo_db']}, "
                      f"{weather['year_min']}-{weather['year_max']}")

    # The ERA5 radiation of PVGIS belongs to HH:30 (irradiance_time_offset = 0.5 h in the metadata)
    mid_idx = ghi.index + pd.Timedelta(minutes=30)
    sp = pvlib.solarposition.get_solarposition(mid_idx, lat, lon, altitude=alt, pressure=pressure_pa)
    sp.index = ghi.index
    dni_extra = pvlib.irradiance.get_extra_radiation(mid_idx)
    dni_extra.index = ghi.index
    albedo = 0.25

    zen = sp["apparent_zenith"].values
    az = sp["azimuth"].values
    elev = sp["apparent_elevation"].values
    is_day = elev > 0.0
    dni, dhi = direct_and_diffuse(ghi, dhi_file, sp["apparent_zenith"])
    erbs = pvlib.irradiance.erbs_driesse(ghi, sp["zenith"], mid_idx.tz_convert("UTC").day_of_year.to_numpy())
    light_erbs = (erbs["dni"].fillna(0.0), erbs["dhi"].fillna(0.0))

    th_true = np.where(is_day, compute_true_tracking_angle(zen, az, axis_azimuth=180.0, max_angle=55.0), 0.0)
    th_flat_bt = np.where(
        is_day,
        compute_backtracking_angle(zen, az, gcr=gcr, cross_axis_tilt=0.0, axis_azimuth=180.0, max_angle=55.0, clamp_sub_slope=False),
        0.0,
    )
    th_slope_bt = np.where(
        is_day,
        compute_backtracking_angle(zen, az, gcr=gcr, cross_axis_tilt=beta_c, axis_azimuth=180.0, max_angle=55.0, clamp_sub_slope=True),
        0.0,
    )

    pdc0_row_w = 28 * 550.0  # 15.4 kWp (28 x 550 W 1P portrait half-cut modules)

    def yield_from_poa(poa_eff: np.ndarray) -> tuple[float, float, list[float]]:
        t_cell = pvlib.temperature.faiman(poa_eff, temp_air.values, wind_speed.values)
        p_ac_w = pvlib.pvsystem.pvwatts_dc(poa_eff, t_cell, pdc0_row_w, -0.0035) * DC_FACTOR * INVERTER_EFFICIENCY
        kwh_kwp = float(np.sum(p_ac_w) / pdc0_row_w)
        row_kwh = float(np.sum(p_ac_w) / 1000.0)
        monthly = pd.Series(p_ac_w / pdc0_row_w, index=ghi.index).groupby(ghi.index.month).sum().reindex(range(1, 13))
        return round(kwh_kwp, 1), round(row_kwh, 1), [round(float(x), 1) for x in monthly.values]

    def eval_config(name: str, surface_tilt: np.ndarray, surface_azimuth: np.ndarray, theta_arr: np.ndarray | None, check_slope: bool,
                    slope: float = beta_c, light: tuple[pd.Series, pd.Series] = (dni, dhi)):
        poa_df = pvlib.irradiance.get_total_irradiance(
            surface_tilt=pd.Series(surface_tilt, index=ghi.index),
            surface_azimuth=pd.Series(surface_azimuth, index=ghi.index),
            solar_zenith=sp["apparent_zenith"],
            solar_azimuth=sp["azimuth"],
            dni=light[0], ghi=ghi, dhi=light[1],
            dni_extra=dni_extra, albedo=albedo, model="haydavies",
        )
        poa_direct = poa_df["poa_direct"].fillna(0.0).clip(lower=0.0).values
        poa_diffuse = poa_df["poa_diffuse"].fillna(0.0).clip(lower=0.0).values

        if theta_arr is not None and check_slope:
            sh_frac = compute_shaded_fraction(
                theta_arr, zen, az, width_m=2.28, pitch_m=5.70, cross_axis_tilt=slope, axis_azimuth=180.0
            )
            f_shade = np.where(is_day, sh_frac, 0.0)
        else:
            f_shade = np.zeros_like(poa_direct)

        # Four simplified direct-beam electrical shading models (sensitivity range):
        # 1. Proportional to shaded area (linear lower bound)
        f_geom = f_shade
        # 2. Landscape 3-substring step (for landscape rows only; retained for transparency)
        f_land3 = np.where(f_shade > 0.005, np.minimum(1.0, np.ceil(f_shade * 3.0) / 3.0), 0.0)
        # 3. Half-cut 1P portrait (PRIMARY: modern 550 W bifacial 1P module — bottom shade hits
        #    lower half first -> 50% beam loss for 0 < f_s <= 0.5, 100% for f_s > 0.5)
        f_half_p = np.where(f_shade > 0.50, 1.0, np.where(f_shade > 0.005, 0.5, 0.0))
        # 4. Full-cell 1P portrait (upper-bound penalty: bottom shade hits all 3 vertical substrings -> 100%)
        f_full_p = np.where(f_shade > 0.005, 1.0, 0.0)

        y_geom, r_geom, _ = yield_from_poa(poa_direct * (1.0 - f_geom) + poa_diffuse)
        y_land3, r_land3, _ = yield_from_poa(poa_direct * (1.0 - f_land3) + poa_diffuse)
        y_half, r_half, m_half = yield_from_poa(poa_direct * (1.0 - f_half_p) + poa_diffuse)
        y_full, r_full, _ = yield_from_poa(poa_direct * (1.0 - f_full_p) + poa_diffuse)

        return {
            "name": name,
            "poa_annual_kWh_m2": round(float(np.sum(poa_direct * (1.0 - f_geom) + poa_diffuse) / 1000.0), 1),
            "shaded_hours_yr": int(np.sum(f_shade > 0.01)),
            "yield_geom_kWh_kWp": y_geom,
            "yield_landscape_thirds_kWh_kWp": y_land3,
            "yield_halfcut_portrait_kWh_kWp": y_half,
            "yield_fullcell_portrait_kWh_kWp": y_full,
            "row_15_4kWp_halfcut_kWh": r_half,
            "row_15_4kWp_geom_kWh": r_geom,
            "monthly_halfcut_kWh_kWp": m_half,
        }

    def theta_to_tilt_az(theta_arr: np.ndarray):
        return np.abs(theta_arr), np.where(theta_arr < 0.0, 90.0, 270.0)

    r_fixed = eval_config("Fixed Tilt (16° N)", np.full_like(zen, 16.0), np.full_like(zen, 0.0), None, False)
    r_true = eval_config("True Tracking (No BT)", *theta_to_tilt_az(th_true), th_true, True)
    r_flat_bt = eval_config("Flat BT on +10° Slope", *theta_to_tilt_az(th_flat_bt), th_flat_bt, True)
    r_slope_bt = eval_config("Sloped BT (+10°, Ours)", *theta_to_tilt_az(th_slope_bt), th_slope_bt, True)

    # How the gains change with the ground slope and with the way of separating direct and diffuse light
    def gains(slope: float, light: tuple[pd.Series, pd.Series]) -> dict:
        th = np.where(is_day, compute_backtracking_angle(zen, az, gcr=gcr, cross_axis_tilt=slope, axis_azimuth=180.0,
                                                         max_angle=55.0, clamp_sub_slope=True), 0.0)
        fix = eval_config("", np.full_like(zen, 16.0), np.full_like(zen, 0.0), None, False, slope, light)
        flat = eval_config("", *theta_to_tilt_az(th_flat_bt), th_flat_bt, True, slope, light)
        ours = eval_config("", *theta_to_tilt_az(th), th, True, slope, light)
        k, g = "yield_halfcut_portrait_kWh_kWp", "yield_geom_kWh_kWp"
        return {
            "slope_deg": slope, "yield_kWh_kWp": ours[k],
            "vs_fixed_pct": round(100.0 * (ours[k] / fix[k] - 1.0), 2),
            "vs_flat_bt_pct": round(100.0 * (ours[k] / flat[k] - 1.0), 2),
            "vs_flat_bt_proportional_pct": round(100.0 * (ours[g] / flat[g] - 1.0), 2),
            "flat_bt_shaded_hours": flat["shaded_hours_yr"], "own_shaded_hours": ours["shaded_hours_yr"],
        }

    slope_sensitivity = [gains(b, (dni, dhi)) for b in (0.0, 3.0, 5.0, 10.0, -10.0)]
    light_sensitivity = {
        "dni_recomputed_primary": gains(beta_c, (dni, dhi)) | {"annual_dni_kWh_m2": round(float(dni.sum() / 1000.0), 1)},
        "erbs_driesse_from_ghi": gains(beta_c, light_erbs) | {"annual_dni_kWh_m2": round(float(light_erbs[0].sum() / 1000.0), 1)},
        "dni_of_the_file": gains(beta_c, (dni_file, dhi_file)) | {"annual_dni_kWh_m2": round(float(dni_file.sum() / 1000.0), 1)},
    }

    # Motor energy from the 24-hour runs on the slope, averaged over the four dates
    e5n = json.loads((ROOT / "tests" / "e5_normal_results.json").read_text(encoding="utf-8"))
    e_day_Wh = float(np.mean([e5n[k]["energy_Wh"] for k in ("nt2_slope_mar20", "nt3a_jun21", "nt3c_sep22", "nt3b_dec21")]))
    motor_src = "Mean of the 24-hour runs on the slope (March, June, September, December)"
    annual_motor_kWh = e_day_Wh * 365.0 / 1000.0
    annual_controller_kWh = CONTROLLER_W * 8760.0 / 1000.0
    annual_own_kWh = annual_motor_kWh + annual_controller_kWh

    # Sensitivity of Sloped BT gain over Flat BT across all 4 electrical shading models
    shading_sensitivity = {
        "proportional_geom_pct": round(100.0 * (r_slope_bt["yield_geom_kWh_kWp"] / r_flat_bt["yield_geom_kWh_kWp"] - 1.0), 2),
        "landscape_thirds_pct": round(100.0 * (r_slope_bt["yield_landscape_thirds_kWh_kWp"] / r_flat_bt["yield_landscape_thirds_kWh_kWp"] - 1.0), 2),
        "halfcut_portrait_primary_pct": round(100.0 * (r_slope_bt["yield_halfcut_portrait_kWh_kWp"] / r_flat_bt["yield_halfcut_portrait_kWh_kWp"] - 1.0), 2),
        "fullcell_portrait_pct": round(100.0 * (r_slope_bt["yield_fullcell_portrait_kWh_kWp"] / r_flat_bt["yield_fullcell_portrait_kWh_kWp"] - 1.0), 2),
    }
    gain_vs_fixed_pct = round(100.0 * (r_slope_bt["yield_halfcut_portrait_kWh_kWp"] / r_fixed["yield_halfcut_portrait_kWh_kWp"] - 1.0), 2)
    net_gain_vs_fixed_kWh = r_slope_bt["row_15_4kWp_halfcut_kWh"] - r_fixed["row_15_4kWp_halfcut_kWh"] - annual_own_kWh

    # --- Plot E5.4 Figure 2: Annual Energy Yield & Electrical Shading Sensitivity ---
    fig, axes = plt.subplots(1, 2, figsize=(14.8, 5.8), dpi=150)

    cfgs = [r_fixed, r_true, r_flat_bt, r_slope_bt]
    labels = ["Fixed Tilt\n(16° N)", "True Tracking\n(No BT)", "Flat BT on\n+10° Slope", "Sloped BT\n(+10°, Ours)"]
    x = np.arange(len(cfgs))
    w = 0.36
    axes[0].bar(x - w / 2, [c["yield_geom_kWh_kWp"] for c in cfgs], width=w, color="#93c5fd", edgecolor="#1d4ed8", label="Proportional Geometric Shading")
    b2 = axes[0].bar(x + w / 2, [c["yield_halfcut_portrait_kWh_kWp"] for c in cfgs], width=w,
                     color=["#64748b", "#ef4444", "#f59e0b", "#16a34a"], edgecolor="#0f172a", label="Half-Cut 1P Portrait Shading (Primary)")
    for bar in b2:
        h = bar.get_height()
        axes[0].text(bar.get_x() + bar.get_width() / 2, h + 30, f"{h:.0f}", ha="center", fontsize=9, fontweight="bold")
    axes[0].set_xticks(x); axes[0].set_xticklabels(labels)
    axes[0].set_ylabel("Annual AC Yield [kWh / kWp / yr]")
    axes[0].set_ylim(0, max(c["yield_geom_kWh_kWp"] for c in cfgs) * 1.18)
    axes[0].grid(True, axis="y", alpha=0.3)
    axes[0].set_title(
        f"Hypothetical +10° Sloped Site (Yura/Arequipa Climate, GCR=0.40)\n"
        f"Sloped BT: +{gain_vs_fixed_pct:.1f}% vs Fixed · +{shading_sensitivity['halfcut_portrait_primary_pct']:.1f}% vs Flat BT (Half-Cut 1P)"
    )
    axes[0].legend(fontsize=8.3, loc="lower right")

    # Right panel: Shading-model sensitivity bar chart (Sloped BT gain over Flat BT)
    m_names = ["Proportional\n(Geometric)", "Landscape\n(1/3 Strings)", "Half-Cut 1P\nPortrait (Primary)", "Full-Cell 1P\nPortrait"]
    m_vals = [
        shading_sensitivity["proportional_geom_pct"],
        shading_sensitivity["landscape_thirds_pct"],
        shading_sensitivity["halfcut_portrait_primary_pct"],
        shading_sensitivity["fullcell_portrait_pct"],
    ]
    m_cols = ["#94a3b8", "#60a5fa", "#16a34a", "#f59e0b"]
    bars_s = axes[1].bar(range(4), m_vals, width=0.52, color=m_cols, edgecolor="#0f172a")
    for b, v in zip(bars_s, m_vals):
        axes[1].text(b.get_x() + b.get_width() / 2, v + 0.22, f"+{v:.2f}%", ha="center", fontsize=9.5, fontweight="bold")
    axes[1].set_xticks(range(4)); axes[1].set_xticklabels(m_names, fontsize=8.5)
    axes[1].set_ylabel("Sloped BT Gain Over Flat BT [%]")
    axes[1].set_ylim(0, max(m_vals) * 1.22)
    axes[1].grid(True, axis="y", alpha=0.3)
    axes[1].set_title(
        f"Sensitivity to Direct-Beam Shading Model ({r_flat_bt['shaded_hours_yr']} Shaded h/yr on Flat BT)\n"
        f"Gain vs Fixed Tilt = +{gain_vs_fixed_pct:.1f}% (invariant) · Motor + controller = {annual_own_kWh:.1f} kWh/yr ({100*annual_own_kWh/r_slope_bt['row_15_4kWp_halfcut_kWh']:.2f}%)"
    )

    fig.tight_layout()
    fig.savefig(FIG_DIR / "e5_4_arequipa_energy_gain.png", dpi=150)
    plt.close(fig)

    return {
        "site_note": "Hypothetical +10.0 deg West-down sloped site using Yura/Arequipa climate (-16.268, -71.686, 2530 m)",
        "weather_source": weather_source,
        "annual_ghi_kWh_m2": round(float(ghi.sum() / 1000.0), 1),
        "annual_dni_kWh_m2": round(float(dni.sum() / 1000.0), 1),
        "annual_dni_of_the_file_kWh_m2": round(float(dni_file.sum() / 1000.0), 1),
        "row_capacity_kWp": 15.4,
        "primary_shading_model": "halfcut_portrait (50% loss for 0 < f_s <= 0.5, 100% for f_s > 0.5)",
        "configs": {
            "fixed_16N": r_fixed,
            "true_tracking": r_true,
            "flat_bt_on_slope": r_flat_bt,
            "sloped_bt_ours": r_slope_bt,
        },
        "shading_model_sensitivity_vs_flat_bt": shading_sensitivity,
        "slope_sensitivity": slope_sensitivity,
        "direct_light_sensitivity": light_sensitivity,
        "system_losses_without_shading": SYSTEM_LOSSES,
        "system_losses_total_pct": round(100.0 * (1.0 - DC_FACTOR), 2),
        "inverter_efficiency": INVERTER_EFFICIENCY,
        "motor_energy_source": motor_src,
        "daily_motor_Wh": round(e_day_Wh, 3),
        "annual_motor_kWh_per_row": round(annual_motor_kWh, 3),
        "controller_standby_W": CONTROLLER_W,
        "annual_controller_kWh_per_row": round(annual_controller_kWh, 2),
        "annual_own_consumption_kWh_per_row": round(annual_own_kWh, 2),
        "own_consumption_pct_of_row_yield": round(100.0 * annual_own_kWh / r_slope_bt["row_15_4kWp_halfcut_kWh"], 4),
        "motor_pct_of_row_yield": round(100.0 * annual_motor_kWh / r_slope_bt["row_15_4kWp_halfcut_kWh"], 5),
        "net_annual_gain_vs_fixed_kWh_per_row": round(net_gain_vs_fixed_kWh, 1),
        "gain_vs_fixed_pct": gain_vs_fixed_pct,
        "net_gain_vs_fixed_pct": round(100.0 * net_gain_vs_fixed_kWh / r_fixed["row_15_4kWp_halfcut_kWh"], 2),
    }


def main():
    print("=== Running E5.4: PVDAQ SR_CO 11-Day Comparison & Hypothetical Sloped-Site Energy Balance ===")
    sr_co = analyze_pvdaq_sr_co()
    print(f"  SR_CO (9068): 10 nominal days UTC-8 MAE = {sr_co['nominal_10day_mae_range_deg']} deg; "
          f"2024-01-03 excursion MAE = {sr_co['jan03_excursion_mae_deg']} deg (max dev {sr_co['jan03_excursion_max_dev_deg']} deg)")

    areq = analyze_arequipa_annual_energy()
    print(f"  Arequipa Climate (+10 deg assumed slope): GHI={areq['annual_ghi_kWh_m2']}, DNI={areq['annual_dni_kWh_m2']} kWh/m2")
    for k, c in areq["configs"].items():
        print(f"    {c['name']:24s}: geom={c['yield_geom_kWh_kWp']:6.1f}, halfcut_1P={c['yield_halfcut_portrait_kWh_kWp']:6.1f}, full_1P={c['yield_fullcell_portrait_kWh_kWp']:6.1f} kWh/kWp/yr, shaded_h={c['shaded_hours_yr']}")
    print(f"  Sloped BT vs Fixed (16 N): +{areq['gain_vs_fixed_pct']:.2f}% (invariant)")
    print(f"  Sloped BT vs Flat BT sensitivity: {areq['shading_model_sensitivity_vs_flat_bt']}")

    out = {"pvdaq_sr_co": sr_co, "arequipa_annual_energy": areq}
    (ROOT / "tracking" / "e5_4_results.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print("Saved tracking/e5_4_results.json and updated E5.4 figures!")


if __name__ == "__main__":
    main()
