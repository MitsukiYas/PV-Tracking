"""Unit & physics validation tests for Phase E1 (E1.1 - E1.4)."""

from __future__ import annotations

import numpy as np
import pandas as pd
import pvlib
import pytest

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
    compute_shaded_fraction,
    compute_true_tracking_angle,
    interpolate_plc_table,
    compute_ideal_angle_unclamped,
    limit_target_rate,
)


def _year_times(freq: str = "30min") -> pd.DatetimeIndex:
    return pd.date_range("2026-01-01 00:00", "2026-12-31 23:30", freq=freq, tz=DEFAULT_SITE.timezone)


def _day_times(day_str: str, freq: str = "1min") -> pd.DatetimeIndex:
    return pd.date_range(f"{day_str} 00:00", f"{day_str} 23:59", freq=freq, tz=DEFAULT_SITE.timezone)


# ---------------------------------------------------------------------------
# E1.1: Solar position & Southern Hemisphere verification
# ---------------------------------------------------------------------------

def test_e1_1_noaa_matches_pvlib_spa():
    """Independent NOAA/Meeus equations match pvlib NREL SPA across the year."""
    times = _year_times("1h")
    sp_pv = get_pvlib_solar_position(times, DEFAULT_SITE)
    sp_no = get_noaa_solar_position(times, DEFAULT_SITE)

    day_mask = sp_pv["apparent_elevation"] > 5.0
    zen_err = np.abs(sp_pv.loc[day_mask, "apparent_zenith"] - sp_no.loc[day_mask, "apparent_zenith"])
    # Wrap-safe azimuth difference
    az_diff = (sp_pv.loc[day_mask, "azimuth"] - sp_no.loc[day_mask, "azimuth"] + 180.0) % 360.0 - 180.0
    az_err = np.abs(az_diff)

    assert zen_err.mean() < 0.03, f"Mean zenith error too large: {zen_err.mean():.4f} deg"
    assert zen_err.max() < 0.15, f"Max zenith error too large: {zen_err.max():.4f} deg"
    assert az_err.mean() < 0.10, f"Mean azimuth error too large: {az_err.mean():.4f} deg"


def test_e1_1_southern_hemisphere_noon_flip():
    """At 16.25 S (inside Tropic of Capricorn), noon sun is North in June and South in December."""
    jun_noon = pd.DatetimeIndex(["2026-06-21 11:48"], tz=DEFAULT_SITE.timezone)
    dec_noon = pd.DatetimeIndex(["2026-12-21 11:45"], tz=DEFAULT_SITE.timezone)

    sp_jun = get_pvlib_solar_position(jun_noon, DEFAULT_SITE).iloc[0]
    sp_dec = get_pvlib_solar_position(dec_noon, DEFAULT_SITE).iloc[0]

    # June solar noon -> North (azimuth near 0 / 360)
    assert sp_jun["azimuth"] < 15.0 or sp_jun["azimuth"] > 345.0
    assert 48.0 < sp_jun["apparent_elevation"] < 52.0

    # December solar noon -> South of zenith (azimuth near 180, elevation ~82.8 deg)
    assert 165.0 < sp_dec["azimuth"] < 195.0
    assert 80.0 < sp_dec["apparent_elevation"] < 85.0


# ---------------------------------------------------------------------------
# E1.2: True tracking target angle (flat ground, clamped to +-55 deg)
# ---------------------------------------------------------------------------

def test_e1_2_true_tracking_matches_pvlib_full_year():
    """Custom 3D vector true-tracking function matches pvlib singleaxis(backtrack=False)."""
    times = _year_times("30min")
    sp = get_pvlib_solar_position(times, DEFAULT_SITE)

    ours = compute_true_tracking_angle(
        sp["apparent_zenith"],
        sp["azimuth"],
        axis_tilt=DEFAULT_TRACKER.axis_tilt,
        axis_azimuth=DEFAULT_TRACKER.axis_azimuth,
        max_angle=DEFAULT_TRACKER.max_angle,
    )
    ref = pvlib.tracking.singleaxis(
        sp["apparent_zenith"],
        sp["azimuth"],
        axis_tilt=DEFAULT_TRACKER.axis_tilt,
        axis_azimuth=DEFAULT_TRACKER.axis_azimuth,
        max_angle=DEFAULT_TRACKER.max_angle,
        backtrack=False,
    )["tracker_theta"].to_numpy()

    valid = np.isfinite(ref) & np.isfinite(ours)
    diff = np.abs(ours[valid] - ref[valid])
    assert diff.max() < 1e-6, f"Max true-tracking diff vs pvlib: {diff.max():.6f} deg"

    # Sign convention sanity check: morning < 0 (East), afternoon > 0 (West)
    eq_times = pd.DatetimeIndex(["2026-03-20 08:30", "2026-03-20 15:30"], tz=DEFAULT_SITE.timezone)
    sp_eq = get_pvlib_solar_position(eq_times, DEFAULT_SITE)
    ang_eq = compute_true_tracking_angle(sp_eq["apparent_zenith"], sp_eq["azimuth"], max_angle=55.0)
    assert ang_eq[0] < -30.0  # morning East = negative
    assert ang_eq[1] > +30.0  # afternoon West = positive
    assert np.all(np.abs(ours[valid]) <= 55.0 + 1e-9)


# ---------------------------------------------------------------------------
# E1.3: Flat-ground backtracking & zero inter-row shading
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("day_key", list(REPRESENTATIVE_DAYS.keys()))
def test_e1_3_flat_backtracking_matches_pvlib_and_eliminates_shading(day_key):
    """Flat backtracking matches pvlib, eliminates shading, and has smooth transitions."""
    times = _day_times(REPRESENTATIVE_DAYS[day_key], freq="1min")
    sp = get_pvlib_solar_position(times, DEFAULT_SITE)

    ours = compute_backtracking_angle(
        sp["apparent_zenith"],
        sp["azimuth"],
        gcr=DEFAULT_TRACKER.gcr,
        cross_axis_tilt=0.0,
        axis_tilt=0.0,
        axis_azimuth=180.0,
        max_angle=DEFAULT_TRACKER.max_angle,
        min_elevation=None,
        night_stow=np.nan,
    )
    ref = pvlib.tracking.singleaxis(
        sp["apparent_zenith"],
        sp["azimuth"],
        axis_tilt=0.0,
        axis_azimuth=180.0,
        max_angle=DEFAULT_TRACKER.max_angle,
        backtrack=True,
        gcr=DEFAULT_TRACKER.gcr,
        cross_axis_tilt=0.0,
    )["tracker_theta"].to_numpy()

    valid = np.isfinite(ref) & np.isfinite(ours)
    assert np.abs(ours[valid] - ref[valid]).max() < 1e-6

    # Ray-trace shading verification for sun above 2 deg (REQ-05)
    day_mask = sp["apparent_elevation"].to_numpy() >= DEFAULT_TRACKER.min_elevation
    shaded_bt = compute_shaded_fraction(
        ours[day_mask],
        sp["apparent_zenith"].to_numpy()[day_mask],
        sp["azimuth"].to_numpy()[day_mask],
        width_m=DEFAULT_TRACKER.width_m,
        pitch_m=DEFAULT_TRACKER.pitch_m,
        cross_axis_tilt=0.0,
    )
    assert shaded_bt.max() < 1e-6, f"Unexpected shading during flat backtracking: {shaded_bt.max():.4f}"

    # Verify true tracking WITHOUT backtracking DOES shade at low sun
    true_ang = compute_true_tracking_angle(sp["apparent_zenith"], sp["azimuth"], max_angle=55.0)
    shaded_true = compute_shaded_fraction(
        true_ang[day_mask],
        sp["apparent_zenith"].to_numpy()[day_mask],
        sp["azimuth"].to_numpy()[day_mask],
        width_m=DEFAULT_TRACKER.width_m,
        pitch_m=DEFAULT_TRACKER.pitch_m,
        cross_axis_tilt=0.0,
    )
    assert shaded_true.max() > 0.50, "Expected severe shading under true tracking without backtracking"

    # Smoothness check: max rate of change during daytime tracking is well below
    # tracker slew capability (0.50 deg/s = 30 deg/min) and has no step discontinuities
    diffs = np.abs(np.diff(ours[day_mask]))
    assert diffs.max() < 3.0, f"Discontinuity detected in flat backtracking: max jump {diffs.max():.3f} deg/min"


# ---------------------------------------------------------------------------
# E1.4: Sloped-ground (10 deg) backtracking, penalty of ignoring slope, PLC table
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("day_key", list(REPRESENTATIVE_DAYS.keys()))
def test_e1_4_sloped_backtracking_matches_pvlib_and_prevents_shading(day_key):
    """10-deg sloped backtracking matches pvlib, gives 0% shade, while ignoring slope causes severe shade."""
    times = _day_times(REPRESENTATIVE_DAYS[day_key], freq="1min")
    sp = get_pvlib_solar_position(times, DEFAULT_SITE)

    ours_sloped = compute_backtracking_angle(
        sp["apparent_zenith"],
        sp["azimuth"],
        gcr=DEFAULT_TRACKER.gcr,
        cross_axis_tilt=DEFAULT_TRACKER.cross_axis_tilt,
        axis_tilt=0.0,
        axis_azimuth=180.0,
        max_angle=DEFAULT_TRACKER.max_angle,
        min_elevation=None,
        night_stow=np.nan,
    )
    ref_sloped = pvlib.tracking.singleaxis(
        sp["apparent_zenith"],
        sp["azimuth"],
        axis_tilt=0.0,
        axis_azimuth=180.0,
        max_angle=DEFAULT_TRACKER.max_angle,
        backtrack=True,
        gcr=DEFAULT_TRACKER.gcr,
        cross_axis_tilt=DEFAULT_TRACKER.cross_axis_tilt,
    )["tracker_theta"].to_numpy()

    valid = np.isfinite(ref_sloped) & np.isfinite(ours_sloped)
    assert np.abs(ours_sloped[valid] - ref_sloped[valid]).max() < 1e-6

    day_mask = sp["apparent_elevation"].to_numpy() >= DEFAULT_TRACKER.min_elevation
    # 1. Slope-aware algorithm on 10-deg sloped terrain -> 0% shading!
    shaded_aware = compute_shaded_fraction(
        ours_sloped[day_mask],
        sp["apparent_zenith"].to_numpy()[day_mask],
        sp["azimuth"].to_numpy()[day_mask],
        width_m=DEFAULT_TRACKER.width_m,
        pitch_m=DEFAULT_TRACKER.pitch_m,
        cross_axis_tilt=DEFAULT_TRACKER.cross_axis_tilt,
    )
    assert shaded_aware.max() < 1e-6, f"Sloped backtracking still shaded: {shaded_aware.max():.4f}"

    # 2. Ignoring slope (running flat algorithm on 10-deg sloped terrain) -> significant morning shading!
    ours_flat = compute_backtracking_angle(
        sp["apparent_zenith"],
        sp["azimuth"],
        gcr=DEFAULT_TRACKER.gcr,
        cross_axis_tilt=0.0,
        max_angle=DEFAULT_TRACKER.max_angle,
        min_elevation=None,
        night_stow=np.nan,
    )
    shaded_ignored = compute_shaded_fraction(
        ours_flat[day_mask],
        sp["apparent_zenith"].to_numpy()[day_mask],
        sp["azimuth"].to_numpy()[day_mask],
        width_m=DEFAULT_TRACKER.width_m,
        pitch_m=DEFAULT_TRACKER.pitch_m,
        cross_axis_tilt=DEFAULT_TRACKER.cross_axis_tilt,
    )
    assert shaded_ignored.max() > 0.35, "Expected significant shading when slope is ignored"


def _table_every_second(day_key, name, slope):
    """Target that the PLC gets from its table, with the ideal angle and the shade, every second of the day."""
    table = pd.read_csv("tracking/plc_angle_table.csv")[f"{day_key}_{name}_deg"].to_numpy()
    seconds = np.arange(5 * 3600, 19 * 3600)
    sp = get_pvlib_solar_position(pd.Timestamp(REPRESENTATIVE_DAYS[day_key], tz=DEFAULT_SITE.timezone)
                                  + pd.to_timedelta(seconds, unit="s"), DEFAULT_SITE)
    day = sp["apparent_elevation"].to_numpy() >= DEFAULT_TRACKER.min_elevation
    zen, az = sp["apparent_zenith"].to_numpy()[day], sp["azimuth"].to_numpy()[day]
    target = interpolate_plc_table(table, seconds[day] / 60.0)
    ideal = compute_backtracking_angle(zen, az, cross_axis_tilt=slope, clamp_sub_slope=slope != 0.0)
    shade = compute_shaded_fraction(target, zen, az, cross_axis_tilt=slope)
    # Height of the sun over the plane of the ground, in the plane across the rows
    over_ground = 90.0 - np.abs(compute_ideal_angle_unclamped(zen, az) - slope)
    pv = pvlib.tracking.singleaxis(zen, az, axis_tilt=0.0, axis_azimuth=180.0, max_angle=DEFAULT_TRACKER.max_angle,
                                   backtrack=True, gcr=DEFAULT_TRACKER.gcr, cross_axis_tilt=slope)["tracker_theta"]
    return target, ideal, shade, over_ground, np.asarray(pv)


@pytest.mark.parametrize("name, slope", [("sloped", 10.0), ("flat", 0.0)])
@pytest.mark.parametrize("day_key", list(REPRESENTATIVE_DAYS))
def test_req05_plc_target_speed_shade_and_pvlib(day_key, name, slope):
    """REQ-05 on the tables of the PLC: at most 3 deg/min, no shade, and pvlib within 0.15 deg on average."""
    target, ideal, shade, over_ground, pv = _table_every_second(day_key, name, slope)
    assert np.abs(np.diff(target)).max() * 60.0 <= 3.0

    # At less than 0.5 deg over the ground, a rounding of 0.1 deg shades a row that gets almost no light
    assert shade[over_ground > 0.5].max() < 0.005
    grazing = (over_ground > 0.0) & (over_ground <= 0.5)
    assert (shade[grazing] > 0.005).sum() < 60, "lasts less than a minute"

    assert np.abs(target - pv)[over_ground > 0.0].mean() < 0.15
    late = np.abs(target - ideal)
    assert late.max() < 4.0 and (late > 0.1).sum() < 5 * 60, "back on the ideal angle in less than 5 minutes"
    if name == "sloped":
        assert np.abs(np.diff(ideal)).max() * 60.0 > 10.0, "without the limit the ideal angle is much faster"


def test_req05_limited_angle_is_never_steeper_than_the_ideal_one():
    """The limit works in both directions and in any month, on slopes down to the West and to the East."""
    for date in pd.date_range("2026-01-15", periods=12, freq="MS") + pd.Timedelta(days=14):
        times = pd.date_range(date, periods=17280, freq="5s", tz=DEFAULT_SITE.timezone)
        sp = get_pvlib_solar_position(times, DEFAULT_SITE)
        sp = sp[sp["apparent_elevation"] >= 0.0]
        for slope in (10.0, 0.0, -10.0):
            ideal = compute_backtracking_angle(sp["apparent_zenith"], sp["azimuth"], cross_axis_tilt=slope, clamp_sub_slope=True)
            lim = limit_target_rate(ideal, 5.0, slope)
            assert np.abs(np.diff(lim)).max() * 12.0 <= 2.9 + 1e-6
            assert (np.abs(lim - slope) <= np.abs(ideal - slope) + 1e-9).all()
            assert compute_shaded_fraction(lim, sp["apparent_zenith"], sp["azimuth"], cross_axis_tilt=slope)[
                np.abs(compute_ideal_angle_unclamped(sp["apparent_zenith"], sp["azimuth"]) - slope) < 89.5].max() < 1e-6


def test_e1_4_plc_lookup_table_interpolation_accuracy(tmp_path):
    """1-minute INT (0.01 deg) PLC table tracks continuous sloped curve within 0.05 deg MAE even at 30 s midpoints."""
    df = build_plc_lookup_tables(
        REPRESENTATIVE_DAYS,
        DEFAULT_SITE,
        DEFAULT_TRACKER,
        step_minutes=1,
        csv_path=tmp_path / "plc_table.csv",
        st_path=tmp_path / "plc_table.st",
    )
    assert len(df) == 1440
    assert (tmp_path / "plc_table.st").exists()

    for label, day_str in REPRESENTATIVE_DAYS.items():
        # Evaluate at 30-second resolution (includes midpoints between 1-min table entries!)
        times = pd.date_range(f"{day_str} 00:00", f"{day_str} 23:59:30", freq="30s", tz=DEFAULT_SITE.timezone)
        sp = get_pvlib_solar_position(times, DEFAULT_SITE)
        exact = compute_backtracking_angle(
            sp["apparent_zenith"],
            sp["azimuth"],
            gcr=DEFAULT_TRACKER.gcr,
            cross_axis_tilt=DEFAULT_TRACKER.cross_axis_tilt,
            max_angle=DEFAULT_TRACKER.max_angle,
            min_elevation=DEFAULT_TRACKER.min_elevation,
            night_stow=DEFAULT_TRACKER.night_stow,
            clamp_sub_slope=True,
        )
        mins = times.hour * 60.0 + times.minute + times.second / 60.0
        interp = interpolate_plc_table(df[f"{label}_sloped_deg"].to_numpy(), mins, step_minutes=1)
        day = sp["apparent_elevation"].to_numpy() >= DEFAULT_TRACKER.min_elevation
        err = np.abs(exact[day] - interp[day])
        assert err.mean() < 0.02, f"{label}: PLC table MAE too high: {err.mean():.4f} deg"
        assert np.percentile(err, 99) < 0.05, f"{label}: PLC table P99 error too high: {np.percentile(err, 99):.4f} deg"


def test_e5_4_direct_light_agrees_with_the_sun():
    """The DNI of the PVGIS file belongs to HH:00 and its GHI to HH:30. The energy analysis must not mix them."""
    from tracking.e5_4_real_plant_and_energy import direct_and_diffuse, load_tmy
    tmy, _ = load_tmy(-16.268, -71.686)
    tmy.index = pd.date_range("2026-01-01 00:00", periods=len(tmy), freq="1h", tz="UTC")
    sun = pvlib.solarposition.get_solarposition(tmy.index + pd.Timedelta(minutes=30), -16.268, -71.686, altitude=2530.0)
    sun.index = tmy.index
    cos_z = np.cos(np.radians(sun["apparent_zenith"])).clip(lower=0.0)
    dni, dhi = direct_and_diffuse(tmy["ghi"], tmy["dhi"], sun["apparent_zenith"])
    morning = sun["azimuth"] < 180.0

    assert (tmy["ghi"] - dni * cos_z - dhi).abs().max() < 0.01
    assert dni.max() < 1150.0 < tmy["dni"].max()          # clear sky at this altitude: about 1070 W/m2
    file_ratio = tmy["dni"][morning].sum() / tmy["dni"][~morning].sum()
    ratio = dni[morning].sum() / dni[~morning].sum()
    ghi_ratio = tmy["ghi"][morning].sum() / tmy["ghi"][~morning].sum()
    assert abs(ratio - ghi_ratio) < 0.15 < abs(file_ratio - ghi_ratio)
