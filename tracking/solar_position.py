"""Solar position calculation and independent astronomical validation (Task E1.1).

Site climate reference: Yura, Arequipa, Peru (-16.268° S, -71.686° W, 2,530 m;
Southern Hemisphere climate inspired by Pedro Yasuda's PUCP thesis region).
Terrain slope (+10.0° West-down) and HSAT tracker geometry are hypothetical design assumptions.

References:
  - Reda, I., & Andreas, A. (2004). "Solar Position Algorithm for Solar Radiation
    Applications." NREL/TP-560-34302 (implemented in pvlib nrel_numpy, +-0.0003 deg).
  - NOAA Global Monitoring Laboratory / Meeus, J. (1998). "Astronomical Algorithms."

Convention:
  - zenith: 0 deg at zenith, 90 deg at horizon
  - elevation: 90 - zenith (deg above horizon)
  - azimuth: 0 deg = North, 90 deg = East, 180 deg = South, 270 deg = West
"""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np
import pandas as pd
import pvlib


@dataclass(frozen=True)
class SiteConfig:
    name: str = "Yura_Arequipa_Peru"
    latitude: float = -16.268     # degrees (16°16'05" S, Yura/Arequipa climate reference)
    longitude: float = -71.686    # degrees (71°41'11" W)
    altitude_m: float = 2530.0    # meters above sea level (~2500-2530 m, Yura)
    timezone: str = "America/Lima"  # UTC-5, no DST
    pressure_pa: float = 74565.0  # ISA standard pressure at 2530 m
    temperature_c: float = 15.0   # typical daytime ambient


DEFAULT_SITE = SiteConfig()

REPRESENTATIVE_DAYS = {
    "mar_equinox": "2026-03-20",
    "jun_solstice": "2026-06-21",
    "sep_equinox": "2026-09-22",
    "dec_solstice": "2026-12-21",
}


def get_pvlib_solar_position(
    times: pd.DatetimeIndex,
    site: SiteConfig = DEFAULT_SITE,
) -> pd.DataFrame:
    """Compute reference solar position using pvlib (NREL SPA algorithm)."""
    return pvlib.solarposition.get_solarposition(
        time=times,
        latitude=site.latitude,
        longitude=site.longitude,
        altitude=site.altitude_m,
        pressure=site.pressure_pa,
        temperature=site.temperature_c,
        method="nrel_numpy",
    )


def get_noaa_solar_position(
    times: pd.DatetimeIndex,
    site: SiteConfig = DEFAULT_SITE,
) -> pd.DataFrame:
    """Independent solar position implementation based on NOAA / Meeus equations.

    Used in E1.1 to cross-check pvlib (NREL SPA) with an independent calculation
    and verify timezone, longitude sign, and Southern Hemisphere azimuth handling.
    """
    if times.tz is None:
        raise ValueError("times must be timezone-aware (e.g. America/Lima).")

    utc = times.tz_convert("UTC")
    # Julian Day from Unix epoch (1970-01-01 00:00:00 UTC = JD 2440587.5), unit-safe across pandas versions
    unix_days = (utc - pd.Timestamp("1970-01-01", tz="UTC")) / pd.Timedelta("1D")
    jd = unix_days.to_numpy(dtype=float) + 2440587.5
    # Julian Century from J2000.0
    jc = (jd - 2451545.0) / 36525.0

    # Geometric mean longitude & anomaly of the Sun (deg)
    geom_mean_lon = (280.46646 + jc * (36000.76983 + 0.0003032 * jc)) % 360.0
    geom_mean_anom = 357.52911 + jc * (35999.05029 - 0.0001537 * jc)
    eccent = 0.016708634 - jc * (0.000042037 + 0.0000001267 * jc)

    anom_rad = np.deg2rad(geom_mean_anom)
    sun_eq_ctr = (
        np.sin(anom_rad) * (1.914602 - jc * (0.004817 + 0.000014 * jc))
        + np.sin(2.0 * anom_rad) * (0.019993 - 0.000101 * jc)
        + np.sin(3.0 * anom_rad) * 0.000289
    )
    sun_true_lon = geom_mean_lon + sun_eq_ctr

    # Apparent longitude & mean/corrected obliquity of the ecliptic
    omega = 125.04 - 1934.136 * jc
    sun_app_lon = sun_true_lon - 0.00569 - 0.00478 * np.sin(np.deg2rad(omega))

    mean_obliq = 23.0 + (26.0 + (21.448 - jc * (46.815 + jc * (0.00059 - jc * 0.001813))) / 60.0) / 60.0
    obliq_corr = mean_obliq + 0.00256 * np.cos(np.deg2rad(omega))

    # Solar declination (rad)
    sin_decl = np.sin(np.deg2rad(obliq_corr)) * np.sin(np.deg2rad(sun_app_lon))
    decl_rad = np.arcsin(np.clip(sin_decl, -1.0, 1.0))

    # Equation of time (minutes)
    y = np.tan(np.deg2rad(obliq_corr / 2.0)) ** 2
    lon_rad = np.deg2rad(geom_mean_lon)
    eq_time_min = 4.0 * np.rad2deg(
        y * np.sin(2.0 * lon_rad)
        - 2.0 * eccent * np.sin(anom_rad)
        + 4.0 * eccent * y * np.sin(anom_rad) * np.cos(2.0 * lon_rad)
        - 0.5 * (y ** 2) * np.sin(4.0 * lon_rad)
        - 1.25 * (eccent ** 2) * np.sin(2.0 * anom_rad)
    )

    # True solar time (minutes) & hour angle (deg, negative morning, positive afternoon)
    utc_minutes = utc.hour * 60.0 + utc.minute + utc.second / 60.0 + utc.microsecond / 6e7
    true_solar_time = (utc_minutes + eq_time_min + 4.0 * site.longitude) % 1440.0
    hour_angle_deg = np.where(true_solar_time / 4.0 < 0.0, true_solar_time / 4.0 + 180.0, true_solar_time / 4.0 - 180.0)
    ha_rad = np.deg2rad(hour_angle_deg)

    lat_rad = np.deg2rad(site.latitude)
    cos_zenith = (
        np.sin(lat_rad) * np.sin(decl_rad)
        + np.cos(lat_rad) * np.cos(decl_rad) * np.cos(ha_rad)
    )
    zenith_rad = np.arccos(np.clip(cos_zenith, -1.0, 1.0))
    zenith_deg = np.rad2deg(zenith_rad)
    elevation_deg = 90.0 - zenith_deg

    # Atmospheric refraction correction (NOAA approximation, scaled by local pressure/temp)
    refrac = np.zeros_like(elevation_deg)
    high = elevation_deg > 85.0
    mid = (elevation_deg > 5.0) & (~high)
    low = (elevation_deg > -0.575) & (~mid) & (~high)
    very_low = elevation_deg <= -0.575

    tan_e_mid = np.tan(np.deg2rad(elevation_deg[mid]))
    refrac[mid] = (58.1 / tan_e_mid - 0.07 / (tan_e_mid ** 3) + 0.000086 / (tan_e_mid ** 5)) / 3600.0
    e_low = elevation_deg[low]
    refrac[low] = (1735.0 + e_low * (-518.2 + e_low * (103.4 + e_low * (-12.79 + e_low * 0.711)))) / 3600.0
    refrac[very_low] = (-20.772 / np.tan(np.deg2rad(np.maximum(elevation_deg[very_low], -5.0)))) / 3600.0
    # Pressure/temperature scaling relative to sea-level 101325 Pa, 10 C
    refrac *= (site.pressure_pa / 101325.0) * (283.15 / (273.15 + site.temperature_c))

    apparent_elevation = elevation_deg + refrac
    apparent_zenith = 90.0 - apparent_elevation

    # Solar azimuth (0=N, 90=E, 180=S, 270=W) via robust atan2 in ENU frame
    # East component: -cos(decl) * sin(ha)
    # North component: sin(decl) * cos(lat) - cos(decl) * sin(lat) * cos(ha)
    sin_az_num = -np.cos(decl_rad) * np.sin(ha_rad)
    cos_az_den = np.sin(decl_rad) * np.cos(lat_rad) - np.cos(decl_rad) * np.sin(lat_rad) * np.cos(ha_rad)
    azimuth_deg = np.rad2deg(np.arctan2(sin_az_num, cos_az_den)) % 360.0

    return pd.DataFrame(
        {
            "zenith": zenith_deg,
            "apparent_zenith": apparent_zenith,
            "elevation": elevation_deg,
            "apparent_elevation": apparent_elevation,
            "azimuth": azimuth_deg,
            "declination": np.rad2deg(decl_rad),
            "hour_angle": hour_angle_deg,
        },
        index=times,
    )
