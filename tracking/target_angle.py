"""Single-axis solar tracking and sloped-ground backtracking algorithm (E1.2-E1.4).

Geometry & Sign Conventions (matched 1:1 with pvlib.tracking.singleaxis):
  - Tracker axis: horizontal N-S torque tube (axis_tilt = 0 deg, axis_azimuth = 180 deg).
  - Rotation angle theta (deg): right-hand rule about the South-pointing axis:
      * theta =  0 deg : horizontal (flat)
      * theta <  0 deg : tilted East (morning sun)
      * theta >  0 deg : tilted West (afternoon sun)
  - Travel limits: [-max_angle, +max_angle] = [-55.0, +55.0] deg.
  - Cross-axis terrain slope beta_c (deg, `cross_axis_tilt`):
      * Right-hand rule about the same axis:
        beta_c = +10.0 deg means the ground slopes DOWN toward the West
        (East rows are higher than West rows by P * sin(beta_c)).
      * Distinct from along-axis slope (`axis_tilt`), which tilts the torque tube itself.

Reference:
  Anderson, K., & Mikofski, M. (2020). "Slope-Aware Backtracking for Single-Axis Trackers."
  NREL Technical Report NREL/TP-5K00-76626.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import numpy as np
import pandas as pd


@dataclass(frozen=True)
class TrackerConfig:
    axis_tilt: float = 0.0          # deg (horizontal torque tube)
    axis_azimuth: float = 180.0     # deg (North-South axis pointing South)
    max_angle: float = 55.0         # deg (software travel limit, REQ-01)
    width_m: float = 2.28           # m (1P module chord width)
    pitch_m: float = 5.70           # m (center-to-center row pitch)
    cross_axis_tilt: float = 10.0   # deg (West-down cross-axis terrain slope)
    min_elevation: float = 2.0      # deg (sunrise/sunset twilight threshold, REQ-06)
    night_stow: float = 0.0         # deg (horizontal rest stow, REQ-06)
    max_target_rate: float = 2.9    # deg/min (speed limit of the PLC target; REQ-05 allows 3.0)

    @property
    def gcr(self) -> float:
        return self.width_m / self.pitch_m


DEFAULT_TRACKER = TrackerConfig()


def _sun_to_tracker_frame(
    apparent_zenith: np.ndarray,
    azimuth: np.ndarray,
    axis_tilt: float = 0.0,
    axis_azimuth: float = 180.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Project unit sun vector into the tracker-axis coordinate frame (x_t, y_t, z_t).

    Tracker frame definition (right-handed, matching pvlib/Anderson & Mikofski 2020):
      - y_t: along the tracker rotation axis (azimuth = axis_azimuth, tilted down by axis_tilt)
      - x_t: horizontal perpendicular to axis (for axis_azimuth=180 deg, x_t points West)
      - z_t: normal to tracker plane at theta=0 (for axis_tilt=0 deg, z_t points Up)
    """
    zen = np.deg2rad(np.asarray(apparent_zenith, dtype=float))
    az = np.deg2rad(np.asarray(azimuth, dtype=float))
    at = np.deg2rad(axis_tilt)
    aa = np.deg2rad(axis_azimuth)

    # Sun vector in ENU (x=East, y=North, z=Up)
    sx = np.sin(zen) * np.sin(az)
    sy = np.sin(zen) * np.cos(az)
    sz = np.cos(zen)

    # Rotate around Z so tracker axis azimuth aligns with +y_t,
    # then tilt around x_t by axis_tilt.
    # For axis_azimuth = 180 deg (South): x_t = -East = West, y_t = -North = South, z_t = Up.
    x_rot = sx * np.cos(aa) - sy * np.sin(aa)
    y_rot = sx * np.sin(aa) + sy * np.cos(aa)
    z_rot = sz

    x_t = x_rot
    y_t = y_rot * np.cos(at) - z_rot * np.sin(at)
    z_t = y_rot * np.sin(at) + z_rot * np.cos(at)
    return x_t, y_t, z_t


def compute_ideal_angle_unclamped(
    apparent_zenith: np.ndarray | pd.Series,
    azimuth: np.ndarray | pd.Series,
    axis_tilt: float = 0.0,
    axis_azimuth: float = 180.0,
) -> np.ndarray:
    """Compute unclamped true-tracking angle theta_T (deg) from 3D sun geometry."""
    x_t, _, z_t = _sun_to_tracker_frame(
        apparent_zenith, azimuth, axis_tilt=axis_tilt, axis_azimuth=axis_azimuth
    )
    # Positive theta rotates panel normal (+z_t) toward +x_t (West for axis_azimuth=180).
    return np.rad2deg(np.arctan2(x_t, z_t))


def compute_true_tracking_angle(
    apparent_zenith: np.ndarray | pd.Series,
    azimuth: np.ndarray | pd.Series,
    axis_tilt: float = 0.0,
    axis_azimuth: float = 180.0,
    max_angle: float = 55.0,
    night_value: float = np.nan,
) -> np.ndarray:
    """True-tracking angle clamped to [-max_angle, +max_angle] (Task E1.2)."""
    zen = np.asarray(apparent_zenith, dtype=float)
    theta_t = compute_ideal_angle_unclamped(
        zen, azimuth, axis_tilt=axis_tilt, axis_azimuth=axis_azimuth
    )
    theta = np.clip(theta_t, -max_angle, max_angle)
    theta = np.where(zen >= 90.0, night_value, theta)
    return theta


def compute_backtracking_angle(
    apparent_zenith: np.ndarray | pd.Series,
    azimuth: np.ndarray | pd.Series,
    gcr: float = 0.40,
    cross_axis_tilt: float = 0.0,
    axis_tilt: float = 0.0,
    axis_azimuth: float = 180.0,
    max_angle: float = 55.0,
    min_elevation: float | None = None,
    night_stow: float = 0.0,
    clamp_sub_slope: bool = False,
) -> np.ndarray:
    """Slope-aware single-axis backtracking angle (Tasks E1.3 & E1.4).

    Implements Anderson & Mikofski (2020) NREL/TP-5K00-76626 (doi:10.2172/1660126)
    and Lorenzo et al. (2011) (doi:10.1002/pip.1085), matching pvlib.tracking.singleaxis:
      1. Compute unclamped true-tracking angle theta_T in the tracker cross-axis plane.
      2. With GCR = W / P_horizontal, P_sloped = P_horizontal / cos(beta_c), so:
           ratio = |cos(theta_T - beta_c)| / (gcr * cos(beta_c))
         Backtracking correction (Eq. 14):
           theta_c = arccos(ratio)   when ratio < 1
           theta   = theta_T - sign(theta_T) * theta_c
      3. Sub-slope handling (`clamp_sub_slope`):
         When cos(theta_T - beta_c) <= 0, the sun is geometrically below the uphill
         terrain plane (e.g., morning elev < 10 deg on a +10 deg West-down slope;
         see pvlib GH #824). Setting `clamp_sub_slope=False` reproduces pvlib exactly
         for validation; setting `clamp_sub_slope=True` (for the PLC lookup table)
         holds the panel parallel to the slope (`beta_c`) until the sun clears the
         uphill terrain, avoiding an unnecessary morning reversal through gear backlash.
      4. Clamp to [-max_angle, +max_angle] and apply night_stow below min_elevation.
    """
    zen = np.asarray(apparent_zenith, dtype=float)
    theta_t = compute_ideal_angle_unclamped(
        zen, azimuth, axis_tilt=axis_tilt, axis_azimuth=axis_azimuth
    )

    beta_c = float(cross_axis_tilt)
    beta_rad = np.deg2rad(beta_c)
    rel_deg = theta_t - beta_c
    rel_rad = np.deg2rad(rel_deg)
    cos_rel = np.cos(rel_rad)

    gcr_eff = float(gcr) * np.cos(beta_rad)
    ratio = np.abs(cos_rel) / gcr_eff

    is_bt = ratio < 1.0
    theta_c_deg = np.zeros_like(theta_t)
    theta_c_deg[is_bt] = np.rad2deg(np.arccos(np.clip(ratio[is_bt], -1.0, 1.0)))

    # Match pvlib singleaxis sign convention exactly (-sign(omega_ideal))
    theta = theta_t - np.sign(theta_t) * theta_c_deg

    # Optional practical PLC guard: when sun is below the uphill terrain plane
    # (cos(theta_T - beta_c) <= 0), hold parallel to terrain slope (beta_c).
    if clamp_sub_slope:
        theta = np.where(cos_rel <= 0.0, beta_c, theta)

    # Clamp to mechanical/software limits
    theta = np.clip(theta, -max_angle, max_angle)

    # Night / twilight stow condition
    if min_elevation is None:
        is_night = zen >= 90.0
    else:
        is_night = (90.0 - zen) < min_elevation

    theta = np.where(is_night, night_stow, theta)
    return theta


def limit_target_rate(theta: np.ndarray, step_s: float, cross_axis_tilt: float, max_rate: float = 2.9) -> np.ndarray:
    """Limit the speed of the target angle [deg/min] without adding shade between rows (REQ-05).

    The ideal angle turns very fast where backtracking begins or ends (10 deg/min and more on the slope). The
    result is the largest tilt from the ground slope that changes no faster than max_rate and never passes the
    ideal one. The row is therefore always on the flatter side, where it does not shade its neighbour: it arrives
    late in the morning and leaves early in the evening.
    """
    tilt = np.asarray(theta, dtype=float) - cross_axis_tilt
    step = max_rate * step_s / 60.0
    lim = np.abs(tilt)
    for i in range(1, len(lim)):
        lim[i] = min(lim[i], lim[i - 1] + step)
    for i in range(len(lim) - 2, -1, -1):
        lim[i] = min(lim[i], lim[i + 1] + step)
    return cross_axis_tilt + np.sign(tilt) * lim


def compute_shaded_fraction(
    tracker_theta: np.ndarray | pd.Series,
    apparent_zenith: np.ndarray | pd.Series,
    azimuth: np.ndarray | pd.Series,
    width_m: float = 2.28,
    pitch_m: float = 5.70,
    cross_axis_tilt: float = 0.0,
    axis_tilt: float = 0.0,
    axis_azimuth: float = 180.0,
) -> np.ndarray:
    """Independent 2D cross-section geometric ray-trace of inter-row shading.

    Models a row centered at the origin O = (0, 0) in the (x_t, z_t) cross-axis plane,
    flanked by two identical parallel neighbor rows along the sloped terrain:
      - Down-slope neighbor (+x_t direction): C_+ = (+P cos(beta_c), -P sin(beta_c))
      - Up-slope neighbor   (-x_t direction): C_- = (-P cos(beta_c), +P sin(beta_c))

    A ray from the top/sun-facing edge of the obstructing neighbor row travels in the
    anti-sun direction (-s_x, -s_z) and intersects the infinite line of the target row.
    Returns the fraction of collector width W in [0.0, 1.0] shaded by neighbors.
    """
    zen = np.asarray(apparent_zenith, dtype=float)
    th = np.deg2rad(np.asarray(tracker_theta, dtype=float))
    x_t, _, z_t = _sun_to_tracker_frame(
        zen, azimuth, axis_tilt=axis_tilt, axis_azimuth=axis_azimuth
    )

    beta = np.deg2rad(cross_axis_tilt)
    half_w = 0.5 * width_m

    # Panel tangent unit vector t = (cos(theta), -sin(theta)) along +x_t when theta=0
    # Panel normal  unit vector n = (sin(theta),  cos(theta)) pointing toward +z_t at theta=0
    tx = np.cos(th)
    tz = -np.sin(th)
    nx = np.sin(th)
    nz = np.cos(th)

    # Sun direction in cross-axis plane: d = (x_t, z_t)
    # Ray from obstructing neighbor corner P_obs along -d intersects target panel line
    # P(u) = u * t (for u in [-W/2, +W/2]) when:
    #   (P_obs - lambda * d) . n = 0  =>  lambda = (P_obs . n) / (d . n)
    #   and intersection coordinate along target panel is u = (P_obs - lambda * d) . t
    d_dot_n = x_t * nx + z_t * nz

    shaded = np.zeros_like(th, dtype=float)

    for sign_neighbor in (+1.0, -1.0):
        # Neighbor row center along terrain slope beta_c (GCR = W / P_horizontal)
        cx = sign_neighbor * pitch_m
        cz = -sign_neighbor * pitch_m * np.tan(beta)

        # Neighbor endpoints: u_n in {-half_w, +half_w}
        p1x, p1z = cx - half_w * tx, cz - half_w * tz
        p2x, p2z = cx + half_w * tx, cz + half_w * tz

        # Only consider daytime points where sun is in front of panel (d_dot_n > 1e-9)
        valid = (zen < 90.0) & (d_dot_n > 1e-9) & np.isfinite(th)
        if not np.any(valid):
            continue

        # Project both endpoints of the neighbor row onto the target panel line
        lam1 = (p1x * nx + p1z * nz) / np.where(valid, d_dot_n, 1.0)
        lam2 = (p2x * nx + p2z * nz) / np.where(valid, d_dot_n, 1.0)

        # Shadow is cast only from points in front of the target panel (lambda > 0)
        u1 = (p1x - lam1 * x_t) * tx + (p1z - lam1 * z_t) * tz
        u2 = (p2x - lam2 * x_t) * tx + (p2z - lam2 * z_t) * tz

        # If both endpoints have lambda <= 0, this neighbor is behind the sun ray
        casts = valid & ((lam1 > 1e-9) | (lam2 > 1e-9))

        # When only one endpoint is in front, clip the shadow segment at the panel plane
        # (for parallel identical rows, if the neighbor is on the sun side, both endpoints
        # project cleanly or the leading edge enters [-half_w, +half_w]).
        u_lo = np.minimum(u1, u2)
        u_hi = np.maximum(u1, u2)

        # Handle case where one endpoint has lambda <= 0 (neighbor straddles target plane)
        one_behind = casts & ((lam1 <= 0.0) ^ (lam2 <= 0.0))
        if np.any(one_behind):
            # Take the edge with positive lambda and extend toward the sunward end
            u_pos = np.where(lam1 > 0.0, u1, u2)
            sun_sign = np.sign(x_t * tx + z_t * tz)
            u_lo = np.where(one_behind & (sun_sign >= 0), u_pos, u_lo)
            u_hi = np.where(one_behind & (sun_sign >= 0), half_w, u_hi)
            u_lo = np.where(one_behind & (sun_sign < 0), -half_w, u_lo)
            u_hi = np.where(one_behind & (sun_sign < 0), u_pos, u_hi)

        overlap = np.maximum(0.0, np.minimum(u_hi, half_w) - np.maximum(u_lo, -half_w))
        frac = np.where(casts, overlap / width_m, 0.0)
        shaded = np.maximum(shaded, np.clip(frac, 0.0, 1.0))

    return shaded


def build_plc_lookup_tables(
    dates: dict[str, str],
    site,
    tracker: TrackerConfig = DEFAULT_TRACKER,
    step_minutes: int = 1,
    csv_path: Path | None = None,
    st_path: Path | None = None,
) -> pd.DataFrame:
    """Generate PLC angle lookup tables (0.01 deg scaled INT) for representative days.

    Produces:
      - CSV table with minute_of_day, solar elevation, flat angle, and sloped angle
      - IEC 61131-3 Structured Text (`CONSTANT ARRAY`) ready for OpenPLC v4 (Phase E3)
    """
    from tracking.solar_position import get_pvlib_solar_position

    n_pts = 1440 // step_minutes
    minutes = np.arange(0, 1440, step_minutes)
    cols: dict[str, np.ndarray] = {"minute_of_day": minutes}

    for label, day_str in dates.items():
        # Calculated every second, limited in speed, and then sampled at the table points
        times = pd.date_range(f"{day_str} 00:00", periods=86400, freq="1s", tz=site.timezone)
        sp = get_pvlib_solar_position(times, site)
        sun_up = sp["apparent_elevation"].to_numpy() >= 0.0
        angles = {}
        for mode, slope in (("flat", 0.0), ("sloped", tracker.cross_axis_tilt)):
            th = compute_backtracking_angle(
                sp["apparent_zenith"],
                sp["azimuth"],
                gcr=tracker.gcr,
                cross_axis_tilt=slope,
                axis_tilt=tracker.axis_tilt,
                axis_azimuth=tracker.axis_azimuth,
                max_angle=tracker.max_angle,
                min_elevation=0.0,
                night_stow=tracker.night_stow,
                clamp_sub_slope=slope != 0.0,
            )
            th[sun_up] = limit_target_rate(th[sun_up], 1.0, slope, tracker.max_target_rate)
            angles[mode] = th[:: 60 * step_minutes]
        sp = sp.iloc[:: 60 * step_minutes]
        th_flat, th_sloped = angles["flat"], angles["sloped"]
        is_day = (sp["apparent_elevation"].to_numpy() >= tracker.min_elevation).astype(int)
        cols[f"{label}_elev_deg"] = np.round(sp["apparent_elevation"].to_numpy(), 3)
        cols[f"{label}_is_day"] = is_day
        cols[f"{label}_flat_deg"] = np.round(th_flat, 3)
        cols[f"{label}_sloped_deg"] = np.round(th_sloped, 3)

    df = pd.DataFrame(cols)
    if csv_path is not None:
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        df.to_csv(csv_path, index=False)

    if st_path is not None:
        st_path.parent.mkdir(parents=True, exist_ok=True)
        lines = [
            "(* Auto-generated by tracking/target_angle.py for OpenPLC v4 (Phase E1.4 -> E3.3) *)",
            f"(* Site: {site.name} ({site.latitude} deg, {site.longitude} deg, {site.altitude_m} m) *)",
            f"(* Tracker: W={tracker.width_m} m, P={tracker.pitch_m} m, GCR={tracker.gcr:.2f}, "
            f"cross_axis_tilt={tracker.cross_axis_tilt} deg, max_angle=+-{tracker.max_angle} deg, max rate={tracker.max_target_rate} deg/min *)",
            f"(* Resolution: {step_minutes} min ({n_pts} points/day, index 0..{n_pts-1}) *)",
            "(* Scaling: INT in 0.01 deg (e.g., -5500 = -55.00 deg, +5500 = +55.00 deg) *)",
            "",
        ]
        for label in dates.keys():
            for mode in ("flat", "sloped"):
                arr = np.rint(df[f"{label}_{mode}_deg"].to_numpy() * 100.0).astype(int)
                arr_name = f"TBL_{label.upper()}_{mode.upper()}_CDEG"
                lines.append(f"{arr_name} : ARRAY[0..{n_pts-1}] OF INT := [")
                for i in range(0, n_pts, 12):
                    chunk = ", ".join(f"{v:6d}" for v in arr[i : i + 12])
                    sep = "," if i + 12 < n_pts else ""
                    lines.append(f"    {chunk}{sep}")
                lines.append("];")
                lines.append("")
        st_path.write_text("\n".join(lines), encoding="utf-8")

    return df


def interpolate_plc_table(
    table_deg: np.ndarray,
    minute_of_day: np.ndarray | float,
    step_minutes: int = 1,
) -> np.ndarray:
    """Exact replica of the PLC linear interpolation on the 0.01-deg INT lookup table."""
    m = np.asarray(minute_of_day, dtype=float) % 1440.0
    n = len(table_deg)
    # Quantize table values to 0.01 deg INT exactly as stored in PLC
    q_tbl = np.rint(table_deg * 100.0) / 100.0
    idx0 = np.floor(m / step_minutes).astype(int) % n
    idx1 = (idx0 + 1) % n
    frac = (m - idx0 * step_minutes) / step_minutes
    return q_tbl[idx0] + frac * (q_tbl[idx1] - q_tbl[idx0])
