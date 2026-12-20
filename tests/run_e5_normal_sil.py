"""Closed-loop live SiL Normal Test Suite (Task E5.2: NT-01, NT-02, NT-03a, NT-03b, NT-05).

Runs exact tracker_params.m RK4 plant dynamics (dt = 5 ms) in closed loop with:
  - LIVE OpenPLC Runtime v4 (127.0.0.1:502, Modbus TCP)
  - LIVE FUXA SCADA (http://127.0.0.1:8081)
Produces tests/e5_normal_results.json and tests/figures/e5_normal_tests.png.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import time
import numpy as np
import requests
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pymodbus.client import ModbusTcpClient

ROOT = Path(__file__).resolve().parent.parent
FIG_DIR = ROOT / "tests" / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)
FUXA_URL = "http://127.0.0.1:8081"
IDLE_STEP_S = 6.0  # simulated seconds between PLC exchanges while the motor is off in daytime


def _u16(v: int) -> int:
    return int(v) & 0xFFFF


def _i16(v: int) -> int:
    v = int(v) & 0xFFFF
    return v - 65536 if v >= 32768 else v


# Exact mirror of model/tracker_params.m (single source of truth values verified in Phase E2)
P = {
    "rho_air": 101325.0 * (1.0 - 2.25577e-5 * 2530.0) ** 5.25588 / (287.05 * 288.15),
    "g": 9.81,
    "W": 2.28,
    "area": 2.28 * (28 * 1.15),
    "m_mod": 28 * 32.0,
    "h_cg": 0.08,
    "e_lat": 0.015,
    "J_load": 28 * 32.0 * (2.28 ** 2 / 12.0 + 0.08 ** 2) + 420.0 * (0.25 ** 2),
    "T_coulomb": 120.0,
    "B_viscous": 800.0,
    "w_tanh": 1e-4,
    "soft_rad": math.radians(55.0),
    "hard_rad": math.radians(60.0),
    "K_stop": 5.0e5,
    "B_stop": 2.0e4,
    "Cm_sin": 0.22,
    "Cm_stow": 0.035,
    "V_nom": 24.0,
    "R_a": 0.45,
    "K_t": 0.098,
    "K_e": 0.098,
    "J_m": 1.8e-4,
    "B_m": 8.0e-5,
    "T_m0": 0.098,
    "I_limit": 16.0,
    "N": 27000.0,
    "eta_fwd": 0.38,
    "half_bl": 0.5 * math.radians(0.40),
    "K_mesh": 1.5e6,
    "B_mesh": 3.5e4,
    "incl_offset": 0.10,
    "incl_noise": 0.05,
    "incl_tau": 0.15,
    "curr_offset": 0.02,
    "dt": 0.005,
}


def plant_ode(y: np.ndarray, u_cmd: float, wind_speed: float, wind_dir: float, motor_jam: bool = False):
    th_r, w_r, th_g, w_m, incl_f = y
    u = max(-1.0, min(1.0, u_cmd))
    energized = abs(u) >= 0.01
    w_g = 0.0 if ((not energized) or motor_jam) else (w_m / P["N"])

    delta = th_g - th_r
    dw = w_g - w_r
    if delta > P["half_bl"]:
        T_mesh = max(0.0, P["K_mesh"] * (delta - P["half_bl"]) + P["B_mesh"] * dw)
    elif delta < -P["half_bl"]:
        T_mesh = min(0.0, P["K_mesh"] * (delta + P["half_bl"]) + P["B_mesh"] * dw)
    else:
        T_mesh = 0.0

    V_arm = u * P["V_nom"]
    if not energized:
        I_m, P_el, dw_m = 0.0, 0.0, -200.0 * w_m
    elif motor_jam:
        I_m = max(-P["I_limit"], min(P["I_limit"], V_arm / P["R_a"]))
        P_el, dw_m = abs(V_arm * I_m), -200.0 * w_m
    else:
        I_m = max(-P["I_limit"], min(P["I_limit"], (V_arm - P["K_e"] * w_m) / P["R_a"]))
        P_el = abs(V_arm * I_m)
        T_em = P["K_t"] * I_m
        if T_mesh * u > 0.0:
            T_refl = T_mesh / (P["N"] * P["eta_fwd"])
        else:
            T_refl = 0.15 * abs(T_mesh) / P["N"] * (1.0 if u > 0 else -1.0)
        T_fm = P["T_m0"] * math.tanh(w_m / 2.0) + P["B_m"] * w_m
        dw_m = (T_em - T_fm - T_refl) / P["J_m"]

    T_grav = P["m_mod"] * P["g"] * (P["h_cg"] * math.sin(th_r) + P["e_lat"] * math.cos(th_r))
    q = 0.5 * P["rho_air"] * max(0.0, wind_speed) ** 2
    Cm = P["Cm_stow"] + (P["Cm_sin"] - P["Cm_stow"]) * min(1.0, abs(math.sin(th_r)) / math.sin(P["soft_rad"]))
    T_wind = wind_dir * Cm * q * P["area"] * P["W"]
    T_fric = P["T_coulomb"] * math.tanh(w_r / P["w_tanh"]) + P["B_viscous"] * w_r

    if th_r > P["hard_rad"]:
        T_stop = P["K_stop"] * (th_r - P["hard_rad"]) + P["B_stop"] * max(0.0, w_r)
    elif th_r < -P["hard_rad"]:
        T_stop = P["K_stop"] * (th_r + P["hard_rad"]) + P["B_stop"] * min(0.0, w_r)
    else:
        T_stop = 0.0

    dw_r = (T_mesh + T_wind + T_grav - T_fric - T_stop) / P["J_load"]
    dincl = (math.degrees(th_r) - incl_f) / P["incl_tau"]
    return np.array([w_r, dw_r, w_g, dw_m, dincl], dtype=float), I_m, P_el


def step_rk4(y: np.ndarray, u_cmd: float, wind_speed: float, wind_dir: float, dt_total: float, motor_jam: bool = False):
    dt = P["dt"]
    n_sub = max(1, int(round(dt_total / dt)))
    energy_J = 0.0
    last_I = 0.0
    for _ in range(n_sub):
        k1, I1, P1 = plant_ode(y, u_cmd, wind_speed, wind_dir, motor_jam)
        k2, _, _ = plant_ode(y + 0.5 * dt * k1, u_cmd, wind_speed, wind_dir, motor_jam)
        k3, _, _ = plant_ode(y + 0.5 * dt * k2, u_cmd, wind_speed, wind_dir, motor_jam)
        k4, _, _ = plant_ode(y + dt * k3, u_cmd, wind_speed, wind_dir, motor_jam)
        y = y + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        energy_J += P1 * dt
        last_I = I1
    return y, last_I, energy_J


def reset_plc(mb: ModbusTcpClient, th_deg: float, t_min: float, day_sel: int, slope_mode: int):
    # Ensure default config (1.20 deg enter deadband, 600 s wind dwell) & flush any residual wind dwell
    mb.write_registers(14, [_u16(0), _u16(120), _u16(140), _u16(110), _u16(180), _u16(10)])
    for hb in range(1, 20):
        mb.write_registers(0, [_u16(round(th_deg * 100)), _u16(20), _u16(100), 0, _u16(round(t_min * 10)), day_sel, 60, hb, slope_mode])
        time.sleep(0.055)
    seq = (_i16(mb.read_holding_registers(11, count=1).registers[0]) + 1) % 29000 + 1
    mb.write_registers(10, [6, seq]); time.sleep(0.1)  # WIND_STOW_OFF
    seq += 1
    mb.write_registers(10, [7, seq]); time.sleep(0.1)  # FAULT_RESET
    seq += 1
    mb.write_registers(10, [1, seq]); time.sleep(0.1)  # SET_AUTO
    mb.write_registers(14, [_u16(0), _u16(120), _u16(140), _u16(110), _u16(180), _u16(600)])
    hb = 25
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 3.5:
        hb += 1
        mb.write_registers(0, [_u16(round(th_deg * 100)), _u16(20), _u16(100), 0, _u16(round(t_min * 10)), day_sel, 1, hb, slope_mode])
        st = _i16(mb.read_holding_registers(20, count=1).registers[0])
        if st in (1, 2):
            break
        time.sleep(0.08)
    for _ in range(12):
        hb += 1
        mb.write_registers(0, [_u16(round(th_deg * 100)), _u16(20), _u16(100), 0, _u16(round(t_min * 10)), day_sel, 1, hb, slope_mode])
        time.sleep(0.055)
    return hb


def run_day_sil(mb: ModbusTcpClient, day_sel: int, slope_mode: int, label: str) -> dict:
    hb = reset_plc(mb, 0.0, 0.0, day_sel, slope_mode)
    # Midnight wrap to zero PLC daily motor start counter
    mb.write_registers(0, [0, 20, 100, 0, 14350, day_sel, 1, hb + 1, slope_mode]); time.sleep(0.07)
    mb.write_registers(0, [0, 20, 100, 0, 0, day_sel, 1, hb + 2, slope_mode]); time.sleep(0.07)
    hb += 2

    y = np.zeros(5, dtype=float)
    energy_J = 0.0
    last_I = 0.0
    u_cmd = 0.0
    rng = np.random.default_rng(42)

    t_sim = 0.0
    t_hr, th_arr, tg_arr, st_arr = [], [], [], []
    wall0 = time.perf_counter()
    starts = 0
    accel_x = 1

    while t_sim < 86400.0:
        incl_meas = round((y[4] + P["incl_offset"] + P["incl_noise"] * rng.standard_normal()) * 100.0) / 100.0
        curr_meas = max(0.0, round((abs(last_I) + P["curr_offset"]) * 100.0) / 100.0)
        dmin = int(round((t_sim / 60.0) * 10.0)) % 14400
        hb = (hb % 29999) + 1
        mb.write_registers(0, [
            _u16(round(incl_meas * 100)),
            _u16(20),
            _u16(round(curr_meas * 100)),
            0, dmin, day_sel, accel_x, hb, slope_mode,
        ])
        time.sleep(0.052)  # exact 1 PLC scan (50 ms)
        rx = [_i16(x) for x in mb.read_holding_registers(20, count=7).registers]
        plc_st = rx[0]
        u_cmd = rx[1] / 1000.0
        plc_tg = rx[2] / 100.0
        starts = rx[5]
        alarms = rx[6]
        assert plc_st in (1, 2), f"{label}: unexpected state {plc_st} (alarms={alarms}) at t={t_sim/3600:.2f}h"

        t_hr.append(t_sim / 3600.0)
        th_arr.append(math.degrees(y[0]))
        tg_arr.append(plc_tg)
        st_arr.append(plc_st)

        err_now = abs(plc_tg - math.degrees(y[0]))
        err_meas = abs(plc_tg - incl_meas)
        if abs(u_cmd) > 0.001:
            if plc_st != 2 and err_now > 3.5:
                dt_step, accel_x = 1.0, 20
            elif err_now > 1.5 or plc_st == 2:
                dt_step, accel_x = 0.25, 5
            else:
                dt_step, accel_x = 0.10, 2
            y, last_I, dE = step_rk4(y, u_cmd, 2.0, 1.0, dt_step)
            energy_J += dE
        else:
            if plc_st == 1 and err_meas < 0.25 and (t_sim < 5.2 * 3600 or t_sim > 18.8 * 3600):
                dt_step, accel_x = 300.0, 60
            else:
                # Daytime idle step = 6 s = resolution of plant_sim_time_dmin (0.1 min), so the PLC is
                # consulted on every change of its target. Longer steps (60 s) let the target run away
                # between PLC scans and created false error peaks of 2.7-4.7 deg.
                dt_step, accel_x = IDLE_STEP_S, 10
            y[1] = 0.0
            y[3] = 0.0
            y[4] = math.degrees(y[0])
            last_I = 0.0
        t_sim += dt_step

    t_hr = np.array(t_hr)
    th_arr = np.array(th_arr)
    tg_arr = np.array(tg_arr)
    st_arr = np.array(st_arr)
    # Time-weighted RMS error during steady TRACKING (exclude initial 3 min sunrise slew from 0 -> +10/-5 deg)
    trk_idx = np.where(st_arr == 2)[0]
    t_sr = t_hr[trk_idx[0]]
    steady = (st_arr == 2) & (t_hr >= t_sr + 0.05)
    errs = th_arr[steady] - tg_arr[steady]
    dt_w = np.diff(t_hr, append=24.0)[steady]
    rms_err = float(np.sqrt(np.sum((errs ** 2) * dt_w) / np.sum(dt_w)))
    max_err = float(np.max(np.abs(errs)))
    sec_over_1p5 = float(np.sum(dt_w[np.abs(errs) > 1.5]) * 3600.0)
    midday = (st_arr == 2) & (t_hr >= 9.0) & (t_hr <= 16.0)
    midday_max_err = float(np.max(np.abs(th_arr[midday] - tg_arr[midday])))
    wall_s = time.perf_counter() - wall0
    print(f"  {label}: RMS={rms_err:.3f} deg, MAX={max_err:.3f} deg ({sec_over_1p5:.1f}s >1.5°; midday max={midday_max_err:.3f}°), Starts={starts}, Energy={energy_J/3600:.2f} Wh, wall={wall_s:.1f}s")
    return {
        "label": label,
        "t_hr": t_hr,
        "theta": th_arr,
        "target": tg_arr,
        "state": st_arr,
        "rms_err_deg": round(rms_err, 4),
        "max_err_deg": round(max_err, 4),
        "midday_max_err_deg": round(midday_max_err, 4),
        "seconds_over_1p5_deg": round(sec_over_1p5, 1),
        "starts": int(starts),
        "energy_Wh": round(energy_J / 3600.0, 3),
        "night_end_deg": round(float(th_arr[-1]), 3),
        "wall_s": round(wall_s, 1),
    }


def sunrise_sunset_moves(d: dict) -> dict:
    """The two repositioning moves that the RMS and maximum error leave out.

    Sunrise: first 3 min of TRACKING, when the row leaves the night position. Sunset: return to 0 deg in NIGHT.
    """
    t, err, st = d["t_hr"], np.abs(d["theta"] - d["target"]), d["state"]
    dt_s = np.diff(t, append=24.0) * 3600.0
    day = st == 2
    rise = day & (t < t[day][0] + 0.05)
    dusk = (st == 1) & (t > 12.0)
    return {
        "sunrise_max_err_deg": round(float(err[rise].max()), 2),
        "sunrise_seconds_over_1p5_deg": round(float(dt_s[rise & (err > 1.5)].sum()), 1),
        "sunset_max_err_deg": round(float(err[dusk].max()), 2),
        "sunset_seconds_over_1p5_deg": round(float(dt_s[dusk & (err > 1.5)].sum()), 1),
        "rms_err_with_sunrise_deg": round(float(np.sqrt((err[day] ** 2 * dt_s[day]).sum() / dt_s[day].sum())), 4),
    }


def run_manual_via_fuxa(mb: ModbusTcpClient) -> dict:
    """NT-05: Switch AUTO -> MANUAL -> GOTO +25 deg -> STOP -> AUTO through FUXA API."""
    hb = reset_plc(mb, 1.53, 720.0, 0, 1)
    y = np.array([math.radians(1.53), 0.0, math.radians(1.53), 0.0, 1.53], dtype=float)

    def fuxa_cmd(code: int, sp_deg: float | None = None):
        if sp_deg is not None:
            requests.post(f"{FUXA_URL}/api/setTagValue", json={"tags": [{"id": "t_scada_manual_sp", "value": sp_deg}]}, timeout=5).raise_for_status()
            time.sleep(0.15)
        seq = (_i16(mb.read_holding_registers(11, count=1).registers[0]) + 1) % 29000 + 1
        requests.post(f"{FUXA_URL}/api/setTagValue", json={"tags": [
            {"id": "t_scada_cmd_code", "value": code},
            {"id": "t_scada_cmd_seq", "value": seq},
        ]}, timeout=5).raise_for_status()
        time.sleep(0.25)

    fuxa_cmd(2)           # SET_MANUAL
    fuxa_cmd(3, 25.0)     # MANUAL_GOTO +25.0 deg
    last_I = 0.0
    st_man = 0
    for _ in range(180):
        hb = (hb % 29999) + 1
        rem_err = abs(25.0 - math.degrees(y[0]))
        dt_step, ax_m = (0.50, 10) if rem_err > 2.5 else (0.10, 2)
        mb.write_registers(0, [_u16(round((y[4] + 0.10) * 100)), 20, _u16(round(abs(last_I) * 100)), 0, 7200, 0, ax_m, hb, 1])
        time.sleep(0.055)
        rx = [_i16(x) for x in mb.read_holding_registers(20, count=3).registers]
        st_man, u_cmd = rx[0], rx[1] / 1000.0
        y, last_I, _ = step_rk4(y, u_cmd, 2.0, 1.0, dt_step)
        if abs(math.degrees(y[0]) - 25.0) < 0.25 and abs(u_cmd) < 0.01:
            break
    reached = round(math.degrees(y[0]), 2)
    fuxa_cmd(4)  # MANUAL_STOP
    time.sleep(0.3)
    cmd_stop = _i16(mb.read_holding_registers(21, count=1).registers[0]) / 1000.0
    fuxa_cmd(1)  # SET_AUTO
    time.sleep(0.25)
    st_auto = _i16(mb.read_holding_registers(20, count=1).registers[0])
    print(f"  NT-05 (FUXA MANUAL): reached={reached} deg (state={st_man}), STOP cmd={cmd_stop}, AUTO state={st_auto}")
    return {"manual_reached_deg": reached, "state_in_manual": st_man, "cmd_after_stop": cmd_stop, "state_after_auto": st_auto}


def run_pacing_check(mb: ModbusTcpClient, duration_s: float = 600.0) -> dict:
    """Same 10 min of tracking (10:00, +10 deg slope, from -35 deg) in real time and with the 24-hour step scheme.

    Shows whether the faster steps used in the 24-hour runs change the result. Saves tests/e5_python_pacing.json.
    """
    def run(fast: bool):
        hb = reset_plc(mb, -35.0, 600.0, 0, 1)
        y = np.array([math.radians(-35.0), 0.0, math.radians(-35.0), 0.0, -35.0])
        rng = np.random.default_rng(42)
        t, last_I, accel, log = 0.0, 0.0, 1, []
        starts0 = _i16(mb.read_holding_registers(25, count=1).registers[0])
        while t < duration_s:
            incl = round((y[4] + P["incl_offset"] + P["incl_noise"] * rng.standard_normal()) * 100.0) / 100.0
            hb = (hb % 29999) + 1
            mb.write_registers(0, [_u16(round(incl * 100)), 20, _u16(round((abs(last_I) + 0.02) * 100)), 0,
                                   int(round((600.0 + t / 60.0) * 10.0)), 0, accel, hb, 1])
            time.sleep(0.052)
            rx = [_i16(x) for x in mb.read_holding_registers(20, count=6).registers]
            u = rx[1] / 1000.0
            log.append((t, math.degrees(y[0]), rx[2] / 100.0))
            moving = abs(u) > 0.001
            dt, accel = ((0.25, 5) if moving else (IDLE_STEP_S, 10)) if fast else (0.05, 1)
            if moving:
                y, last_I, _ = step_rk4(y, u, 2.0, 1.0, dt)
            else:
                y[1] = y[3] = 0.0
                y[4] = math.degrees(y[0])
                last_I = 0.0
            t += dt
        return np.array(log), rx[5] - starts0

    real, starts_real = run(False)
    fast, starts_fast = run(True)
    grid = np.arange(0.0, duration_s, 0.5)
    th = [np.interp(grid, a[:, 0], a[:, 1]) for a in (real, fast)]
    tg = [np.interp(grid, a[:, 0], a[:, 2]) for a in (real, fast)]
    settled = grid > 30.0
    res = {
        "duration_s": duration_s,
        "rms_diff_deg": round(float(np.sqrt(np.mean((th[0] - th[1]) ** 2))), 4),
        "max_diff_deg": round(float(np.max(np.abs(th[0] - th[1]))), 4),
        "end_diff_deg": round(float(abs(th[0][-1] - th[1][-1])), 4),
        "starts_real_time": int(starts_real),
        "starts_24h_scheme": int(starts_fast),
        "max_error_real_time_deg": round(float(np.max(np.abs(th[0] - tg[0])[settled])), 3),
        "max_error_24h_scheme_deg": round(float(np.max(np.abs(th[1] - tg[1])[settled])), 3),
    }
    (ROOT / "tests" / "e5_python_pacing.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    print(f"  Pacing check: {res}")
    return res


def main():
    if "--pacing-check" in sys.argv:
        mb = ModbusTcpClient("127.0.0.1", port=502, timeout=2.0)
        assert mb.connect(), "OpenPLC Modbus TCP not reachable!"
        run_pacing_check(mb)
        mb.close()
        return
    plot_only = "--plot-only" in sys.argv
    if plot_only:
        res = json.loads((ROOT / "tests" / "e5_normal_results.json").read_text(encoding="utf-8"))
        ts = np.load(ROOT / "tests" / "e5_normal_timeseries.npz")
        nt1, nt2, nt3a, nt3b = res["nt1_flat_mar20"], res["nt2_slope_mar20"], res["nt3a_jun21"], res["nt3b_dec21"]
        for d, k in [(nt1, "nt1"), (nt2, "nt2"), (nt3a, "nt3a"), (nt3b, "nt3b")]:
            d["t_hr"], d["theta"], d["target"], d["state"] = ts[f"{k}_t"], ts[f"{k}_th"], ts[f"{k}_tg"], ts[f"{k}_st"]
        nt5 = res["nt5_manual"]
    else:
        mb = ModbusTcpClient("127.0.0.1", port=502, timeout=2.0)
        assert mb.connect(), "OpenPLC Modbus TCP not reachable!"

        print("=== Running E5.2 Closed-Loop Normal Tests (Live OpenPLC + FUXA) ===")
        nt1 = run_day_sil(mb, day_sel=0, slope_mode=0, label="NT-01 Flat Mar 20")
        nt2 = run_day_sil(mb, day_sel=0, slope_mode=1, label="NT-02 Sloped +10 deg Mar 20")
        nt3a = run_day_sil(mb, day_sel=1, slope_mode=1, label="NT-03a Winter Jun 21 (+10 deg)")
        nt3b = run_day_sil(mb, day_sel=3, slope_mode=1, label="NT-03b Summer Dec 21 (+10 deg)")
        nt5 = run_manual_via_fuxa(mb)
        mb.close()

        # Save full 24h time series so plots can be inspected or regenerated without re-running 12 min
        np.savez_compressed(
            ROOT / "tests" / "e5_normal_timeseries.npz",
            nt1_t=nt1["t_hr"], nt1_th=nt1["theta"], nt1_tg=nt1["target"], nt1_st=nt1["state"],
            nt2_t=nt2["t_hr"], nt2_th=nt2["theta"], nt2_tg=nt2["target"], nt2_st=nt2["state"],
            nt3a_t=nt3a["t_hr"], nt3a_th=nt3a["theta"], nt3a_tg=nt3a["target"], nt3a_st=nt3a["state"],
            nt3b_t=nt3b["t_hr"], nt3b_th=nt3b["theta"], nt3b_tg=nt3b["target"], nt3b_st=nt3b["state"],
        )

    # Load NT-04 pacing results if already generated by MATLAB
    nt4_path = ROOT / "tests" / "e5_nt4_pacing.json"
    nt4 = json.loads(nt4_path.read_text(encoding="utf-8")) if nt4_path.exists() else {}

    for day in (nt1, nt2, nt3a, nt3b):
        day.update(sunrise_sunset_moves(day))

    # Plot E5.2 evidence figure. The error axis is scaled from the data, so no peak can be cut off.
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 8.8), dpi=150)

    axes[0, 0].plot(nt1["t_hr"], nt1["target"], "k--", lw=1.1, label="PLC Target (Flat)")
    axes[0, 0].plot(nt1["t_hr"], nt1["theta"], "#1f77b4", lw=1.7, label=f"Flat Mar 20 (RMS {nt1['rms_err_deg']:.2f}°, {nt1['starts']} starts)")
    axes[0, 0].plot(nt2["t_hr"], nt2["theta"], "#d62728", lw=1.8, label=f"+10° Slope Mar 20 (RMS {nt2['rms_err_deg']:.2f}°, {nt2['starts']} starts)")
    axes[0, 0].set_xlim(4.5, 19.5); axes[0, 0].set_ylim(-62, 62); axes[0, 0].grid(True, alpha=0.3)
    axes[0, 0].set_xlabel("Simulated Local Time [h]"); axes[0, 0].set_ylabel("Tracker Angle [°]")
    axes[0, 0].set_title("NT-01 & NT-02: Full 24h Live SiL (Flat vs. +10° Slope, Mar 20)")
    axes[0, 0].legend(fontsize=8)

    worst = max(1.5, *(r["max_err_deg"] for r in (nt1, nt2, nt3a, nt3b)))
    for r, col in [(nt1, "#64748b"), (nt2, "#d62728"), (nt3a, "#2ca02c"), (nt3b, "#1f77b4")]:
        trk = np.where(r["state"] == 2)[0]
        t_sr = r["t_hr"][trk[0]]
        m = (r["state"] == 2) & (r["t_hr"] >= t_sr + 0.05)
        axes[0, 1].plot(r["t_hr"][m], r["theta"][m] - r["target"][m], color=col, lw=1.0, alpha=0.85,
                        label=f"{r['label']} (max {r['max_err_deg']:.2f}°)")
    axes[0, 1].axhline(1.5, color="k", ls=":", lw=1.1, label="REQ-02 Max Limit (±1.5°)")
    axes[0, 1].axhline(-1.5, color="k", ls=":", lw=1.1)
    axes[0, 1].set_xlim(5.5, 18.5); axes[0, 1].set_ylim(-2.4 * worst, 1.6 * worst); axes[0, 1].grid(True, alpha=0.3)
    axes[0, 1].set_xlabel("Simulated Local Time [h]"); axes[0, 1].set_ylabel("Tracking Error [°]")
    axes[0, 1].set_title("NT-01 to NT-03: Tracking Error (after the 3 min sunrise move)")
    axes[0, 1].legend(fontsize=7.3, loc="lower center", ncol=2)

    axes[1, 0].plot(nt3a["t_hr"], nt3a["theta"], "#2ca02c", lw=1.8, label=f"Jun 21 Winter ({nt3a['starts']} starts, {nt3a['energy_Wh']:.2f} Wh)")
    axes[1, 0].plot(nt2["t_hr"],  nt2["theta"],  "#1f77b4", lw=1.7, label=f"Mar 20 Equinox ({nt2['starts']} starts, {nt2['energy_Wh']:.2f} Wh)")
    axes[1, 0].plot(nt3b["t_hr"], nt3b["theta"], "#d62728", lw=1.8, label=f"Dec 21 Summer ({nt3b['starts']} starts, {nt3b['energy_Wh']:.2f} Wh)")
    axes[1, 0].set_xlim(4.5, 19.5); axes[1, 0].set_ylim(-62, 62); axes[1, 0].grid(True, alpha=0.3)
    axes[1, 0].set_xlabel("Simulated Local Time [h]"); axes[1, 0].set_ylabel("Real Angle [°]")
    axes[1, 0].set_title("NT-03: Seasonal Full-Day Live SiL Profiles (+10° Slope)")
    axes[1, 0].legend(fontsize=8)

    # Bar chart summary of Daily Motor Starts vs REQ-04 (<= 120 starts/day)
    names = ["Flat\nMar 20", "Sloped\nMar 20", "Sloped\nJun 21", "Sloped\nDec 21"]
    starts_v = [nt1["starts"], nt2["starts"], nt3a["starts"], nt3b["starts"]]
    rms_v = [nt1["rms_err_deg"], nt2["rms_err_deg"], nt3a["rms_err_deg"], nt3b["rms_err_deg"]]
    x = np.arange(len(names))
    bars = axes[1, 1].bar(x, starts_v, width=0.5, color=["#64748b", "#1f77b4", "#2ca02c", "#d62728"])
    axes[1, 1].axhline(120, color="#dc2626", ls="--", lw=1.8, label="REQ-04 Limit (≤ 120 starts/day)")
    for b, st_val, rm_val in zip(bars, starts_v, rms_v):
        axes[1, 1].text(b.get_x() + b.get_width() / 2, st_val + 2.5, f"{st_val} starts\n(RMS {rm_val:.2f}°)", ha="center", fontsize=8.5, fontweight="bold")
    axes[1, 1].set_xticks(x); axes[1, 1].set_xticklabels(names)
    axes[1, 1].set_ylim(0, 145); axes[1, 1].grid(True, axis="y", alpha=0.3)
    axes[1, 1].set_ylabel("Daily Motor Starts")
    axes[1, 1].set_title("REQ-04 & REQ-02 Summary (Lead-Step Deadband 1.20° / 0.75°)")
    axes[1, 1].legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(FIG_DIR / "e5_normal_tests.png", dpi=150)
    plt.close(fig)

    def _strip(d):
        return {k: v for k, v in d.items() if k not in ("t_hr", "theta", "target", "state")}

    summary = {
        "nt1_flat_mar20": _strip(nt1),
        "nt2_slope_mar20": _strip(nt2),
        "nt3a_jun21": _strip(nt3a),
        "nt3b_dec21": _strip(nt3b),
        "nt4_pacing": nt4,
        "nt5_manual": nt5,
    }
    (ROOT / "tests" / "e5_normal_results.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\nSaved tests/figures/e5_normal_tests.png and tests/e5_normal_results.json!")


if __name__ == "__main__":
    main()
