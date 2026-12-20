"""Closed-loop live SiL Fault & Safety Test Suite (Task E5.3: FT-01 through FT-09).

Executes all 9 fault scenarios against LIVE OpenPLC Runtime v4 (127.0.0.1:502)
and LIVE FUXA SCADA (http://127.0.0.1:8081), including real Docker container
stop/start for FT-05 (SCADA loss) and FT-07 (PLC restart).

Produces:
  - tests/e5_fault_results.json
  - tests/figures/e5_fault_tests.png
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import time
import numpy as np
import requests
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pymodbus.client import ModbusTcpClient

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tests"))
sys.path.insert(0, str(ROOT))

from run_e5_normal_sil import P, step_rk4, _u16, _i16
from scada.export_scada_csv import export_daq_csv

FIG_DIR = ROOT / "tests" / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)
FUXA_URL = "http://127.0.0.1:8081"


def _write_plant(mb: ModbusTcpClient, incl_deg: float, wind_ms: float, curr_a: float,
                 limits: int, t_min: float, day_sel: int, accel_x: int, hb: int, slope_mode: int = 1):
    mb.write_registers(0, [
        _u16(round(incl_deg * 100.0)),
        _u16(round(wind_ms * 10.0)),
        _u16(round(curr_a * 100.0)),
        _u16(limits),
        _u16(round(t_min * 10.0)),
        _u16(day_sel),
        _u16(accel_x),
        _u16(hb),
        _u16(slope_mode),
    ])


def _read_plc(mb: ModbusTcpClient) -> dict:
    r = [_i16(x) for x in mb.read_holding_registers(20, count=17).registers]
    return {
        "state": r[0],
        "cmd": r[1] / 1000.0,
        "target": r[2] / 100.0,
        "incl_filt": r[3] / 100.0,
        "err": r[4] / 100.0,
        "starts": r[5],
        "alarms": r[6],
        "latched": r[7],
        "unack": r[8],
        "last_fault": r[9],
        "last_dmin": r[10],
        "cmd_ack": r[11],
        "reject_code": r[12],
        "dwell_rem_s": r[13],
        "flags": r[14],
        "plc_hb": r[15],
        "table_target": r[16] / 100.0,
    }


def _send_cmd(mb: ModbusTcpClient, code: int, sp_deg: float | None = None):
    if sp_deg is not None:
        mb.write_register(12, _u16(round(sp_deg * 100.0)))
    seq = (_i16(mb.read_holding_registers(11, count=1).registers[0]) + 1) % 29000 + 1
    mb.write_registers(10, [_u16(code), _u16(seq)])
    time.sleep(0.12)
    return seq


def _clean_start(mb: ModbusTcpClient, th_deg: float | None = None, t_min: float = 600.0, day_sel: int = 0, slope_mode: int = 1) -> tuple[int, float]:
    # Read table target at t_min first so plant sits near target (motor idle -> zero frozen-sensor pre-trip)
    hb = (_i16(mb.read_holding_registers(7, count=1).registers[0]) + 1) % 29000 + 1
    _write_plant(mb, 0.0 if th_deg is None else th_deg, 2.0, 0.02, 0, t_min, day_sel, 1, hb, slope_mode)
    time.sleep(0.08)
    tgt = _read_plc(mb)["table_target"]
    th_init = tgt if th_deg is None else th_deg

    # Flush any residual wind dwell while keeping motor inhibited via MANUAL_STOP / matching angle
    mb.write_registers(14, [_u16(0), _u16(120), _u16(140), _u16(110), _u16(180), _u16(10)])
    _send_cmd(mb, 6)  # WIND_STOW_OFF
    for _ in range(15):
        hb = (hb % 29000) + 1
        _write_plant(mb, tgt, 2.0, 0.02, 0, t_min, day_sel, 60, hb, slope_mode)
        time.sleep(0.055)
    _send_cmd(mb, 7)  # FAULT_RESET
    _send_cmd(mb, 1)  # SET_AUTO
    mb.write_registers(14, [_u16(0), _u16(120), _u16(140), _u16(110), _u16(180), _u16(600)])

    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 4.5:
        hb = (hb % 29000) + 1
        _write_plant(mb, tgt, 2.0, 0.02, 0, t_min, day_sel, 1, hb, slope_mode)
        rx = _read_plc(mb)
        if rx["state"] in (1, 2) and rx["alarms"] == 0 and rx["latched"] == 0:
            break
        if rx["state"] == 5 and rx["alarms"] == 0:
            _send_cmd(mb, 7)
        time.sleep(0.06)

    # Settle EMA at requested th_init with 4 quick scans
    for _ in range(4):
        hb = (hb % 29000) + 1
        _write_plant(mb, th_init, 2.0, 0.02, 0, t_min, day_sel, 20, hb, slope_mode)
        time.sleep(0.055)
    return hb, th_init


def ft01_wind_gust_hysteresis_dwell(mb: ModbusTcpClient) -> dict:
    """FT-01: 19 m/s opposing stow from the +55 deg travel limit, 15 min of 12-15 m/s wind, 600 s dwell."""
    hb, th0 = _clean_start(mb, th_deg=55.0, t_min=960.0)  # 16:00, target held at +55 deg West
    y = np.array([math.radians(th0), 0.0, math.radians(th0), 0.0, th0], dtype=float)
    last_I = 0.0

    # Part A: 19.0 m/s opposing wind (+1 pushes West while motor stows East toward 0 deg)
    t_sim = 0.0
    t_log, th_log, w_log, st_log = [], [], [], []
    detect_s = None
    stow_s = None
    while t_sim < 150.0:
        hb = (hb % 29000) + 1
        wind = 2.0 if t_sim < 2.0 else 19.0
        _write_plant(mb, y[4] + 0.10, wind, abs(last_I) + 0.02, 0, 960.0, 0, 5, hb, 1)
        time.sleep(0.055)
        rx = _read_plc(mb)
        t_log.append(t_sim); th_log.append(math.degrees(y[0])); w_log.append(wind); st_log.append(rx["state"])
        if wind >= 18.0 and rx["state"] == 3 and detect_s is None:
            detect_s = round(t_sim - 2.0, 2)
        if rx["state"] == 3 and abs(math.degrees(y[0])) <= 0.5 and abs(rx["cmd"]) < 0.01:
            stow_s = round(t_sim - 2.0, 2)
            break
        y, last_I, _ = step_rk4(y, rx["cmd"], wind, +1.0, 0.25)
        t_sim += 0.25

    # Part B: 15 simulated minutes of wind alternating 12 / 15 m/s every 10 s (REQ-08), plant physics running.
    # Must stay in state 3 and the motor must not restart.
    OSC_S = 900.0
    osc_states, osc_theta = [], []
    starts_before_osc = rx["starts"]
    t_osc = 0.0
    while t_osc < OSC_S:
        t_next = time.perf_counter() + 0.055
        wind_osc = 12.0 if int(t_osc // 10) % 2 == 0 else 15.0
        hb = (hb % 29000) + 1
        _write_plant(mb, y[4] + 0.10, wind_osc, abs(last_I) + 0.02, 0, 960.0, 0, 20, hb, 1)
        y, last_I, _ = step_rk4(y, rx["cmd"], wind_osc, +1.0, 1.0)
        time.sleep(max(0.0, t_next - time.perf_counter()))
        rx = _read_plc(mb)
        osc_states.append(rx["state"]); osc_theta.append(math.degrees(y[0]))
        t_osc += 1.0
        t_sim += 1.0
        t_log.append(t_sim); th_log.append(math.degrees(y[0])); w_log.append(wind_osc); st_log.append(rx["state"])
    osc_motor_starts = rx["starts"] - starts_before_osc
    osc_max_abs_deg = round(max(abs(v) for v in osc_theta), 2)

    # Part C: Drop wind to 6.0 m/s -> must hold 600 s simulated dwell (at accel_x=60 -> 60 s sim/s wall = 10 s wall)
    t_dwell0 = time.perf_counter()
    dwell_start_rem = None
    recovered_at_s = None
    rem_mid = None
    for step in range(250):
        hb = (hb % 29000) + 1
        _write_plant(mb, y[4], 6.0, 0.02, 0, 960.0, 0, 60, hb, 1)
        time.sleep(0.052)
        rx = _read_plc(mb)
        dwell_sim = (time.perf_counter() - t_dwell0) * 60.0
        t_sim += 3.0
        t_log.append(t_sim); th_log.append(math.degrees(y[0])); w_log.append(6.0); st_log.append(rx["state"])
        if step == 1:
            dwell_start_rem = rx["dwell_rem_s"]
        if step == 50:
            rem_mid = rx["dwell_rem_s"]
        if rx["state"] == 2:
            recovered_at_s = round(dwell_sim, 1)
            break

    passed = (detect_s is not None and detect_s <= 0.5 and stow_s is not None and stow_s <= 130.0
              and all(s == 3 for s in osc_states) and osc_motor_starts == 0 and osc_max_abs_deg <= 1.0 and recovered_at_s is not None and 560.0 <= recovered_at_s <= 640.0)
    print(f"  FT-01 Wind Gust/Hysteresis/Dwell: detect={detect_s}s, stow={stow_s}s (<=130s), osc_all_stow={all(s==3 for s in osc_states)} over {t_osc:.0f}s ({osc_motor_starts} motor starts, max |angle| {osc_max_abs_deg} deg), dwell_rem_init={dwell_start_rem}s -> exit={recovered_at_s}s -> {'PASS' if passed else 'FAIL'}")
    return {
        "passed": passed,
        "gust_detect_s": detect_s,
        "stow_start_deg": round(th0, 1),
        "opposing_stow_time_s": stow_s,
        "oscillating_wind_sim_s": t_osc,
        "oscillating_wind_motor_starts": osc_motor_starts,
        "oscillating_wind_max_abs_deg": osc_max_abs_deg,
        "anti_chatter_all_state3": all(s == 3 for s in osc_states),
        "dwell_rem_at_150s": rem_mid,
        "dwell_exit_sim_s": recovered_at_s,
        "trace": {"t": t_log, "theta": th_log, "wind": w_log, "state": st_log},
    }


def ft02_motor_jam(mb: ModbusTcpClient) -> dict:
    """FT-02: Blocked motor / jam (16 A -> FAULT in 2.0 s, reset rejected while active, clean recovery)."""
    hb, th0 = _clean_start(mb, th_deg=None, t_min=720.0)  # Start cleanly idle at noon target (~+1.5 deg)
    y = np.array([math.radians(th0), 0.0, math.radians(th0), 0.0, th0], dtype=float)
    last_I = 0.0
    t_log, I_log, cmd_log, st_log = [], [], [], []
    t_sim = 0.0
    t_jam_wall = None
    trip_s = None
    alarms_at_trip = 0

    for _ in range(120):
        hb = (hb % 29000) + 1
        # At t=0.5s jump clock to 15:00 (+45 deg target) so motor commands +1.0, then jam at t=1.0s
        t_clock = 720.0 if t_sim < 0.5 else 900.0
        jam = t_sim >= 1.0
        if jam and t_jam_wall is None:
            t_jam_wall = time.perf_counter()
        _write_plant(mb, y[4] + 0.10, 2.0, abs(last_I) + 0.02, 0, t_clock, 0, 2, hb, 1)
        time.sleep(0.052)
        rx = _read_plc(mb)
        t_log.append(t_sim); I_log.append(abs(last_I)); cmd_log.append(rx["cmd"]); st_log.append(rx["state"])
        if rx["state"] == 5 and trip_s is None:
            trip_s = round((time.perf_counter() - t_jam_wall) * 2.0, 2)
            alarms_at_trip = rx["alarms"]
            break
        y, last_I, _ = step_rk4(y, rx["cmd"], 2.0, 1.0, 0.10, motor_jam=jam)
        t_sim += 0.10

    # Verify reset rejected (code 5 = FAULT_STILL_ACTIVE) while overcurrent (> 12 A) still present
    hb = (hb % 29000) + 1
    _write_plant(mb, y[4], 2.0, 16.0, 0, 900.0, 0, 1, hb, 1)
    time.sleep(0.06)
    _send_cmd(mb, 7)  # FAULT_RESET
    rx_rej = _read_plc(mb)

    # Clear jam (I = 0 A) and reset -> verify recovery to TRACKING
    for _ in range(4):
        hb = (hb % 29000) + 1
        _write_plant(mb, y[4], 2.0, 0.02, 0, 720.0, 0, 1, hb, 1)
        time.sleep(0.06)
    _send_cmd(mb, 7)  # FAULT_RESET
    rec_state = None
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 3.5:
        hb = (hb % 29000) + 1
        _write_plant(mb, y[4], 2.0, 0.02, 0, 720.0, 0, 1, hb, 1)
        rx_rec = _read_plc(mb)
        if rx_rec["state"] == 2:
            rec_state = 2
            break
        time.sleep(0.06)

    passed = (trip_s is not None and 1.7 <= trip_s <= 2.5 and (alarms_at_trip & 1) == 1
              and rx_rej["reject_code"] == 5 and rec_state == 2)
    print(f"  FT-02 Motor Jam: trip={trip_s}s (target 2.0s), alarms={alarms_at_trip}, rej_while_active={rx_rej['reject_code']}, recovered_state={rec_state} -> {'PASS' if passed else 'FAIL'}")
    return {
        "passed": passed,
        "trip_sim_s": trip_s,
        "alarms_at_trip": alarms_at_trip,
        "reset_reject_code_while_active": rx_rej["reject_code"],
        "recovered_state": rec_state,
        "trace": {"t": t_log, "current_A": I_log, "cmd": cmd_log, "state": st_log},
    }


def ft03_sensor_faults(mb: ModbusTcpClient) -> dict:
    """FT-03: Inclinometer frozen (5 s), Inclinometer OOR (0.3 s), Wind sensor OOR (0.5 s fail-safe stow)."""
    # Part A: Frozen inclinometer while motor is active (start idle at noon target, then command 15:00 target while holding angle constant)
    hb, th0 = _clean_start(mb, th_deg=None, t_min=720.0)
    t_frz0 = time.perf_counter()
    frozen_trip_s = None
    frozen_alarms = 0
    for _ in range(100):
        hb = (hb % 29000) + 1
        _write_plant(mb, th0, 2.0, 4.5, 0, 900.0, 0, 2, hb, 1)  # frozen at th0 while target is +45 deg
        time.sleep(0.052)
        rx = _read_plc(mb)
        if rx["state"] == 5 and (rx["alarms"] & 4):
            frozen_trip_s = round((time.perf_counter() - t_frz0) * 2.0, 2)
            frozen_alarms = rx["alarms"]
            break

    # Part B: Inclinometer OOR (+99.99 deg) -> trips bit 1 in ~0.3 s without poisoning EMA filter
    hb, th_b = _clean_start(mb, th_deg=None, t_min=720.0)
    t_oor0 = time.perf_counter()
    incl_oor_s = None
    ema_after = None
    for _ in range(25):
        hb = (hb % 29000) + 1
        _write_plant(mb, 99.99, 2.0, 0.02, 0, 720.0, 0, 1, hb, 1)
        time.sleep(0.052)
        rx = _read_plc(mb)
        if rx["state"] == 5 and (rx["alarms"] & 2):
            incl_oor_s = round(time.perf_counter() - t_oor0, 2)
            ema_after = rx["incl_filt"]
            break

    # Part C: Wind sensor OOR (99.9 m/s) -> fail-safe WIND_PROTECTION (state=3, bit 6=64, NOT bit 7=128)
    hb, th_c = _clean_start(mb, th_deg=None, t_min=720.0)
    t_woor0 = time.perf_counter()
    wind_oor_s = None
    wind_oor_alarms = 0
    for _ in range(30):
        hb = (hb % 29000) + 1
        _write_plant(mb, th_c, 99.9, 0.02, 0, 720.0, 0, 1, hb, 1)
        time.sleep(0.052)
        rx = _read_plc(mb)
        if rx["state"] == 3 and (rx["alarms"] & 64):
            wind_oor_s = round(time.perf_counter() - t_woor0, 2)
            wind_oor_alarms = rx["alarms"]
            break

    passed = (frozen_trip_s is not None and 4.5 <= frozen_trip_s <= 6.5
              and incl_oor_s is not None and incl_oor_s <= 0.6 and abs(ema_after - th_b) < 1.0
              and wind_oor_s is not None and wind_oor_s <= 0.9 and wind_oor_alarms == 64)
    print(f"  FT-03 Sensor Faults: frozen={frozen_trip_s}s (bit2), incl_OOR={incl_oor_s}s (EMA={ema_after}° vs {th_b}°), wind_OOR={wind_oor_s}s (alarms={wind_oor_alarms}, fail-safe stow) -> {'PASS' if passed else 'FAIL'}")
    return {
        "passed": passed,
        "frozen_trip_s": frozen_trip_s,
        "frozen_alarms": frozen_alarms,
        "incl_oor_trip_s": incl_oor_s,
        "ema_preserved_deg": ema_after,
        "wind_oor_trip_s": wind_oor_s,
        "wind_oor_alarms": wind_oor_alarms,
    }


def ft04_hard_limit(mb: ModbusTcpClient) -> dict:
    """FT-04: Hard limit switch West (+60 deg) -> immediate motor cut and FAULT.

    Ten trials with the motor running. The time runs from just before the Modbus write until the first
    read that shows FAULT with zero command, so it includes the PLC scan and the Modbus round trips.
    """
    times_ms, ok = [], []
    rx = {}
    for _ in range(10):
        hb, th = _clean_start(mb, th_deg=None, t_min=720.0)
        # Jump the clock so the target moves West, and wait until the motor is really running
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 3.0:
            hb = (hb % 29000) + 1
            th += 0.02
            _write_plant(mb, th, 2.0, 1.5, 0, 900.0, 0, 1, hb, 1)
            time.sleep(0.03)
            if _read_plc(mb)["cmd"] >= 0.999:
                break
        running = _read_plc(mb)["cmd"] >= 0.999
        hb = (hb % 29000) + 1
        t0 = time.perf_counter()
        _write_plant(mb, 60.0, 2.0, 1.5, 2, 900.0, 0, 1, hb, 1)  # bit1 = West hard limit
        dt_ms = None
        while time.perf_counter() - t0 < 0.5:
            rx = _read_plc(mb)
            if rx["state"] == 5 and rx["cmd"] == 0.0:
                dt_ms = (time.perf_counter() - t0) * 1000.0
                break
        ok.append(running and dt_ms is not None and dt_ms <= 200.0 and (rx["alarms"] & 16) == 16)
        times_ms.append(dt_ms if dt_ms is not None else 500.0)
    passed = all(ok)
    med, worst = round(float(np.median(times_ms)), 1), round(max(times_ms), 1)
    print(f"  FT-04 Hard Limit West: 10 trials, response median={med} ms, worst={worst} ms -> {'PASS' if passed else 'FAIL'}")
    return {"passed": passed, "trials": 10, "state": rx["state"], "cmd": rx["cmd"], "alarms": rx["alarms"],
            "response_median_ms": med, "response_worst_ms": worst}


def ft05_comm_losses(mb: ModbusTcpClient) -> dict:
    """FT-05: Plant HB loss (3 s -> FAULT) + REAL Docker FUXA SCADA stop (5 s warn + autonomous wind stow)."""
    # Part A: Plant HB loss
    hb, _ = _clean_start(mb, th_deg=None, t_min=800.0)
    t0 = time.perf_counter()
    plant_trip_s = None
    while time.perf_counter() - t0 < 5.0:
        rx = _read_plc(mb)
        if rx["state"] == 5 and (rx["alarms"] & 32):
            plant_trip_s = round(time.perf_counter() - t0, 2)
            break
        time.sleep(0.10)

    # Part B: REAL SCADA container stop (non-blocking Popen so Plant HB NEVER stops ticking!)
    hb, th_b = _clean_start(mb, th_deg=None, t_min=860.0)
    stop_proc = subprocess.Popen(["docker", "stop", "fv-fuxa-scada"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.perf_counter()
    scada_warn_s = None
    state_when_warn = None
    try:
        while time.perf_counter() - t0 < 18.0:
            hb = (hb % 29000) + 1
            _write_plant(mb, th_b, 2.0, 0.02, 0, 860.0, 0, 1, hb, 1)
            rx = _read_plc(mb)
            if (rx["alarms"] & 256) and scada_warn_s is None:
                scada_warn_s = round(time.perf_counter() - t0, 2)
                state_when_warn = rx["state"]
                break
            time.sleep(0.10)
        while stop_proc.poll() is None:
            hb = (hb % 29000) + 1
            _write_plant(mb, th_b, 2.0, 0.02, 0, 860.0, 0, 1, hb, 1)
            time.sleep(0.10)

        # While SCADA is COMPLETELY STOPPED, inject 19.0 m/s opposing gust and run FULL closed-loop RK4 stow to 0 deg!
        y_sc = np.array([math.radians(th_b), 0.0, math.radians(th_b), 0.0, th_b], dtype=float)
        last_I_sc = 0.0
        t_stow_sc = 0.0
        auton_stow_time_s = None
        while t_stow_sc < 140.0:
            hb = (hb % 29000) + 1
            _write_plant(mb, y_sc[4] + 0.10, 19.0, abs(last_I_sc) + 0.02, 0, 860.0, 0, 5, hb, 1)
            time.sleep(0.052)
            rx_gust = _read_plc(mb)
            if rx_gust["state"] == 3 and abs(math.degrees(y_sc[0])) <= 0.5 and abs(rx_gust["cmd"]) < 0.01:
                auton_stow_time_s = round(t_stow_sc, 2)
                break
            y_sc, last_I_sc, _ = step_rk4(y_sc, rx_gust["cmd"], 19.0, +1.0, 0.25)
            t_stow_sc += 0.25
        auton_stow_end_deg = round(math.degrees(y_sc[0]), 2)
        auton_stow_ok = (rx_gust["state"] == 3 and rx_gust["target"] == 0.0
                         and auton_stow_time_s is not None and auton_stow_time_s <= 130.0
                         and abs(auton_stow_end_deg) <= 0.5)
    finally:
        start_proc = subprocess.Popen(["docker", "start", "fv-fuxa-scada"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    # Wait for FUXA heartbeat to come back while keeping Plant HB alive
    t0 = time.perf_counter()
    scada_recovered = False
    while time.perf_counter() - t0 < 20.0:
        hb = (hb % 29000) + 1
        _write_plant(mb, 0.0, 2.0, 0.02, 0, 860.0, 0, 60, hb, 1)
        rx_after = _read_plc(mb)
        if (rx_after["alarms"] & 256) == 0:
            scada_recovered = True
            break
        time.sleep(0.20)
    start_proc.wait(timeout=15)

    passed = (plant_trip_s is not None and 2.5 <= plant_trip_s <= 4.2
              and scada_warn_s is not None and scada_warn_s <= 16.0
              and state_when_warn == 2 and auton_stow_ok and scada_recovered)
    print(f"  FT-05 Comm Loss: plant_HB_trip={plant_trip_s}s, FUXA_stop_warn={scada_warn_s}s (state={state_when_warn}), "
          f"full_stow_no_SCADA={auton_stow_time_s}s (from {th_b:.1f}° -> {auton_stow_end_deg}°), FUXA_recovered={scada_recovered} -> {'PASS' if passed else 'FAIL'}")
    return {
        "passed": passed,
        "plant_hb_trip_s": plant_trip_s,
        "scada_warn_s": scada_warn_s,
        "state_during_scada_loss": state_when_warn,
        "autonomous_wind_stow_without_scada": auton_stow_ok,
        "autonomous_stow_start_deg": round(th_b, 2),
        "autonomous_stow_end_deg": auton_stow_end_deg,
        "autonomous_stow_time_s": auton_stow_time_s,
        "scada_auto_recovered": scada_recovered,
    }


def ft06_invalid_orders(mb: ModbusTcpClient) -> dict:
    """FT-06: Invalid operator orders via FUXA API (GOTO +70 deg -> code 1; SET_MANUAL in wind -> code 2)."""
    hb, th0 = _clean_start(mb, th_deg=None, t_min=720.0)

    def fuxa_cmd(code: int, sp_deg: float | None = None):
        if sp_deg is not None:
            requests.post(f"{FUXA_URL}/api/setTagValue", json={"tags": [{"id": "t_scada_manual_sp", "value": sp_deg}]}, timeout=5).raise_for_status()
            time.sleep(0.15)
        seq = (_i16(mb.read_holding_registers(11, count=1).registers[0]) + 1) % 29000 + 1
        requests.post(f"{FUXA_URL}/api/setTagValue", json={"tags": [
            {"id": "t_scada_cmd_code", "value": code},
            {"id": "t_scada_cmd_seq", "value": seq},
        ]}, timeout=5).raise_for_status()
        time.sleep(0.30)

    fuxa_cmd(2)           # SET_MANUAL
    fuxa_cmd(3, 70.0)     # Invalid GOTO +70 deg (> 55 deg)
    hb = (hb % 29000) + 1
    _write_plant(mb, 10.0, 2.0, 0.02, 0, 720.0, 0, 1, hb, 1)
    time.sleep(0.10)
    rx1 = _read_plc(mb)

    # Now trigger wind protection (19 m/s) and attempt SET_MANUAL from FUXA
    for _ in range(5):
        hb = (hb % 29000) + 1
        _write_plant(mb, 10.0, 19.0, 0.02, 0, 720.0, 0, 1, hb, 1)
        time.sleep(0.06)
    fuxa_cmd(2)           # SET_MANUAL during WIND_PROTECTION -> must reject code 2
    hb = (hb % 29000) + 1
    _write_plant(mb, 10.0, 19.0, 0.02, 0, 720.0, 0, 1, hb, 1)
    time.sleep(0.10)
    rx2 = _read_plc(mb)

    passed = (rx1["reject_code"] == 1 and (rx1["alarms"] & 512) == 512 and rx1["target"] <= 55.0
              and rx2["reject_code"] == 2 and rx2["state"] == 3)
    print(f"  FT-06 Invalid Orders (FUXA): GOTO +70 -> rej={rx1['reject_code']} (bit9={(rx1['alarms']&512)>0}), MAN_in_WIND -> rej={rx2['reject_code']} (state={rx2['state']}) -> {'PASS' if passed else 'FAIL'}")
    return {
        "passed": passed,
        "goto_70_reject_code": rx1["reject_code"],
        "goto_70_target_deg": rx1["target"],
        "manual_in_wind_reject_code": rx2["reject_code"],
        "state_stayed_wind": rx2["state"],
    }


def ft07_midday_plc_restart(mb: ModbusTcpClient) -> dict:
    """FT-07: Mid-day OpenPLC container restart -> boots in START (0), 2 s self-check, resumes TRACKING (2)."""
    hb, _ = _clean_start(mb, th_deg=None, t_min=600.0)
    mb.close()
    subprocess.run(["docker", "restart", "fv-openplc-runtime"], check=True, capture_output=True)
    time.sleep(2.5)

    # Reconnect and stream live plant telemetry immediately
    for _ in range(20):
        if mb.connect():
            break
        time.sleep(0.25)
    t0 = time.perf_counter()
    states_seen = []
    boot_cmd_max = 0.0
    resumed_s = None
    hb = 1
    while time.perf_counter() - t0 < 6.0:
        hb += 1
        _write_plant(mb, -20.0, 2.0, 0.02, 0, 600.0, 0, 1, hb, 1)
        rx = _read_plc(mb)
        states_seen.append(rx["state"])
        if rx["state"] == 0:
            boot_cmd_max = max(boot_cmd_max, abs(rx["cmd"]))
        if rx["state"] == 2 and resumed_s is None:
            resumed_s = round(time.perf_counter() - t0, 2)
            break
        time.sleep(0.08)

    passed = (0 in states_seen and boot_cmd_max == 0.0 and resumed_s is not None and 1.5 <= resumed_s <= 4.5)
    print(f"  FT-07 Mid-Day PLC Restart: booted_START={0 in states_seen}, start_cmd_max={boot_cmd_max}, resumed_TRACKING={resumed_s}s -> {'PASS' if passed else 'FAIL'}")
    return {
        "passed": passed,
        "booted_in_start": (0 in states_seen),
        "max_cmd_during_start": boot_cmd_max,
        "resumed_tracking_wall_s": resumed_s,
    }


def ft08_dual_fault_wind_and_jam(mb: ModbusTcpClient) -> dict:
    """FT-08: Simultaneous High Wind (19 m/s) + Motor Jam (16 A) -> FAULT (Priority 1) overrides WIND (Priority 2)."""
    hb, th0 = _clean_start(mb, th_deg=None, t_min=900.0)  # Cleanly idle at 15:00 target (~+46 deg)
    y = np.array([math.radians(th0), 0.0, math.radians(th0), 0.0, th0], dtype=float)
    last_I = 0.0
    t_sim = 0.0
    t_log, st_log, I_log, cmd_log = [], [], [], []
    entered_wind = False
    t_jam_wall = None
    fault_override_s = None
    alarms_dual = 0
    cmd_cut = 99.0

    for _ in range(100):
        hb = (hb % 29000) + 1
        wind = 19.0 if t_sim >= 0.4 else 2.0
        jam = t_sim >= 1.2
        if jam and t_jam_wall is None:
            t_jam_wall = time.perf_counter()
        _write_plant(mb, y[4] + 0.10, wind, abs(last_I) + 0.02, 0, 900.0, 0, 2, hb, 1)
        time.sleep(0.052)
        rx = _read_plc(mb)
        t_log.append(t_sim); st_log.append(rx["state"]); I_log.append(abs(last_I)); cmd_log.append(rx["cmd"])
        if rx["state"] == 3:
            entered_wind = True
        if rx["state"] == 5 and fault_override_s is None and t_jam_wall is not None:
            fault_override_s = round((time.perf_counter() - t_jam_wall) * 2.0, 2)
            alarms_dual = rx["alarms"]
            cmd_cut = rx["cmd"]
            break
        y, last_I, _ = step_rk4(y, rx["cmd"], wind, +1.0, 0.10, motor_jam=jam)
        t_sim += 0.10

    passed = (entered_wind and fault_override_s is not None and 1.7 <= fault_override_s <= 2.6
              and (alarms_dual & 1) == 1 and (alarms_dual & 128) == 128 and abs(cmd_cut) < 0.001)
    print(f"  FT-08 Dual Fault (Wind + Jam): entered_WIND={entered_wind}, FAULT_override={fault_override_s}s, alarms={alarms_dual} (bits 0+7), cmd={cmd_cut} -> {'PASS' if passed else 'FAIL'}")
    return {
        "passed": passed,
        "entered_wind_first": entered_wind,
        "fault_override_s": fault_override_s,
        "alarms_at_dual_trip": alarms_dual,
        "cmd_at_trip": cmd_cut,
        "trace": {"t": t_log, "state": st_log, "current_A": I_log, "cmd": cmd_log},
    }


def ft09_limit_escape(mb: ModbusTcpClient) -> dict:
    """FT-09: leave a pressed limit switch (cmd 9). The plant starts resting on the switch, closed loop.

    For each side: reset is rejected (5), escape without alarm ACK is rejected (7), then ACK + escape moves
    the row slowly away, stops by itself clear of the switch, and reset returns to TRACKING. Then, on the
    West switch: the escape stops on overcurrent, on a blocked row, if the opposite switch also reads pressed
    and if the SCADA is stopped. A switch that reads pressed at mid-travel is rejected.
    """
    ACC, DT = 5, 0.25

    def limit_bits(y):
        deg = math.degrees(y[0])
        return 1 if deg <= -60.0 else (2 if deg >= 60.0 else 0)

    def cycle(st, curr=None, frozen=False, step=True, bits=None):
        st["hb"] = (st["hb"] % 29000) + 1
        i_meas = abs(st["I"]) + 0.02 if curr is None else curr
        _write_plant(mb, st["y"][4] + 0.10, 2.0, i_meas, limit_bits(st["y"]) if bits is None else bits,
                     960.0, 0, ACC, st["hb"], 1)
        time.sleep(0.052)
        rx = _read_plc(mb)
        if step and not frozen:
            st["y"], st["I"], _ = step_rk4(st["y"], rx["cmd"], 2.0, 1.0, DT)
        return rx

    def press(side):
        hb, _ = _clean_start(mb, th_deg=None, t_min=960.0)
        th = side * 60.10
        st = {"y": np.array([math.radians(th), 0.0, math.radians(th), 0.0, th]), "I": 0.0, "hb": hb}
        for _ in range(6):
            rx = cycle(st)
        return st, rx

    def command(st, code):
        seq = (_i16(mb.read_holding_registers(11, count=1).registers[0]) + 1) % 29000 + 1
        mb.write_registers(10, [code, seq])
        for _ in range(8):
            rx = cycle(st)
            if rx["cmd_ack"] == seq:
                break
        return rx

    out, trace = {}, {}
    for name, side, bit in [("west", 1, 16), ("east", -1, 8)]:
        st, rx = press(side)
        tripped = rx["state"] == 5 and rx["alarms"] & bit and rx["cmd"] == 0.0
        rej_reset = command(st, 7)["reject_code"]
        rej_no_ack = command(st, 9)["reject_code"]
        still = abs(abs(math.degrees(st["y"][0])) - 60.10) < 0.15
        command(st, 8)
        rx = command(st, 9)
        acc = rx["reject_code"]
        t, t_log, th_log, cmd_log, sw_log = 0.0, [], [], [], []
        max_cmd, wrong_dir = 0.0, False
        while t < 60.0:
            t_log.append(t); th_log.append(math.degrees(st["y"][0])); sw_log.append(limit_bits(st["y"]) != 0)
            rx = cycle(st)
            cmd_log.append(rx["cmd"])
            max_cmd = max(max_cmd, abs(rx["cmd"]))
            wrong_dir |= rx["cmd"] * side > 0
            t += DT
            if not (rx["flags"] & 128):
                break
        end_deg = math.degrees(st["y"][0])
        state_after, cmd_after = rx["state"], rx["cmd"]
        command(st, 7)
        rec = None
        for _ in range(80):
            rx = cycle(st)
            if rx["state"] == 2:
                rec = 2
                break
        out[name] = {
            "reset_reject_while_pressed": rej_reset, "escape_reject_without_ack": rej_no_ack,
            "escape_reject_after_ack": acc, "max_drive_pu": max_cmd, "time_s": round(t, 2),
            "end_deg": round(end_deg, 2), "state_after_escape": state_after, "recovered_state": rec,
        }
        out[name]["passed"] = bool(tripped and still and rej_reset == 5 and rej_no_ack == 7 and acc == 0
                                   and not wrong_dir and 0.29 <= max_cmd <= 0.31 and t < 40.0
                                   and 57.0 <= abs(end_deg) <= 58.5 and state_after == 5 and cmd_after == 0.0 and rec == 2)
        trace[name] = {"t": t_log, "theta": th_log, "cmd": cmd_log, "switch": sw_log}

    # Overcurrent during the escape: aborts within the 2 s overcurrent delay
    st, _ = press(1)
    command(st, 8); command(st, 9)
    abort_s, t = None, 0.0
    while t < 10.0:
        rx = cycle(st, curr=16.0, frozen=True)
        t += DT
        if not (rx["flags"] & 128):
            abort_s = round(t, 2)
            break
    out["overcurrent_abort_s"] = abort_s
    oc_ok = abort_s is not None and abort_s <= 3.5 and rx["cmd"] == 0.0 and rx["state"] == 5 and rx["alarms"] & 1

    # Row blocked without overcurrent: the frozen-inclinometer check stops it
    st, _ = press(1)
    command(st, 8); command(st, 9)
    blocked_s, t = None, 0.0
    while t < 60.0:
        rx = cycle(st, frozen=True)
        t += DT
        if not (rx["flags"] & 128):
            blocked_s = round(t, 2)
            break
    out["blocked_row_stop_s"] = blocked_s
    bl_ok = blocked_s is not None and blocked_s <= 42.0 and rx["cmd"] == 0.0

    # Opposite switch also reads pressed (wiring fault): stops at once
    st, _ = press(1)
    command(st, 8)
    moving = command(st, 9)["flags"] & 128
    for _ in range(3):
        rx = cycle(st, bits=3)
    out["opposite_switch_stops"] = bool(moving and not (rx["flags"] & 128) and rx["cmd"] == 0.0)

    # SCADA lost during the escape (real docker stop, real time): stops before the 2 deg margin is reached
    st, _ = press(1)
    command(st, 8)
    moving = command(st, 9)["flags"] & 128
    stop_proc = subprocess.Popen(["docker", "stop", "-t", "1", "fv-fuxa-scada"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    scada_stop_s = None
    t0 = t_prev = time.perf_counter()
    try:
        while time.perf_counter() - t0 < 30.0:
            st["hb"] = (st["hb"] % 29000) + 1
            _write_plant(mb, st["y"][4] + 0.10, 2.0, abs(st["I"]) + 0.02, limit_bits(st["y"]), 960.0, 0, 1, st["hb"], 1)
            time.sleep(0.04)
            rx = _read_plc(mb)
            now = time.perf_counter()
            st["y"], st["I"], _ = step_rk4(st["y"], rx["cmd"], 2.0, 1.0, now - t_prev)
            t_prev = now
            if not (rx["flags"] & 128):
                scada_stop_s = round(now - t0, 2)
                break
        out["scada_loss_stop_s"] = scada_stop_s
        out["scada_loss_stop_deg"] = round(math.degrees(st["y"][0]), 2)
        scada_ok = bool(moving and scada_stop_s is not None and (rx["alarms"] & 256) and rx["cmd"] == 0.0)
        out["scada_loss_stops"] = scada_ok
    finally:
        stop_proc.wait(timeout=30)
        subprocess.run(["docker", "start", "fv-fuxa-scada"], check=True, capture_output=True)

    # Switch reads pressed at mid-travel (+20 deg): not plausible, so no movement
    hb, _ = _clean_start(mb, th_deg=None, t_min=720.0)
    st = {"y": np.array([math.radians(20.0), 0.0, math.radians(20.0), 0.0, 20.0]), "I": 0.0, "hb": hb}
    mb_seq = None
    for _ in range(4):
        cycle(st, bits=2, step=False)
    rejects = []
    for code in (8, 9):
        mb_seq = (_i16(mb.read_holding_registers(11, count=1).registers[0]) + 1) % 29000 + 1
        mb.write_registers(10, [code, mb_seq])
        for _ in range(8):
            rx = cycle(st, bits=2, step=False)
            if rx["cmd_ack"] == mb_seq:
                break
        rejects.append(rx["reject_code"])
    out["mid_travel_switch_reject_code"] = rejects[1]
    mid_ok = rejects[1] == 7 and rx["cmd"] == 0.0

    passed = bool(out["west"]["passed"] and out["east"]["passed"] and oc_ok and bl_ok and mid_ok
                  and out["opposite_switch_stops"] and scada_ok)
    print(f"  FT-09 Limit Escape: west={out['west']}, east={out['east']}, overcurrent abort={abort_s}s, "
          f"blocked row stop={blocked_s}s, opposite switch stops={out['opposite_switch_stops']}, "
          f"SCADA loss stop={scada_stop_s}s, mid-travel reject={rejects[1]} -> {'PASS' if passed else 'FAIL'}")
    return {"passed": passed, **out, "trace": trace}


def main():
    mb = ModbusTcpClient("127.0.0.1", port=502, timeout=2.0)
    assert mb.connect(), "OpenPLC Modbus TCP not reachable!"

    t_campaign = time.time()
    print("=== Running E5.3 Closed-Loop Fault & Safety Tests (Live OpenPLC + FUXA) ===")
    ft1 = ft01_wind_gust_hysteresis_dwell(mb)
    ft2 = ft02_motor_jam(mb)
    ft3 = ft03_sensor_faults(mb)
    ft4 = ft04_hard_limit(mb)
    ft5 = ft05_comm_losses(mb)
    ft6 = ft06_invalid_orders(mb)
    ft7 = ft07_midday_plc_restart(mb)
    ft8 = ft08_dual_fault_wind_and_jam(mb)
    ft9 = ft09_limit_escape(mb)
    # Leave PLC clean in AUTO after fault suite
    _clean_start(mb, th_deg=0.0, t_min=720.0)
    mb.close()

    # Export the SCADA record of this campaign. This is the only place that writes scada/exports/, so the
    # row counts in the report always belong to this run.
    time.sleep(2.0)
    minutes = math.ceil((time.time() - t_campaign) / 60.0)
    daq_csv, alm_csv = export_daq_csv(ROOT / "scada" / "exports", minutes_back=minutes)
    scada_export = {
        "minutes": minutes,
        "trend_rows": sum(1 for _ in daq_csv.open(encoding="utf-8")) - 1,
        "alarm_records": sum(1 for _ in alm_csv.open(encoding="utf-8")) - 1,
    }
    print(f"  SCADA export: {scada_export}")

    # Plot Fault Evidence Figure
    fig, axes = plt.subplots(2, 3, figsize=(20.5, 8.6), dpi=140)

    # Panel 1: FT-01 Wind Gust Stow + Anti-Chattering + Dwell Exit
    tr1 = ft1["trace"]
    ax = axes[0, 0]
    ax.plot(tr1["t"], tr1["theta"], "#1f77b4", lw=2.0, label="Tracker Angle [°]")
    ax.set_ylabel("Tracker Angle [°]", color="#1f77b4"); ax.set_ylim(-5, 60); ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(tr1["t"], tr1["wind"], "#dc2626", lw=1.2, ls="--", label="Wind Speed [m/s]")
    ax2.plot(tr1["t"], [s * 5 for s in tr1["state"]], "#16a34a", lw=1.4, drawstyle="steps-post", label="PLC State (×5)")
    ax2.set_ylabel("Wind [m/s] / State×5", color="#dc2626"); ax2.set_ylim(0, 26)
    ax.set_xlabel("Simulated Time [s]")
    ax.set_title(f"FT-01: Stow from +55°, 19 m/s ({ft1['opposing_stow_time_s']} s), gusts, dwell")
    ax.legend(loc="upper right", fontsize=8); ax2.legend(loc="center right", fontsize=8)

    # Panel 2: FT-02 Motor Jam Overcurrent Trip
    tr2 = ft2["trace"]
    ax = axes[0, 1]
    ax.plot(tr2["t"], tr2["current_A"], "#dc2626", lw=2.0, label="Motor Current [A]")
    ax.axhline(12.75, color="#f59e0b", ls=":", lw=1.3, label="PLC Overcurrent Limit (12.75 A)")
    ax.set_ylabel("Motor Current [A]"); ax.set_ylim(-1, 18); ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(tr2["t"], tr2["cmd"], "#1f77b4", lw=1.6, ls="--", drawstyle="steps-post", label="Motor Command [pu]")
    ax2.plot(tr2["t"], tr2["state"], "#16a34a", lw=1.5, drawstyle="steps-post", label="PLC State (2→5 FAULT)")
    ax2.set_ylabel("Cmd [pu] / State"); ax2.set_ylim(-0.5, 6.0)
    ax.set_xlabel("Simulated Time [s]")
    ax.set_title(f"FT-02: Blocked Motor Jam (16 A → FAULT in {ft2['trip_sim_s']} s, Immediate Cut)")
    ax.legend(loc="upper left", fontsize=8); ax2.legend(loc="lower right", fontsize=8)

    # Panel 3: FT-08 Simultaneous Dual Fault (Wind + Motor Jam -> FAULT Priority 1)
    tr8 = ft8["trace"]
    ax = axes[1, 0]
    ax.plot(tr8["t"], tr8["current_A"], "#dc2626", lw=2.0, label="Motor Current [A]")
    ax.set_ylabel("Motor Current [A]"); ax.set_ylim(-1, 18); ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(tr8["t"], tr8["state"], "#16a34a", lw=2.0, drawstyle="steps-post", label="PLC State (2→3 WIND→5 FAULT)")
    ax2.plot(tr8["t"], tr8["cmd"], "#1f77b4", lw=1.4, ls="--", drawstyle="steps-post", label="Motor Cmd [pu]")
    ax2.set_ylabel("State / Cmd"); ax2.set_ylim(-1.5, 6.0)
    ax.set_xlabel("Simulated Time [s]")
    ax.set_title(f"FT-08: Dual Fault (19 m/s Wind + Jam) → Priority-1 FAULT Override ({ft8['fault_override_s']} s)")
    ax.legend(loc="upper left", fontsize=8); ax2.legend(loc="lower right", fontsize=8)

    # Panel: FT-09 limit escape
    tr9 = ft9["trace"]["west"]
    ax = axes[0, 2]
    ax.plot(tr9["t"], tr9["theta"], "#1f77b4", lw=2.0, label="Tracker Angle [°]")
    ax.axhline(60.0, color="#dc2626", ls=":", lw=1.3, label="Limit switch (60°)")
    ax.axhline(55.0, color="#64748b", ls=":", lw=1.3, label="Software limit (55°)")
    ax.set_ylabel("Tracker Angle [°]"); ax.set_ylim(54, 61); ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(tr9["t"], tr9["cmd"], "#16a34a", lw=1.5, ls="--", drawstyle="steps-post", label="Motor Cmd [pu]")
    ax2.set_ylabel("Motor Cmd [pu]"); ax2.set_ylim(-1, 1)
    ax.set_xlabel("Simulated Time Since Escape Command [s]")
    ax.set_title(f"FT-09: Escape from the West switch at 30 % drive (stops at {ft9['west']['end_deg']}°)")
    ax.legend(loc="lower left", fontsize=8); ax2.legend(loc="upper right", fontsize=8)

    # Summary scorecard of all fault tests (spans the last two cells)
    gs = axes[1, 1].get_gridspec()
    axes[1, 1].remove(); axes[1, 2].remove()
    ax = fig.add_subplot(gs[1, 1:])
    labels = ["FT-01\nWind/Dwell", "FT-02\nMotor Jam", "FT-03\nSens Faults", "FT-04\nHard Limit",
              "FT-05\nComm Loss", "FT-06\nBad Orders", "FT-07\nPLC Reboot", "FT-08\nDual Fault", "FT-09\nLimit Escape"]
    all_tests = [ft1, ft2, ft3, ft4, ft5, ft6, ft7, ft8, ft9]
    vals = [1 if t["passed"] else 0 for t in all_tests]
    colors = ["#16a34a" if v == 1 else "#dc2626" for v in vals]
    y_pos = np.arange(len(labels))
    ax.barh(y_pos, [100 if v else 30 for v in vals], color=colors, height=0.6)
    notes = [
        f"Stow {ft1['opposing_stow_time_s']}s, Dwell {ft1['dwell_exit_sim_s']}s",
        f"Trip {ft2['trip_sim_s']}s, Rej={ft2['reset_reject_code_while_active']}",
        f"Frz {ft3['frozen_trip_s']}s, OOR {ft3['incl_oor_trip_s']}s, WindOOR {ft3['wind_oor_trip_s']}s",
        f"Cut in ≤ {ft4['response_worst_ms']} ms (10 trials)",
        f"Plant {ft5['plant_hb_trip_s']}s, FUXA stop {ft5['scada_warn_s']}s + stow",
        f"GOTO+70 rej={ft6['goto_70_reject_code']}, MAN/wind rej={ft6['manual_in_wind_reject_code']}",
        f"Boot START -> TRACK in {ft7['resumed_tracking_wall_s']}s",
        f"WIND->FAULT in {ft8['fault_override_s']}s (mask {ft8['alarms_at_dual_trip']})",
        f"W/E escape to {ft9['west']['end_deg']}° / {ft9['east']['end_deg']}°",
    ]
    for i, (v, note) in enumerate(zip(vals, notes)):
        ax.text(3, i, f"{'PASS' if v else 'FAIL'}  |  {note}", va="center", color="white", fontweight="bold", fontsize=8.5)
    ax.set_yticks(y_pos); ax.set_yticklabels(labels, fontsize=8.5)
    ax.set_xlim(0, 105); ax.set_xticks([]); ax.invert_yaxis()
    ax.set_title(f"E5.3 Closed-Loop Safety Verification Scorecard ({sum(vals)}/{len(vals)} PASSED)")

    fig.tight_layout()
    fig.savefig(FIG_DIR / "e5_fault_tests.png", dpi=150)
    plt.close(fig)

    def _strip(d):
        return {k: v for k, v in d.items() if k != "trace"}

    results = {
        "ft01": _strip(ft1),
        "ft02": _strip(ft2),
        "ft03": _strip(ft3),
        "ft04": _strip(ft4),
        "ft05": _strip(ft5),
        "ft06": _strip(ft6),
        "ft07": _strip(ft7),
        "ft08": _strip(ft8),
        "ft09": _strip(ft9),
        "scada_export": scada_export,
        "all_passed": all(t["passed"] for t in all_tests),
    }
    (ROOT / "tests" / "e5_fault_results.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nE5.3 Complete: {sum(vals)}/{len(vals)} PASSED! Saved tests/e5_fault_results.json & tests/figures/e5_fault_tests.png")
    assert results["all_passed"], "One or more E5.3 fault tests failed!"


if __name__ == "__main__":
    main()
