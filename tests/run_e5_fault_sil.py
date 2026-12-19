"""Closed-loop live SiL Fault & Safety Test Suite (Task E5.3: FT-01 through FT-08).

Executes all 8 fault scenarios against LIVE OpenPLC Runtime v4 (127.0.0.1:502)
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

from run_e5_normal_sil import P, step_rk4, _u16, _i16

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
    """FT-01: 19 m/s opposing gust stow (<= 130 s), 12-15 m/s anti-chattering, 600 s dwell recovery."""
    hb, th0 = _clean_start(mb, th_deg=45.0, t_min=900.0)  # 15:00 (+45 deg West)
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
        _write_plant(mb, y[4] + 0.10, wind, abs(last_I) + 0.02, 0, 900.0, 0, 5, hb, 1)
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

    # Part B: Anti-chattering (wind oscillates 12.0 <-> 15.0 m/s for 60 s sim; must STAY in state 3)
    osc_states = []
    for k in range(20):
        wind_osc = 12.0 if (k % 2 == 0) else 15.0
        hb = (hb % 29000) + 1
        _write_plant(mb, y[4], wind_osc, 0.02, 0, 900.0, 0, 20, hb, 1)
        time.sleep(0.055)
        rx = _read_plc(mb)
        osc_states.append(rx["state"])
        t_sim += 1.0
        t_log.append(t_sim); th_log.append(math.degrees(y[0])); w_log.append(wind_osc); st_log.append(rx["state"])

    # Part C: Drop wind to 6.0 m/s -> must hold 600 s simulated dwell (at accel_x=60 -> 60 s sim/s wall = 10 s wall)
    t_dwell0 = time.perf_counter()
    dwell_start_rem = None
    recovered_at_s = None
    rem_mid = None
    for step in range(250):
        hb = (hb % 29000) + 1
        _write_plant(mb, y[4], 6.0, 0.02, 0, 900.0, 0, 60, hb, 1)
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
              and all(s == 3 for s in osc_states) and recovered_at_s is not None and 560.0 <= recovered_at_s <= 640.0)
    print(f"  FT-01 Wind Gust/Hysteresis/Dwell: detect={detect_s}s, stow={stow_s}s (<=130s), osc_all_stow={all(s==3 for s in osc_states)}, dwell_rem_init={dwell_start_rem}s -> exit={recovered_at_s}s -> {'PASS' if passed else 'FAIL'}")
    return {
        "passed": passed,
        "gust_detect_s": detect_s,
        "opposing_stow_time_s": stow_s,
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
    """FT-04: Hard limit switch West (+60 deg) -> immediate motor cut and FAULT."""
    hb, _ = _clean_start(mb, th_deg=None, t_min=960.0)
    t0 = time.perf_counter()
    hb = (hb % 29000) + 1
    _write_plant(mb, 60.0, 2.0, 4.0, 2, 960.0, 0, 1, hb, 1)  # bit1 = West hard limit
    time.sleep(0.065)
    dt_ms = round((time.perf_counter() - t0) * 1000.0, 1)
    rx = _read_plc(mb)
    passed = (rx["state"] == 5 and abs(rx["cmd"]) < 0.001 and (rx["alarms"] & 16) == 16)
    print(f"  FT-04 Hard Limit West: state={rx['state']}, cmd={rx['cmd']}, alarms={rx['alarms']} in {dt_ms} ms -> {'PASS' if passed else 'FAIL'}")
    return {"passed": passed, "state": rx["state"], "cmd": rx["cmd"], "alarms": rx["alarms"], "detect_wall_ms": dt_ms}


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

        # While SCADA is STILL DOWN, inject 19 m/s wind gust for 1.8 s (> 1.0 s reversal pause) -> PLC must autonomously stow!
        for _ in range(30):
            hb = (hb % 29000) + 1
            _write_plant(mb, th_b, 19.0, 0.02, 0, 860.0, 0, 1, hb, 1)
            time.sleep(0.06)
        rx_gust = _read_plc(mb)
        auton_stow_ok = (rx_gust["state"] == 3 and rx_gust["target"] == 0.0 and rx_gust["cmd"] < 0.0)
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
    print(f"  FT-05 Comm Loss: plant_HB_trip={plant_trip_s}s, FUXA_stop_warn={scada_warn_s}s (state={state_when_warn}), auton_stow_no_SCADA={auton_stow_ok}, FUXA_recovered={scada_recovered} -> {'PASS' if passed else 'FAIL'}")
    return {
        "passed": passed,
        "plant_hb_trip_s": plant_trip_s,
        "scada_warn_s": scada_warn_s,
        "state_during_scada_loss": state_when_warn,
        "autonomous_wind_stow_without_scada": auton_stow_ok,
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


def main():
    mb = ModbusTcpClient("127.0.0.1", port=502, timeout=2.0)
    assert mb.connect(), "OpenPLC Modbus TCP not reachable!"

    print("=== Running E5.3 Closed-Loop Fault & Safety Tests (Live OpenPLC + FUXA) ===")
    ft1 = ft01_wind_gust_hysteresis_dwell(mb)
    ft2 = ft02_motor_jam(mb)
    ft3 = ft03_sensor_faults(mb)
    ft4 = ft04_hard_limit(mb)
    ft5 = ft05_comm_losses(mb)
    ft6 = ft06_invalid_orders(mb)
    ft7 = ft07_midday_plc_restart(mb)
    ft8 = ft08_dual_fault_wind_and_jam(mb)
    # Leave PLC clean in AUTO after fault suite
    _clean_start(mb, th_deg=0.0, t_min=720.0)
    mb.close()

    # Plot 2x2 Fault Evidence Figure
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 8.6), dpi=150)

    # Panel 1: FT-01 Wind Gust Stow + Anti-Chattering + Dwell Exit
    tr1 = ft1["trace"]
    ax = axes[0, 0]
    ax.plot(tr1["t"], tr1["theta"], "#1f77b4", lw=2.0, label="Tracker Angle [°]")
    ax.set_ylabel("Tracker Angle [°]", color="#1f77b4"); ax.set_ylim(-5, 52); ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(tr1["t"], tr1["wind"], "#dc2626", lw=1.2, ls="--", label="Wind Speed [m/s]")
    ax2.plot(tr1["t"], [s * 5 for s in tr1["state"]], "#16a34a", lw=1.4, drawstyle="steps-post", label="PLC State (×5)")
    ax2.set_ylabel("Wind [m/s] / State×5", color="#dc2626"); ax2.set_ylim(0, 26)
    ax.set_xlabel("Simulated Time [s]")
    ax.set_title(f"FT-01: 19 m/s Opposing Stow ({ft1['opposing_stow_time_s']} s ≤ 130 s), Anti-Chatter & 600 s Dwell")
    ax.legend(loc="upper right", fontsize=8); ax2.legend(loc="center right", fontsize=8)

    # Panel 2: FT-02 Motor Jam Overcurrent Trip
    tr2 = ft2["trace"]
    ax = axes[0, 1]
    ax.plot(tr2["t"], tr2["current_A"], "#dc2626", lw=2.0, label="Motor Current [A]")
    ax.axhline(12.0, color="#f59e0b", ls=":", lw=1.3, label="PLC Overcurrent Limit (12 A)")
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

    # Panel 4: Summary Scorecard of all 8 Fault Tests
    ax = axes[1, 1]
    labels = ["FT-01\nWind/Dwell", "FT-02\nMotor Jam", "FT-03\nSens Faults", "FT-04\nHard Limit",
              "FT-05\nComm Loss", "FT-06\nBad Orders", "FT-07\nPLC Reboot", "FT-08\nDual Fault"]
    all_tests = [ft1, ft2, ft3, ft4, ft5, ft6, ft7, ft8]
    vals = [1 if t["passed"] else 0 for t in all_tests]
    colors = ["#16a34a" if v == 1 else "#dc2626" for v in vals]
    y_pos = np.arange(len(labels))
    ax.barh(y_pos, [100 if v else 30 for v in vals], color=colors, height=0.6)
    notes = [
        f"Stow {ft1['opposing_stow_time_s']}s, Dwell {ft1['dwell_exit_sim_s']}s",
        f"Trip {ft2['trip_sim_s']}s, Rej={ft2['reset_reject_code_while_active']}",
        f"Frz {ft3['frozen_trip_s']}s, OOR {ft3['incl_oor_trip_s']}s, WindOOR {ft3['wind_oor_trip_s']}s",
        f"Cut in {ft4['detect_wall_ms']} ms (bit 4)",
        f"Plant {ft5['plant_hb_trip_s']}s, FUXA stop {ft5['scada_warn_s']}s + stow",
        f"GOTO+70 rej={ft6['goto_70_reject_code']}, MAN/wind rej={ft6['manual_in_wind_reject_code']}",
        f"Boot START -> TRACK in {ft7['resumed_tracking_wall_s']}s",
        f"WIND->FAULT in {ft8['fault_override_s']}s (mask {ft8['alarms_at_dual_trip']})",
    ]
    for i, (v, note) in enumerate(zip(vals, notes)):
        ax.text(3, i, f"{'PASS' if v else 'FAIL'}  |  {note}", va="center", color="white", fontweight="bold", fontsize=8.5)
    ax.set_yticks(y_pos); ax.set_yticklabels(labels, fontsize=8.5)
    ax.set_xlim(0, 105); ax.set_xticks([]); ax.invert_yaxis()
    ax.set_title(f"E5.3 Closed-Loop Safety Verification Scorecard ({sum(vals)}/8 PASSED)")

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
        "all_passed": all(t["passed"] for t in all_tests),
    }
    (ROOT / "tests" / "e5_fault_results.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nE5.3 Complete: {sum(vals)}/8 PASSED! Saved tests/e5_fault_results.json & tests/figures/e5_fault_tests.png")
    assert results["all_passed"], "One or more E5.3 fault tests failed!"


if __name__ == "__main__":
    main()
