"""Fault and safety tests (Task E5.3) with a live OpenPLC, FUXA and the Python tracker model.

Tests that need FUXA or a PLC restart run one after another on the main PLC, and FUXA records them. The rest
run at the same time on their own PLCs (tests/plc_pool.py). All the times are counted in PLC scans.
Writes tests/e5_fault_results.json, tests/figures/e5_fault_tests.png and scada/exports/. About 4 minutes.
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import csv
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import time

import numpy as np
import pandas as pd
import requests

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "tests"), str(ROOT)]

import plc_pool
from scada.export_scada_csv import export_daq_csv
from tracking.plot_style import ASH, BASALT, FAULT, INDIGO, INDIGO_SOFT, OCHRE, degrees, heading, limit, panel, plt
from sil_loop import SCAN_S, Loop, Plc, _i16, at_rest, clean_start

FUXA_URL = "http://127.0.0.1:8081"
FUXA, OPENPLC = "fv-fuxa-scada", "fv-openplc-runtime"
ALL_ALARMS = ["ALM_01_OVERCURRENT", "ALM_02_INCL_OOR", "ALM_03_INCL_FROZEN", "ALM_04_LIMIT_EAST", "ALM_05_LIMIT_WEST",
              "ALM_06_PLANT_COMM", "ALM_07_WIND_OOR", "ALM_08_HIGH_WIND", "ALM_09_SCADA_COMM", "ALM_10_CMD_REJECTED"]


def r2(v):
    return None if v is None else round(float(v), 2)


def in_fault(rx):
    return rx["state"] == 5


# --------------------------------------------------------------------------- tests on their own PLC


def ft01_wind_stow(host: str) -> dict:
    """19 m/s from 55 deg, 15 min of 12-15 m/s, then 600 s of calm wind before tracking again."""
    loop = clean_start(Plc(host), theta_deg=55.0, t_min=960.0)
    tr = {"t": [], "theta": [], "wind": [], "state": []}

    def log(rx):
        for k, v in zip(tr, (loop.t, loop.theta, loop.wind, rx["state"])):
            tr[k].append(v)
        return False

    loop.accel = 5
    loop.run(2.0, until=log)
    loop.wind = 19.0
    entered = loop.run(1.0, until=lambda rx: log(rx) or rx["state"] == 3)
    stow = loop.run(200.0, until=lambda rx: log(rx) or (abs(loop.theta) <= 0.5 and rx["cmd"] == 0.0))
    starts0, angles, states, t0 = loop.rx["starts"], [], set(), loop.t
    loop.accel = 20
    while loop.t - t0 < 900.0:
        loop.wind = 12.0 if int((loop.t - t0) // 10) % 2 == 0 else 15.0
        rx = loop.step()
        log(rx); states.add(rx["state"]); angles.append(abs(loop.theta))
    starts = loop.rx["starts"] - starts0
    loop.wind = 6.0
    wait = loop.run(700.0, until=lambda rx: log(rx) or rx["state"] == 2)
    res = {
        "stow_start_deg": 55.0, "gust_detect_s": r2(entered), "opposing_stow_time_s": r2(stow and stow + entered),
        "oscillating_wind_sim_s": 900.0, "oscillating_wind_motor_starts": starts, "oscillating_wind_max_abs_deg": r2(max(angles)),
        "wait_exit_s": r2(wait),
    }
    res["passed"] = (entered is not None and entered <= 0.5 and stow is not None and res["opposing_stow_time_s"] <= 130.0
                     and states == {3} and starts == 0 and max(angles) <= 1.0 and wait is not None and 600.0 <= wait <= 602.0)
    return res | {"trace": tr}


def ft10_wind_entry_and_sensor(host: str) -> dict:
    """Sustained wind entry (3 s), and what happens after an anemometer fault."""
    loop = clean_start(Plc(host), t_min=720.0)
    loop.wind = 15.0
    loop.run(2.5)
    short_ignored = loop.rx["state"] == 2
    loop.wind = 9.0
    loop.run(1.0)
    short_ignored &= loop.rx["state"] == 2
    loop.wind = 15.0
    entry = loop.run(5.0, until=lambda rx: rx["state"] == 3)

    loop = clean_start(loop.plc, t_min=720.0)
    loop.wind_reading = 99.9
    oor = loop.run(2.0, until=lambda rx: rx["state"] == 3)
    oor_alarms = loop.rx["alarms"]
    loop.wind_reading, loop.wind = None, 13.5   # sensor back, but the wind is not calm
    loop.accel = 20
    held = loop.run(300.0, until=lambda rx: rx["state"] != 3) is None
    loop.wind = 6.0
    wait = loop.run(700.0, until=lambda rx: rx["state"] == 2)

    loop = clean_start(loop.plc, t_min=720.0)
    loop.accel, loop.wind_reading = 60, 6.3     # frozen reading
    frozen = loop.run(700.0, until=lambda rx: rx["state"] == 3)
    frozen_alarm = loop.rx["alarms"]
    res = {
        "short_wind_ignored": bool(short_ignored), "sustained_entry_s": r2(entry), "sensor_fault_s": r2(oor), "sensor_fault_alarms": oor_alarms,
        "held_at_13p5_ms": held, "wait_after_sensor_s": r2(wait), "frozen_sensor_s": r2(frozen), "frozen_sensor_alarms": frozen_alarm,
    }
    res["passed"] = bool(short_ignored and entry is not None and 3.0 <= entry <= 3.1 and oor is not None and 0.5 <= oor <= 0.6
                         and oor_alarms == 64 and held and wait is not None and 600.0 <= wait <= 602.0
                         and frozen is not None and 600.0 <= frozen <= 606.0 and frozen_alarm & 64)
    return res


def on_switch(plc: Plc, side: int, seed: int = 42) -> Loop:
    loop = clean_start(plc, theta_deg=side * 60.10, t_min=960.0, seed=seed)
    loop.accel = 5
    loop.run(1.5)
    return loop


def escaping(rx) -> bool:
    return bool(rx["flags"] & 128)


def ft09_limit_escape(host: str) -> dict:
    """Leave each limit switch, and check every condition that must stop or reject the escape."""
    plc, out, trace = Plc(host), {}, {}
    for name, side, bit in (("west", 1, 16), ("east", -1, 8)):
        loop = on_switch(plc, side)
        tripped = in_fault(loop.rx) and loop.rx["alarms"] & bit and loop.rx["cmd"] == 0.0
        rej_reset = loop.command(7)["reject"]
        rej_no_ack = loop.command(9)["reject"]
        cause = loop.rx["cause"]
        still = abs(abs(loop.theta) - 60.1) < 0.2
        loop.command(8)
        accepted = loop.command(9)["reject"]
        tr = {"t": [], "theta": [], "cmd": []}
        t0, wrong = loop.t, False
        while escaping(loop.rx) and loop.t - t0 < 60.0:
            for k, v in zip(tr, (loop.t - t0, loop.theta, loop.rx["cmd"])):
                tr[k].append(v)
            wrong |= loop.rx["cmd"] * side > 0
            loop.step()
        took, end, after = loop.t - t0, loop.theta, dict(loop.rx)
        loop.command(7)
        back = loop.run(60.0, until=lambda rx: rx["state"] == 2) is not None
        out[name] = {"reset_reject_while_pressed": rej_reset, "escape_reject_without_ack": rej_no_ack, "escape_reject_after_ack": accepted,
                     "cause_kept": cause, "max_drive_pu": max(abs(c) for c in tr["cmd"]), "time_s": r2(took), "end_deg": r2(end),
                     "state_after_escape": after["state"], "back_to_tracking": back}
        out[name]["passed"] = bool(tripped and still and rej_reset == 5 and rej_no_ack == 7 and accepted == 0 and not wrong
                                   and cause == (5 if side > 0 else 4) and out[name]["max_drive_pu"] <= 0.31 and took < 40.0
                                   and 57.0 <= abs(end) <= 58.5 and after["state"] == 5 and after["cmd"] == 0.0 and back)
        trace[name] = tr

    def start_escape(seed=42):
        loop = on_switch(plc, 1, seed)
        loop.command(8); loop.command(9)
        assert escaping(loop.rx), "escape did not start"
        return loop

    loop = start_escape()
    loop.jam = True      # blocked, 30 % drive reaches the 16 A clamp
    jam_s = loop.run(10.0, until=lambda rx: not escaping(rx))
    blocked = []         # row does not move, no overcurrent, noisy inclinometer
    for seed in range(5):
        loop = start_escape(seed)
        loop.current_reading = 1.2
        blocked.append(loop.run(45.0, until=lambda rx: not escaping(rx), move=False) or 99.0)
    loop = start_escape()
    loop.limits = 3
    opposite = loop.run(1.0, until=lambda rx: not escaping(rx)) is not None
    loop = clean_start(plc, theta_deg=20.0, t_min=842.0)
    loop.limits = 2
    loop.run(0.3)
    loop.command(8)
    mid = loop.command(9)["reject"]
    out |= {"jam_stop_s": r2(jam_s), "blocked_row_stop_s": [r2(b) for b in blocked], "opposite_switch_stops": opposite, "mid_travel_switch_reject_code": mid}
    out["passed"] = bool(out["west"]["passed"] and out["east"]["passed"] and jam_s is not None and jam_s <= 2.6
                         and max(blocked) <= 6.0 and opposite and mid == 7 and loop.rx["cmd"] == 0.0)
    clean_start(plc)
    return out | {"trace": trace["west"]}


# --------------------------------------------------------------------------- tests on the main PLC, recorded by FUXA


def fuxa_ack() -> None:
    """Acknowledge in FUXA, so the next occurrence of the same alarm is recorded as a new one."""
    for alarm in requests.get(f"{FUXA_URL}/api/alarms", timeout=5).json():
        # FUXA can fail to save an alarm (SQLite: "transaction within a transaction") and then it never answers
        for attempt in range(3):
            try:
                requests.post(f"{FUXA_URL}/api/alarmack", json={"params": alarm["name"]}, timeout=5)
                break
            except requests.ReadTimeout:
                print(f"FUXA did not answer the acknowledgement of {alarm['name']} (attempt {attempt + 1})")
                if attempt == 2:
                    raise


def show_to_scada(loop: Loop, seconds: float = 3.5, **kw) -> None:
    """Keep the fault long enough for FUXA, which checks its alarms once per second."""
    loop.accel = 1
    loop.run(seconds, **kw)


def ft02_motor_jam(plc: Plc) -> dict:
    """16 A jam: trip, reset with the jam still there, stuck current reading, recovery."""
    loop = clean_start(plc, t_min=720.0)
    tr = {"t": [], "current": [], "cmd": [], "state": []}

    def log(rx):
        for k, v in zip(tr, (loop.t, abs(loop.current), rx["cmd"], rx["state"])):
            tr[k].append(v)
        return in_fault(rx)

    loop.run(0.5, until=log)
    loop.jam, loop.t_min = True, 900.0
    loop.run(5.0, until=lambda rx: log(rx) or abs(loop.current) > 12.75)
    trip = loop.run(5.0, until=log)
    alarms, cause, cmd = loop.rx["alarms"], loop.rx["cause"], loop.rx["cmd"]
    show_to_scada(loop)
    # With the motor off the current is 0, so the PLC cannot see that the row is still blocked
    reject_jammed = loop.command(7)["reject"]
    retrip = loop.run(10.0, until=in_fault)
    # Current reading stuck high with the motor off: here the reset is rejected
    loop.current_reading = 16.0
    loop.run(2.5)
    reject_stuck = loop.command(7)["reject"]
    loop.jam, loop.current_reading = False, None
    loop.run(0.3)
    loop.command(7)
    recovered = loop.run(5.0, until=lambda rx: rx["state"] == 2) is not None
    th0 = loop.theta
    loop.run(6.0)
    moved = loop.theta - th0
    res = {"trip_s": r2(trip), "alarms_at_trip": alarms, "cause": cause, "reset_reject_with_row_still_jammed": reject_jammed,
           "second_trip_s_after_reset": r2(retrip), "reset_reject_with_current_reading_stuck": reject_stuck,
           "recovered": recovered, "moved_after_recovery_deg": r2(moved)}
    res["passed"] = bool(trip is not None and 1.95 <= trip <= 2.15 and alarms & 1 and cause == 1 and cmd == 0.0 and reject_jammed == 0
                         and retrip is not None and retrip <= 6.0 and reject_stuck == 5 and recovered and moved > 1.0)
    return res | {"trace": tr}


def ft03_sensor_faults(plc: Plc) -> dict:
    """Inclinometer frozen, row that does not move with a noisy sensor, inclinometer and anemometer out of range."""
    loop = clean_start(plc, t_min=720.0)
    loop.t_min, loop.incl_reading = 900.0, round(loop.theta, 2)
    loop.run(3.0, until=lambda rx: abs(rx["cmd"]) >= 0.5)
    frozen = loop.run(8.0, until=in_fault)
    frozen_alarms = loop.rx["alarms"]
    show_to_scada(loop)
    fuxa_ack()

    loop = clean_start(plc, t_min=720.0)
    loop.t_min, loop.current_reading = 900.0, 1.3
    loop.run(3.0, until=lambda rx: abs(rx["cmd"]) >= 0.5, move=False)
    blocked = loop.run(8.0, until=in_fault, move=False)

    loop = clean_start(plc, t_min=720.0)
    before = loop.theta
    loop.incl_reading = 99.99
    oor = loop.run(2.0, until=in_fault)
    oor_alarms, kept = loop.rx["alarms"], loop.rx["incl_filt"]
    show_to_scada(loop)

    loop = clean_start(plc, t_min=720.0)
    loop.wind_reading = 99.9
    wind = loop.run(2.0, until=lambda rx: rx["state"] == 3)
    wind_alarms = loop.rx["alarms"]
    show_to_scada(loop)
    loop.wind_reading = None
    res = {"frozen_s": r2(frozen), "frozen_alarms": frozen_alarms, "blocked_row_noisy_sensor_s": r2(blocked), "incl_out_of_range_s": r2(oor),
           "incl_out_of_range_alarms": oor_alarms, "filter_kept_deg": kept, "wind_out_of_range_s": r2(wind), "wind_out_of_range_alarms": wind_alarms}
    res["passed"] = bool(frozen is not None and 4.9 <= frozen <= 5.6 and frozen_alarms & 4 and blocked is not None and blocked <= 6.0
                         and oor is not None and 0.3 <= oor <= 0.4 and oor_alarms & 2 and abs(kept - before) < 0.5
                         and wind is not None and 0.5 <= wind <= 0.6 and wind_alarms == 64)
    return res


def ft04_hard_limit(plc: Plc) -> dict:
    """Ten trials with the motor running, at random moments of the PLC scan. Real time from write to read."""
    times, ok = [], []
    for k in range(10):
        loop = clean_start(plc, t_min=720.0, seed=k)
        loop.t_min = 900.0
        loop.run(3.0, until=lambda rx: rx["cmd"] == 1.0)
        running = loop.rx["cmd"] == 1.0
        time.sleep(random.uniform(0.0, 0.045))
        loop.limits = 2
        t0 = time.perf_counter()
        for _ in range(5):
            if in_fault(loop.step()):
                break
        times.append((time.perf_counter() - t0) * 1000.0)
        ok.append(running and in_fault(loop.rx) and loop.rx["cmd"] == 0.0 and loop.rx["alarms"] & 16)
    show_to_scada(loop)
    res = {"trials": 10, "response_median_ms": round(float(np.median(times)), 1), "response_worst_ms": round(max(times), 1)}
    res["passed"] = bool(all(ok) and max(times) <= 200.0)
    return res


def ft05_comm_losses(plc: Plc) -> dict:
    """Tracker heartbeat lost (fault), and FUXA really stopped (warning, and a full stow without it)."""
    loop = clean_start(plc, t_min=800.0)
    loop.on = False
    lost = loop.run(6.0, until=in_fault)
    show_to_scada(loop)
    loop.on = True

    loop = clean_start(plc, t_min=860.0)
    start_deg = loop.theta
    subprocess.Popen(["docker", "stop", "-t", "1", FUXA], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        warn = loop.run(30.0, until=lambda rx: rx["alarms"] & 256)
        state = loop.rx["state"]
        loop.accel, loop.wind = 5, 19.0
        stow = loop.run(200.0, until=lambda rx: rx["state"] == 3 and abs(loop.theta) <= 0.5 and rx["cmd"] == 0.0)
        end_deg = loop.theta
        still_down = bool(loop.rx["alarms"] & 256)
    finally:
        up = subprocess.Popen(["docker", "start", FUXA], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    loop.accel, loop.wind = 1, 2.0
    back = loop.run(60.0, until=lambda rx: not rx["alarms"] & 256) is not None
    show_to_scada(loop, 5.0)  # FUXA records its own absence when it returns
    while up.poll() is None:
        loop.step()
    res = {"plant_heartbeat_fault_s": r2(lost), "scada_warning_s": r2(warn), "state_without_scada": state, "stow_start_deg": r2(start_deg),
           "stow_end_deg": r2(end_deg), "stow_time_s": r2(stow), "scada_down_during_stow": still_down, "warning_cleared": back}
    res["passed"] = bool(lost is not None and 3.0 <= lost <= 3.1 and warn is not None and state == 2 and still_down and stow is not None and stow <= 130.0 and back)
    return res


def fuxa_command(loop: Loop, code: int, setpoint: float | None = None) -> dict:
    def put(tag, value):
        requests.post(f"{FUXA_URL}/api/setTagValue", json={"tags": [{"id": tag, "value": value}]}, timeout=5).raise_for_status()
        loop.run(0.3)
    if setpoint is not None:
        put("t_scada_manual_sp", setpoint)
    put("t_scada_cmd_code", code)
    seq = (_i16(loop.plc.mb.read_holding_registers(11, count=1).registers[0]) + 1) % 29000 + 1
    put("t_scada_cmd_seq", seq)
    assert loop.run(3.0, until=lambda rx: rx["ack_seq"] == seq) is not None, f"FUXA command {code} did not arrive"
    return dict(loop.rx)


def ft06_invalid_orders(plc: Plc) -> dict:
    loop = clean_start(plc, t_min=720.0)
    fuxa_command(loop, 2)
    a = fuxa_command(loop, 3, 70.0)
    show_to_scada(loop)
    fuxa_command(loop, 3, 1.0)
    loop.wind = 19.0
    loop.run(1.0)
    b = fuxa_command(loop, 2)
    show_to_scada(loop)
    res = {"goto_70_reject_code": a["reject"], "goto_70_target_deg": a["target"], "manual_in_wind_reject_code": b["reject"], "state_stayed": b["state"]}
    res["passed"] = a["reject"] == 1 and abs(a["target"]) <= 55.0 and b["reject"] == 2 and b["state"] == 3
    return res


def ft07_restart(plc: Plc) -> dict:
    """Restart the PLC container: healthy, with an active fault, and during a wind wait."""

    def restart(loop: Loop) -> Loop:
        subprocess.run(["docker", "restart", "-t", "1", OPENPLC], check=True, capture_output=True)
        plc.reconnect()
        fresh = Loop(plc, loop.theta, loop.t_min)
        fresh.incl_reading, fresh.wind = loop.incl_reading, loop.wind
        return fresh

    def watch(loop: Loop, seconds: float, command: int | None = None):
        """Return the simulated time until the PLC leaves START (None if it does not), and the states and drive seen."""
        states, drive, left = [loop.rx["state"]], 0.0, None
        if command is not None:
            plc.send(command)
        while loop.t < seconds:
            rx = loop.step()
            if rx["state"] == 0:
                drive = max(drive, abs(rx["cmd"]))
            elif left is None:
                left = loop.t
            states.append(rx["state"])
        return left, states, drive

    # Healthy. SET_AUTO is sent at once: it must not shorten the 2 s check.
    loop = clean_start(plc, t_min=600.0)
    loop.command(5)                      # operator wind stow, to see what a restart forgets
    stow_before = bool(loop.rx["flags"] & 8)
    loop = restart(loop)
    left, states, drive = watch(loop, 3.0, command=1)
    stow_after = bool(loop.rx["flags"] & 8)
    healthy = {"start_check_s": r2(left), "states": sorted(set(states)), "drive_in_start": drive, "operator_stow_before": stow_before, "operator_stow_after": stow_after}
    ok1 = left is not None and 2.0 <= left <= 2.15 and set(states) == {0, 2} and drive == 0.0 and stow_before and not stow_after

    # Inclinometer out of range, again with SET_AUTO
    loop = clean_start(plc, t_min=600.0)
    loop.incl_reading = 99.99
    loop = restart(loop)
    _, states, _ = watch(loop, 4.0, command=1)
    with_fault = {"states": sorted(set(states)), "final_state": states[-1], "reset_reject": loop.command(7)["reject"]}
    ok2 = set(states) <= {0, 5} and states[-1] == 5 and with_fault["reset_reject"] == 5
    loop.incl_reading = None

    # Wind between the exit and entry thresholds: the PLC forgot the wait, so it must start stowed
    loop = clean_start(plc, t_min=600.0)
    loop.wind = 13.0
    loop = restart(loop)
    _, states, _ = watch(loop, 4.0)
    in_wind = {"states": sorted(set(states)), "final_state": states[-1], "wait_remaining_s": loop.rx["dwell_s"]}
    ok3 = states[-1] == 3 and set(states) <= {0, 3}
    return {"healthy": healthy, "with_active_fault": with_fault, "in_13_ms_wind": in_wind, "passed": bool(ok1 and ok2 and ok3)}


def ft08_wind_and_jam(plc: Plc) -> dict:
    loop = clean_start(plc, t_min=900.0)
    tr = {"t": [], "current": [], "cmd": [], "state": []}

    def log(rx):
        for k, v in zip(tr, (loop.t, abs(loop.current), rx["cmd"], rx["state"])):
            tr[k].append(v)
        return in_fault(rx)

    loop.run(0.5, until=log)
    loop.wind = 19.0
    loop.run(3.0, until=lambda rx: log(rx) or rx["cmd"] == -1.0)
    entered = loop.rx["state"] == 3
    loop.jam = True
    trip = loop.run(5.0, until=log)
    alarms, cause, cmd = loop.rx["alarms"], loop.rx["cause"], loop.rx["cmd"]
    show_to_scada(loop)
    res = {"entered_wind_first": entered, "fault_after_jam_s": r2(trip), "alarms": alarms, "cause": cause, "cmd": cmd}
    res["passed"] = bool(entered and trip is not None and 1.95 <= trip <= 2.2 and alarms & 129 == 129 and cause == 1 and cmd == 0.0)
    return res | {"trace": tr}


def ft09_on_scada(plc: Plc) -> dict:
    """The part of FT-09 that needs FUXA: both switches in the record, and the SCADA stopped during an escape."""
    loop = on_switch(plc, -1)
    show_to_scada(loop)
    loop = on_switch(plc, 1)
    show_to_scada(loop)
    loop.command(8); loop.command(9)
    started = escaping(loop.rx)
    subprocess.Popen(["docker", "stop", "-t", "1", FUXA], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        stop = loop.run(30.0, until=lambda rx: not escaping(rx))
        alarm, end = bool(loop.rx["alarms"] & 256), loop.theta
    finally:
        subprocess.run(["docker", "start", FUXA], check=True, capture_output=True)
    return {"scada_loss_stop_s": r2(stop), "scada_loss_stop_deg": r2(end), "scada_loss_stops": bool(started and stop is not None and alarm and end > 58.0)}


def wait_fuxa(plc: Plc) -> None:
    for _ in range(60):
        try:
            if requests.get(f"{FUXA_URL}/api/settings", timeout=1).status_code == 200 and plc.read()["alarms"] & 256 == 0:
                return
        except requests.RequestException:
            pass
        time.sleep(0.5)
    raise RuntimeError("FUXA did not come back")


def scada_record(start_ms: int) -> dict:
    """Export what FUXA recorded since start_ms. The only place that writes scada/exports/."""
    trends, alarms = export_daq_csv(ROOT / "scada" / "exports", start_ms=start_ms)
    rows = list(csv.DictReader(alarms.open(encoding="utf-8")))
    names = {n: sum(r["name"].startswith(n) for r in rows) for n in ALL_ALARMS}
    res = {"minutes": round((time.time() * 1000 - start_ms) / 60000.0, 1), "trend_rows": sum(1 for _ in trends.open(encoding="utf-8")) - 1,
           "alarm_records": len(rows), "records_per_alarm": names, "oldest_record_after_start": all(float(r["ontime"]) >= start_ms for r in rows)}
    res["passed"] = all(names.values()) and res["oldest_record_after_start"]
    return res


def plot(res: dict) -> None:
    """Drawn only from the two saved files: the results and the record exported from the SCADA."""
    fig = plt.figure(figsize=(15, 9.8))
    tests = [k for k in res if k.startswith("ft")]
    heading(fig, f"{sum(res[k]['passed'] for k in tests)} of {len(tests)} fault tests passed",
            "Each fault was injected into the simulated tracker while the PLC was in control.")
    gs = fig.add_gridspec(4, 2, width_ratios=[1, 1.12], left=0.045, right=0.985, top=0.84, bottom=0.065, wspace=0.13, hspace=0.75)

    ax = fig.add_subplot(gs[:, 0])
    f3 = res["ft03"]
    rows = [("Limit switch pressed: motor off", res["ft04"]["response_worst_ms"] / 1000, 0.2, "ms", "worst of 10 trials"),
            ("Blocked motor: fault", res["ft02"]["trip_s"], 2.5, "s", "2 s of overcurrent, plus 0.5 s to stop"),
            ("Tracker stops communicating: fault", res["ft05"]["plant_heartbeat_fault_s"], 3.5, "s", "3 s of silence, plus 0.5 s to stop"),
            ("Frozen inclinometer or blocked row: fault", max(f3["frozen_s"], f3["blocked_row_noisy_sensor_s"]), 5.5, "s", "5 s without movement, plus 0.5 s to stop"),
            ("19 m/s wind: from 55° to rest", res["ft01"]["opposing_stow_time_s"], 130.0, "s", "the requirement is for 18 m/s")]
    y = np.arange(len(rows))[::-1] * 1.0
    for yy, (name, v, top, unit, note) in zip(y, rows):
        k = 1000 if unit == "ms" else 1
        ax.barh(yy, 1, height=0.13, color=INDIGO_SOFT); ax.barh(yy, v / top, height=0.13, color=INDIGO)
        ax.annotate(name, (0, yy), (0, 27), textcoords="offset points", fontsize=12.5)
        ax.annotate(note, (0, yy), (0, 12), textcoords="offset points", fontsize=10.5, color=ASH)
        ax.annotate(f"{v * k:.4g} {unit}", (v / top, yy), (0, -11), textcoords="offset points", ha="center", va="top", fontsize=11.5)
        ax.annotate(f"allowed {top * k:g} {unit}", (1, yy), (0, 12), textcoords="offset points", ha="right", fontsize=10.5, color=ASH)
    ax.set_xlim(0, 1); ax.set_ylim(-0.45, 4.55); ax.axis("off")
    panel(ax, "Time to react, against the time allowed", "each bar has its own scale")

    trend = pd.read_csv(ROOT / "scada" / "exports" / "scada_trends.csv", parse_dates=["dt"])
    alarms = pd.read_csv(ROOT / "scada" / "exports" / "scada_alarms_history.csv")
    t = (trend["dt"] - trend["dt"].iloc[0]).dt.total_seconds() / 60.0
    silent = t.diff().shift(-1) > 0.15  # no record: the SCADA was stopped on purpose. Leave a gap
    gap = lambda column: trend[column].mask(silent)
    clock = lambda axis, last: (axis.set_xlim(0, t.max()), axis.set_xticks(range(0, int(t.max()) + 1), [f"{m} min" for m in range(0, int(t.max()) + 1)] if last else []))
    ax = fig.add_subplot(gs[0, 1]); ax.plot(t, gap("t_plc_target"), color=BASALT, lw=1.2, label="Target"); ax.plot(t, gap("t_plc_incl_filt"), color=INDIGO, lw=1.8, label="Row")
    degrees(ax); clock(ax, False); ax.legend(loc="upper right", bbox_to_anchor=(1.0, 1.42), ncol=2)
    panel(ax, "What the SCADA recorded during the tests", "angle of the row; the gaps are the SCADA stopped on purpose")
    ax = fig.add_subplot(gs[1, 1]); ax.plot(t, gap("t_plant_wind").clip(upper=30), color=OCHRE, lw=1.6)
    ax.set_ylim(0, 30); ax.set_yticks([0, 14, 30], ["0", "14", "30"]); clock(ax, False); panel(ax, "Wind, m/s", "")
    ax.annotate("broken sensor, reads 100", (0.98, 26), (-8, 0), textcoords="offset points", ha="right", fontsize=10, color=ASH)
    ax = fig.add_subplot(gs[2, 1]); ax.plot(t, gap("t_plant_curr"), color=INDIGO, lw=1.6)
    ax.set_ylim(0, 18); ax.set_yticks([0, 8, 16]); limit(ax, 12.75, "trips above 12.75 A"); clock(ax, False); panel(ax, "Motor current, A", "")
    ax = fig.add_subplot(gs[3, 1]); names = ["starting", "night", "tracking", "wind", "manual", "fault"]
    state = trend["t_plc_state"].to_numpy().astype(int); edge = np.append(t.to_numpy(), t.max())
    for a, b, k, off in zip(edge[:-1], edge[1:], state, silent):
        if off:
            continue
        ax.plot([a, b], [k, k], color=FAULT if k == 5 else OCHRE if k == 3 else INDIGO, lw=5, solid_capstyle="butt")
    ax.set_yticks(range(6), names); ax.set_ylim(-0.6, 5.6); clock(ax, True); panel(ax, f"State of the PLC. {len(alarms)} alarms recorded, of all 10 types", "")
    fig.savefig(ROOT / "tests" / "figures" / "e5_fault_tests.png"); plt.close(fig)


def main() -> None:
    if "--plot-only" in sys.argv:
        plot(json.loads((ROOT / "tests" / "e5_fault_results.json").read_text(encoding="utf-8")))
        return
    plc_pool.up((11, 12, 13))
    plc = Plc()
    wait_fuxa(plc)
    fuxa_ack()
    start_ms = int(time.time() * 1000)
    res: dict = {}
    try:
        with ProcessPoolExecutor(3) as pool:
            jobs = {k: pool.submit(f, plc_pool.host(i)) for i, (k, f) in enumerate((("ft01", ft01_wind_stow), ("ft09", ft09_limit_escape), ("ft10", ft10_wind_entry_and_sensor)), 11)}
            for key, test in (("ft02", ft02_motor_jam), ("ft03", ft03_sensor_faults), ("ft04", ft04_hard_limit), ("ft08", ft08_wind_and_jam),
                              ("ft06", ft06_invalid_orders), ("ft05", ft05_comm_losses)):
                res[key] = test(plc)
                print(key, {k: v for k, v in res[key].items() if k != "trace"}, flush=True)
                wait_fuxa(plc); fuxa_ack()
            on_scada = ft09_on_scada(plc)
            print("ft09 (SCADA part)", on_scada, flush=True)
            clean_start(plc)
            wait_fuxa(plc)
            res["scada_record"] = scada_record(start_ms)
            res["ft07"] = ft07_restart(plc)
            for key, job in jobs.items():
                res[key] = job.result()
            res["ft09"] |= on_scada
            res["ft09"]["passed"] = bool(res["ft09"]["passed"] and on_scada["scada_loss_stops"])
            for key in ("ft07", "ft01", "ft09", "ft10", "scada_record"):
                print(key, {k: v for k, v in res[key].items() if k != "trace"}, flush=True)
    finally:
        plc_pool.down((11, 12, 13))
    clean_start(plc)
    plc.close()
    for k in ("ft01", "ft02", "ft08", "ft09"):
        res[k].pop("trace")
    res = {k: res[k] for k in sorted(res)}
    res["all_passed"] = all(v["passed"] for v in res.values())
    (ROOT / "tests" / "e5_fault_results.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    plot(res)
    print("ALL PASSED" if res["all_passed"] else "FAILED: " + ", ".join(k for k, v in res.items() if isinstance(v, dict) and not v["passed"]))
    sys.exit(0 if res["all_passed"] else 1)


if __name__ == "__main__":
    main()
