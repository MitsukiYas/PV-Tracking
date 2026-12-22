"""Normal operation tests (Task E5.2) with a live OpenPLC and the Python tracker model.

  NT-01, NT-02, NT-03a/b/c  full 24-hour days: flat ground in March, 10 deg slope on four dates
  NT-05                     manual mode through FUXA (uses the main PLC and FUXA)
  NT-06                     30 min of night with reversing wind: does the stopped row stay in place?
  NT-07                     the same five days, 05:00 to 18:45, with the inclinometer 0.3 deg off to each side
  step check                10 min in real time against the step scheme of the 24-hour days

NT-07 runs after the rest. Within each group everything except NT-05 runs at the same time, each on its own PLC
(tests/plc_pool.py). About 45 minutes.
Leave the computer free meanwhile: with other heavy work, scans are missed and the run is rejected.

    python tests/run_e5_normal_sil.py                run everything
    python tests/run_e5_normal_sil.py --sensor       only NT-07, keeping the other results
    python tests/run_e5_normal_sil.py --plot-only    redraw the figure from the saved series
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import csv
import json
from pathlib import Path
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import requests

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tests"))

import plc_pool
from sil_loop import P, SCAN_S, Loop, Plc, _i16, at_rest, clean_start

FIG = ROOT / "tests" / "figures" / "e5_normal_tests.png"
RESULTS = ROOT / "tests" / "e5_normal_results.json"
SERIES = ROOT / "tests" / "e5_normal_timeseries.npz"
FUXA_URL = "http://127.0.0.1:8081"

DAYS = {  # key: (label, day table, slope table)
    "nt1_flat_mar20": ("NT-01 flat, 20 Mar", 0, 0),
    "nt2_slope_mar20": ("NT-02 slope, 20 Mar", 0, 1),
    "nt3a_jun21": ("NT-03a slope, 21 Jun", 1, 1),
    "nt3b_dec21": ("NT-03b slope, 21 Dec", 3, 1),
    "nt3c_sep22": ("NT-03c slope, 22 Sep", 2, 1),
}


MAX_TARGET_STEP = 0.04  # deg per PLC scan while the motor is stopped


def day_speed(loop: Loop):
    """Real time while the motor moves. When stopped, up to 120x (6 s per scan), but never so fast that the target
    moves more than MAX_TARGET_STEP between two scans: a real PLC sees it move without jumps."""
    column = f"{('mar_equinox', 'jun_solstice', 'sep_equinox', 'dec_solstice')[loop.day]}_{'sloped' if loop.slope else 'flat'}_deg"
    with open(ROOT / "tracking" / "plc_angle_table.csv", newline="", encoding="utf-8") as f:
        table = np.array([float(row[column]) for row in csv.DictReader(f)])
    rate = np.abs(np.diff(table, append=table[-1])) / 60.0          # deg/s in each minute
    rate = np.maximum(rate, np.append(rate[1:], 0.0))               # and in the next one

    def speed(rx: dict) -> int:
        if abs(rx["cmd"]) > 0.001:
            return 1
        r = rate[int(loop.t_min) % 1440] if rx["state"] == 2 else 0.0
        return 120 if r * SCAN_S * 120 <= MAX_TARGET_STEP else max(1, int(MAX_TARGET_STEP / (r * SCAN_S)))
    return speed


def run_day(key: str, host: str, sensor_error: float = 0.10, hours: tuple = (0.0, 24.0)) -> tuple[str, dict, dict]:
    label, day, slope = DAYS[key]
    P["incl_offset"] = sensor_error  # each run has its own process
    wall0 = time.perf_counter()
    plc = Plc(host)
    loop = clean_start(plc, t_min=60.0 * hours[0], day=day, slope=slope)
    starts0 = loop.rx["starts"]
    loop.choose_accel, loop.clock_runs = day_speed(loop), True
    log = []
    while loop.t_min < 60.0 * hours[1]:
        before = (loop.t_min / 60.0, loop.theta)
        rx = loop.step()
        assert loop.extra_scans <= 2, f"{label}: {loop.extra_scans} PLC scans missed; repeat with the computer free"
        assert rx["state"] in (1, 2), f"{label}: state {rx['state']}, alarms {rx['alarms']} at {before[0]:.2f} h"
        log.append((*before, rx["target"], rx["state"]))
    t, th, tg, st = np.array(log).T
    plc.close()
    return key, summarize(label, t, th, tg, st) | {
        "starts": loop.rx["starts"] - starts0,
        "energy_Wh": round(loop.energy_J / 3600.0, 3),
        "missed_scans": loop.extra_scans,
        "wall_s": round(time.perf_counter() - wall0, 1),
    }, {"t": t, "th": th, "tg": tg, "st": st.astype(np.int8)}


def summarize(label: str, t, th, tg, st) -> dict:
    """Errors against the PLC target. The first 3 min of tracking (sunrise move) are reported apart."""
    err = np.abs(th - tg)
    dt = np.diff(t, append=t[-1]) * 3600.0
    day = st == 2
    rise = day & (t < t[day][0] + 0.05)
    main = day & ~rise
    midday = day & (t >= 9.0) & (t <= 16.0)
    dusk = (st == 1) & (t > 12.0)
    settled_night = (st == 1) & ((t < t[day][0]) | (t > t[day][-1] + 0.05))
    rms = lambda m: float(np.sqrt((err[m] ** 2 * dt[m]).sum() / dt[m].sum()))
    over = lambda m: round(float(dt[m & (err > 1.5)].sum()), 2)
    return {
        "label": label,
        "rms_err_deg": round(rms(main), 4),
        "max_err_deg": round(float(err[main].max()), 4),
        "max_err_hour": round(float(t[main][err[main].argmax()]), 3),
        "seconds_over_1p5_deg": over(main),
        "midday_max_err_deg": round(float(err[midday].max()), 4),
        "sunrise_max_err_deg": round(float(err[rise].max()), 2),
        "sunrise_seconds_over_1p5_deg": over(rise),
        "sunset_max_err_deg": round(float(err[dusk].max()), 2),
        "sunset_seconds_over_1p5_deg": over(dusk),
        "rms_err_with_sunrise_deg": round(rms(day), 4),
        "night_max_abs_deg": round(float(np.abs(th[settled_night]).max()), 3),
    }


def run_night_hold(host: str) -> dict:
    """NT-06: 13 m/s wind (below the 14 m/s stow threshold) that reverses every 30 s, for 30 min of night."""
    plc = Plc(host)
    loop = clean_start(plc, t_min=60.0)
    starts0, angles, states = loop.rx["starts"], [], set()
    loop.accel, loop.wind = 20, 13.0
    while loop.t < 1800.0:
        loop.wind_dir = 1.0 if int(loop.t // 30) % 2 == 0 else -1.0
        states.add(loop.step()["state"])
        angles.append(loop.theta)
    plc.close()
    res = {
        "duration_s": round(loop.t, 1), "wind_ms": 13.0,
        "min_deg": round(min(angles), 3), "max_deg": round(max(angles), 3),
        "motor_starts": loop.rx["starts"] - starts0, "states": sorted(states),
    }
    res["passed"] = max(abs(res["min_deg"]), abs(res["max_deg"])) <= 1.0 and res["motor_starts"] == 0 and res["states"] == [1]
    return res


def run_step_check_half(host: str, fast: bool) -> tuple[bool, np.ndarray, int]:
    plc = Plc(host)
    loop = clean_start(plc, theta_deg=-35.0, t_min=600.0)
    starts0 = loop.rx["starts"]
    loop.clock_runs = True
    loop.choose_accel = day_speed(loop) if fast else None
    log = []
    while loop.t < 600.0:
        t, th = loop.t, loop.theta
        log.append((t, th, loop.step()["target"]))
    plc.close()
    return fast, np.array(log), loop.rx["starts"] - starts0


def compare_steps(real: np.ndarray, fast: np.ndarray, starts_real: int, starts_fast: int) -> dict:
    grid = np.arange(0.0, 600.0, 0.5)
    th = [np.interp(grid, a[:, 0], a[:, 1]) for a in (real, fast)]
    tg = [np.interp(grid, a[:, 0], a[:, 2]) for a in (real, fast)]
    late = grid > 30.0
    d = np.abs(th[0] - th[1])
    res = {
        "duration_s": 600.0, "rms_diff_deg": round(float(np.sqrt((d ** 2).mean())), 4), "max_diff_deg": round(float(d.max()), 4),
        "end_diff_deg": round(float(d[-1]), 4), "starts_real_time": starts_real, "starts_24h_scheme": starts_fast,
        "max_error_real_time_deg": round(float(np.abs(th[0] - tg[0])[late].max()), 3),
        "max_error_24h_scheme_deg": round(float(np.abs(th[1] - tg[1])[late].max()), 3),
    }
    res["passed"] = res["rms_diff_deg"] <= 0.50
    return res


def run_manual_via_fuxa() -> dict:
    """NT-05: AUTO -> MANUAL -> +25 deg -> STOP -> AUTO, with the commands sent through FUXA."""
    plc = Plc()
    loop = clean_start(plc, t_min=720.0)

    def fuxa(code: int, setpoint: float | None = None) -> None:
        def put(tag, value):
            requests.post(f"{FUXA_URL}/api/setTagValue", json={"tags": [{"id": tag, "value": value}]}, timeout=5).raise_for_status()
            loop.run(0.3)
        if setpoint is not None:
            put("t_scada_manual_sp", setpoint)
        put("t_scada_cmd_code", code)
        seq = (_i16(plc.mb.read_holding_registers(11, count=1).registers[0]) + 1) % 29000 + 1
        put("t_scada_cmd_seq", seq)
        assert loop.run(3.0, until=lambda rx: rx["ack_seq"] == seq) is not None, f"FUXA command {code} did not arrive"

    fuxa(2)
    fuxa(3, 25.0)
    loop.run(90.0, until=lambda rx: abs(rx["err"]) < 0.4 and rx["cmd"] == 0.0)
    loop.run(1.0)
    reached, state = round(loop.theta, 2), loop.rx["state"]
    fuxa(3, 40.0)
    loop.run(5.0)
    moving = loop.rx["cmd"]
    fuxa(4)
    loop.run(1.0)
    stopped = loop.rx["cmd"]
    fuxa(1)
    res = {"manual_reached_deg": reached, "state_in_manual": state, "cmd_before_stop": moving, "cmd_after_stop": stopped,
           "state_after_auto": loop.rx["state"]}
    res["passed"] = abs(reached - 25.0) <= 0.5 and state == 4 and moving == 1.0 and stopped == 0.0 and res["state_after_auto"] == 2
    clean_start(plc)
    plc.close()
    return res


def plot(res: dict, ts) -> None:
    colors = {"nt1_flat_mar20": "#64748b", "nt2_slope_mar20": "#d62728", "nt3a_jun21": "#2ca02c", "nt3b_dec21": "#1f77b4", "nt3c_sep22": "#9333ea"}
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 8.8), dpi=150)
    ax = axes[0, 0]
    ax.plot(ts["nt1_flat_mar20_t"], ts["nt1_flat_mar20_tg"], "k--", lw=1.0, label="Target (flat)")
    for k in ("nt1_flat_mar20", "nt2_slope_mar20"):
        ax.plot(ts[f"{k}_t"], ts[f"{k}_th"], color=colors[k], lw=1.7, label=res[k]["label"])
    ax.set_title("Flat ground and 10° slope, 20 March")
    ax = axes[0, 1]
    worst = max(1.5, *(res[k]["max_err_deg"] for k in DAYS))
    for k in DAYS:
        t, st = ts[f"{k}_t"], ts[f"{k}_st"]
        m = (st == 2) & (t >= t[st == 2][0] + 0.05)
        ax.plot(t[m], (ts[f"{k}_th"] - ts[f"{k}_tg"])[m], color=colors[k], lw=0.8, alpha=0.8, label=f"{res[k]['label']} (max {res[k]['max_err_deg']:.2f}°)")
    for v in (1.5, -1.5):
        ax.axhline(v, color="k", ls=":", lw=1.1, label="Limit ±1.5° (REQ-02)" if v > 0 else None)
    ax.set_ylim(-2.5 * worst, 1.6 * worst); ax.set_ylabel("Tracking error [°]")
    ax.set_title("Tracking error, after the 3 min sunrise move")
    ax = axes[1, 0]
    for k in ("nt3a_jun21", "nt2_slope_mar20", "nt3c_sep22", "nt3b_dec21"):
        ax.plot(ts[f"{k}_t"], ts[f"{k}_th"], color=colors[k], lw=1.5, label=res[k]["label"])
    ax.set_title("10° slope on four dates")
    for ax in (axes[0, 0], axes[1, 0]):
        ax.set_ylim(-62, 62); ax.set_ylabel("Tracker angle [°]")
    for ax in (axes[0, 0], axes[0, 1], axes[1, 0]):
        ax.set_xlim(5.0, 19.0); ax.set_xlabel("Simulated local time [h]"); ax.grid(True, alpha=0.3)
    axes[0, 0].legend(fontsize=8); axes[1, 0].legend(fontsize=8); axes[0, 1].legend(fontsize=7.3, loc="lower center", ncol=2)
    ax = axes[1, 1]
    bars = ax.bar(range(len(DAYS)), [res[k]["starts"] for k in DAYS], width=0.55, color=[colors[k] for k in DAYS])
    for b, k in zip(bars, DAYS):
        ax.text(b.get_x() + b.get_width() / 2, b.get_height() - 4, f"{res[k]['starts']}\n({res[k]['rms_err_deg']:.2f}° RMS)", ha="center", va="top", color="white", fontsize=8.5)
    ax.axhline(120, color="#dc2626", ls="--", lw=1.6, label="Limit 120 per day (REQ-04)")
    ax.set_xticks(range(len(DAYS))); ax.set_xticklabels([res[k]["label"].replace(" ", "\n", 1) for k in DAYS], fontsize=8)
    ax.set_ylim(0, 145); ax.grid(True, axis="y", alpha=0.3); ax.legend(fontsize=8); ax.set_title("Motor starts per day")
    fig.tight_layout(); fig.savefig(FIG); plt.close(fig)


def run_sensor_days() -> dict:
    """NT-07: REQ-02 allows an inclinometer error of up to 0.3 deg."""
    jobs = [(key, error) for key in DAYS for error in (-0.3, 0.3)]
    numbers = range(1, len(jobs) + 1)
    plc_pool.up(numbers)
    try:
        with ProcessPoolExecutor(len(jobs)) as pool:
            runs = [pool.submit(run_day, key, plc_pool.host(n), error, (5.0, 18.75)) for n, (key, error) in zip(numbers, jobs)]
            res = {}
            for (key, error), job in zip(jobs, runs):
                s = job.result()[1]
                res[f"{key} {error:+.1f}"] = {k: s[k] for k in ("label", "rms_err_deg", "max_err_deg", "max_err_hour", "seconds_over_1p5_deg",
                                                                "starts", "missed_scans", "wall_s")}
                print(f"NT-07 {error:+.1f} deg", res[f"{key} {error:+.1f}"], flush=True)
    finally:
        plc_pool.down(numbers)
    return res


def main() -> None:
    if "--sensor" in sys.argv:
        res = json.loads(RESULTS.read_text(encoding="utf-8"))
        res["nt7_sensor_error"] = run_sensor_days()
        RESULTS.write_text(json.dumps(res, indent=2), encoding="utf-8")
        return
    if "--plot-only" in sys.argv:
        plot(json.loads(RESULTS.read_text(encoding="utf-8")), np.load(SERIES))
        return
    count = len(DAYS) + 3
    plc_pool.up(range(1, count + 1))
    hosts = [plc_pool.host(n) for n in range(1, count + 1)]
    try:
        with ProcessPoolExecutor(count) as pool:
            days = [pool.submit(run_day, key, hosts[i]) for i, key in enumerate(DAYS)]
            night = pool.submit(run_night_hold, hosts[len(DAYS)])
            halves = [pool.submit(run_step_check_half, hosts[len(DAYS) + 1 + i], fast) for i, fast in enumerate((False, True))]
            res, series = {}, {}
            res["nt5_manual"] = run_manual_via_fuxa()
            print("NT-05", res["nt5_manual"], flush=True)
            res["nt6_night_hold"] = night.result()
            print("NT-06", res["nt6_night_hold"], flush=True)
            (_, real, s_real), (_, fast, s_fast) = (h.result() for h in halves)
            res["step_check"] = compare_steps(real, fast, s_real, s_fast)
            print("Step check", res["step_check"], flush=True)
            for job in days:
                key, summary, data = job.result()
                res[key] = summary
                series |= {f"{key}_{name}": v for name, v in data.items()}
                print(summary, flush=True)
    finally:
        plc_pool.down(range(1, count + 1))
    res["nt7_sensor_error"] = run_sensor_days()
    np.savez_compressed(SERIES, **{k: (v.astype(np.float32) if v.dtype == np.float64 else v) for k, v in series.items()})
    RESULTS.write_text(json.dumps(res, indent=2), encoding="utf-8")
    plot(res, np.load(SERIES))


if __name__ == "__main__":
    main()
