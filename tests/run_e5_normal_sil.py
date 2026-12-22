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

import numpy as np
import requests

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tests"))

sys.path.insert(0, str(ROOT))
from tracking.plot_style import ASH, BASALT, INDIGO, INDIGO_SOFT, OCHRE, PAPER, degrees, heading, hours, limit, panel, plt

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
    fig = plt.figure(figsize=(15, 10.6))
    worst, starts = max(res[k]["max_err_deg"] for k in DAYS), [res[k]["starts"] for k in DAYS]
    heading(fig, "Five simulated days with the PLC in control",
            f"The row never strays more than {worst:.2f}° from its target after the sunrise move, with {min(starts)} to {max(starts)} motor starts a day.")
    gs = fig.add_gridspec(3, 10, height_ratios=[2.0, 1.15, 1.05], left=0.05, right=0.985, top=0.835, bottom=0.035, hspace=0.56, wspace=0.55)

    ax, k = fig.add_subplot(gs[0, :]), "nt2_slope_mar20"
    t, th, tg = (ts[f"{k}_{n}"] for n in ("t", "th", "tg"))
    ax.plot(t, tg, color=BASALT, lw=1.2, label="Target"); ax.plot(t, th, color=INDIGO, lw=2.2, label="Row")
    for x, y, text in ((6.05, 14, "the sun rises,\nthe row lies with the slope"), (8.45, -59, "backtracking ends"), (11.2, 14, "follows the sun"),
                       (15.6, 47, "end of travel, 55°"), (17.95, 12, "back to rest")):
        ax.annotate(text, (x, y), fontsize=11, color=ASH, va="bottom")
    hours(ax, 5, 19, 2); ax.set_xlim(5, 19.6); degrees(ax); ax.legend(loc="lower right", ncol=2)
    panel(ax, "20 March on the 10° slope", "angle of the row, simulated local time")
    box = ax.inset_axes([0.60, 0.10, 0.17, 0.42]); m = (t > 12.0) & (t < 12.5)
    box.plot(t[m], tg[m], color=BASALT, lw=1.2); box.plot(t[m], th[m], color=INDIGO, lw=2.2)
    box.set_xticks([12, 12.5], ["12:00", "12:30"], fontsize=9.5); box.set_yticks([]); box.grid(False)
    box.set_title("steps of about 1.8°", fontsize=10.5, color=ASH, loc="left")

    for i, key in enumerate(DAYS):
        ax = fig.add_subplot(gs[1, 2 * i:2 * i + 2])
        t, st = ts[f"{key}_t"], ts[f"{key}_st"]
        m = (st == 2) & (t >= t[st == 2][0] + 0.05)
        ax.axhspan(-1.5, 1.5, color=INDIGO_SOFT, alpha=0.45, lw=0, zorder=0)
        ax.plot(t[m], (ts[f"{key}_th"] - ts[f"{key}_tg"])[m], color=INDIGO, lw=0.7)
        ax.set_ylim(-2, 2); ax.set_yticks([-1.5, 0, 1.5], ["−1.5°", "0°", "1.5°"] if i == 0 else []); hours(ax, 6, 18, 6)
        ground, date = res[key]["label"].split(" ", 1)[1].split(", ")
        panel(ax, f"{date}, {ground}", f"at most {res[key]['max_err_deg']:.2f}°" + (" from the target" if i == 0 else " (band: allowed)" if i == 1 else ""))

    ax = fig.add_subplot(gs[2, 1:5])
    sensor = res.get("nt7_sensor_error", {})
    y = np.arange(len(DAYS))[::-1]
    for yy, key in zip(y, DAYS):
        a, b = res[key]["max_err_deg"], max((v["max_err_deg"] for n, v in sensor.items() if n.startswith(key)), default=np.nan)
        ax.plot([a, b], [yy, yy], color=INDIGO, lw=1.6)
        ax.plot([a], [yy], "o", ms=9, color=INDIGO); ax.plot([b], [yy], "o", ms=9, color=PAPER, mec=INDIGO, mew=2)
        ax.annotate(f"{a:.2f}°", (a, yy), (-10, 0), textcoords="offset points", ha="right", va="center", fontsize=10.5)
        ax.annotate(f"{b:.2f}°", (b, yy), (10, 0) if b < 1.47 else (-10, 11), textcoords="offset points", ha="left" if b < 1.47 else "center", va="center", fontsize=10.5, bbox=dict(fc=PAPER, ec="none", pad=0.8))
    ax.axvline(1.5, color=ASH, lw=1.3, ls=(0, (5, 3.5))); ax.annotate("limit 1.5°", (1.5, 4.55), (5, 0), textcoords="offset points", fontsize=10, color=ASH, va="center")
    ax.set_yticks(y, [res[k]["label"].split(" ", 1)[1] for k in DAYS]); ax.set_xlim(1.1, 1.58); ax.set_ylim(-0.6, 4.9); ax.set_xticks([]); ax.grid(False)
    panel(ax, "Largest error", "filled: normal sensor; open: sensor wrong by 0.3°, the most allowed")

    ax = fig.add_subplot(gs[2, 5:])
    ax.barh(y, starts, height=0.56, color=INDIGO)
    for yy, v in zip(y, starts):
        ax.annotate(str(v), (v, yy), (-6, 0), textcoords="offset points", ha="right", va="center", fontsize=10.5, color="white")
    ax.axvline(120, color=ASH, lw=1.3, ls=(0, (5, 3.5))); ax.annotate("limit 120", (120, 4.55), (5, 0), textcoords="offset points", fontsize=10, color=ASH, va="center")
    ax.set_yticks([]); ax.set_xlim(0, 135); ax.set_ylim(-0.6, 4.9); ax.set_xticks([]); ax.grid(False)
    panel(ax, "Motor starts in the day", "same order of days")
    fig.savefig(FIG); plt.close(fig)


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
