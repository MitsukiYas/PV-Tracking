"""Generate crisp PNG visual evidence for Phases E3 (PLC State Machine & SiL Architecture)
and E4 (SCADA Exported Trends & Alarm History Chronicle)."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import numpy as np
import pandas as pd
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from tracking.plot_style import ASH, BASALT, FAULT, GROUND, HAIR, INDIGO, INDIGO_SOFT, OCHRE, OCHRE_SOFT, PAPER, heading, panel, plt

OUT = ROOT / "docs" / "evidence"
OUT.mkdir(parents=True, exist_ok=True)


def make_architecture_and_plc_photo():
    fig = plt.figure(figsize=(15, 9.2))
    heading(fig, "How the parts connect, and what the PLC does", "Everything is simulated. The protections are only in the PLC, so they work without the SCADA.")
    left, right = fig.add_axes([0.03, 0.03, 0.45, 0.82]), fig.add_axes([0.52, 0.03, 0.46, 0.82])
    for ax in (left, right):
        ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.axis("off")

    def block(ax, x, y, w, h, title, body, edge=BASALT, fill=PAPER, dashed=False):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="square,pad=0", fc=fill, ec=edge, lw=1.5, ls="--" if dashed else "-"))
        ax.text(x + 0.22, y + h - 0.22, title, va="top", fontsize=13.5)
        ax.text(x + 0.22, y + h - 0.82, body, va="top", fontsize=10.8, color=ASH, linespacing=1.45)

    def arrow(ax, start, end, text="", at=None, color=BASALT, ha="center", bend=0.0):
        ax.add_patch(FancyArrowPatch(start, end, arrowstyle="-|>,head_length=6,head_width=3", lw=1.4, color=color, shrinkA=0, shrinkB=0,
                                     connectionstyle=f"arc3,rad={bend}"))
        if text:
            ax.text(*at, text, ha=ha, va="center", fontsize=10.5, color=BASALT, linespacing=1.3, bbox=dict(fc=PAPER, ec="none", pad=1.5))

    block(left, 0, 8.0, 9.6, 1.75, "Target angles", "Python and pvlib: position of the sun and backtracking on the slope.\nTables with one angle per minute, for four days of the year")
    block(left, 0, 3.9, 3.9, 3.0, "Tracker", "Motor, worm gear, 28 modules,\nwind, sensors and faults\n\nPython for the long tests,\nSimulink for the speed test")
    block(left, 5.7, 3.9, 3.9, 3.0, "PLC", "OpenPLC, one scan every 50 ms\n\nStates, motor control, wind and\nfault protection. Checks every\norder of the operator", INDIGO, INDIGO_SOFT)
    block(left, 5.7, 0.2, 3.9, 2.4, "SCADA", "FUXA: overview, operation\nand trends, 10 alarms,\nexport to CSV")
    block(left, 0, 0.2, 3.9, 2.4, "Electronics", "Only a written specification.\nNothing was built", ASH, PAPER, True)
    arrow(left, (7.65, 8.0), (7.65, 6.9), "tables", (7.65, 7.45))
    arrow(left, (3.9, 6.1), (5.7, 6.1), "angle, wind,\ncurrent, limits", (4.8, 6.72))
    arrow(left, (5.7, 4.7), (3.9, 4.7), "motor", (4.8, 4.35))
    arrow(left, (7.0, 2.6), (7.0, 3.9), "orders", (6.85, 3.25), ha="right"); arrow(left, (8.3, 3.9), (8.3, 2.6), "states, alarms", (8.42, 3.25), ha="left")

    block(right, 0, 7.6, 4.3, 2.15, "Wind protection", "The row goes to 0° and waits.\n14 m/s for 3 s, a gust of 18 m/s,\na broken anemometer or an order", OCHRE, OCHRE_SOFT)
    block(right, 5.7, 7.6, 4.3, 2.15, "Fault", "Motor off: jam, row not moving,\nsensor, limit switch or lost link.\nThe operator must reset it", FAULT, "#F3DAD6")
    block(right, 3.1, 4.9, 3.8, 1.35, "Starting", "Motor off, 2 s of checks")
    right.add_patch(FancyBboxPatch((0, 0.2), 10, 3.4, boxstyle="square,pad=0", fc=GROUND, ec="none"))
    right.text(0.22, 3.38, "Normal operation", va="top", fontsize=13.5)
    block(right, 0.25, 0.45, 2.85, 2.1, "Night", "Sun below 2°,\nrow at 0°")
    block(right, 3.55, 0.45, 2.95, 2.1, "Tracking", "Starts at 1.05° of\nerror, stops 0.50°\nahead", INDIGO, INDIGO_SOFT)
    block(right, 6.95, 0.45, 2.8, 2.1, "Manual", "Angle chosen by\nthe operator, ±55°")
    for a, b in ((3.1, 3.55), (6.5, 6.95)):
        arrow(right, (a, 1.75), (b, 1.75)); arrow(right, (b, 1.2), (a, 1.2))
    arrow(right, (0.8, 3.6), (0.8, 7.6), "wind", (0.8, 5.6), OCHRE); arrow(right, (2.2, 7.6), (2.2, 3.6), "below 11 m/s\nfor 600 s", (2.2, 6.75))
    arrow(right, (9.2, 3.6), (9.2, 7.6), "fault", (9.2, 5.6), FAULT); arrow(right, (4.3, 8.7), (5.7, 8.7), "fault", (5.0, 8.7), FAULT)
    arrow(right, (7.4, 7.6), (6.4, 6.25), "reset", (6.9, 6.95)); arrow(right, (5.0, 4.9), (5.0, 3.6), "checks passed", (5.0, 4.25))
    fig.savefig(OUT / "e3_architecture_and_plc_states.png"); plt.close(fig)


def make_scada_csv_photo():
    alarms = pd.read_csv(ROOT / "scada" / "exports" / "scada_alarms_history.csv")
    trend = pd.read_csv(ROOT / "scada" / "exports" / "scada_trends.csv", parse_dates=["dt"])
    text = {"ALM_01_OVERCURRENT": "Motor overcurrent", "ALM_02_INCL_OOR": "Inclinometer out of range", "ALM_03_INCL_FROZEN": "Row not moving",
            "ALM_04_LIMIT_EAST": "East limit switch", "ALM_05_LIMIT_WEST": "West limit switch", "ALM_06_PLANT_COMM": "Tracker not communicating",
            "ALM_07_WIND_OOR": "Anemometer fault", "ALM_08_HIGH_WIND": "High wind", "ALM_09_SCADA_COMM": "SCADA was disconnected",
            "ALM_10_CMD_REJECTED": "Order rejected"}
    column = next(col for col in ("ontime", "onTime", "dt", "starttime", "start") if col in alarms.columns)
    when = pd.to_datetime(alarms[column], unit="ms" if pd.api.types.is_numeric_dtype(alarms[column]) else None)
    zero = trend["dt"].iloc[0]
    if when.dt.tz is None and zero.tzinfo is not None:
        zero = zero.tz_localize(None)
    at = (when - when.min()).dt.total_seconds() / 60.0
    fig, ax = plt.subplots(figsize=(15, 5.8))
    heading(fig, "The alarm record exported from the SCADA", f"{len(alarms)} alarms of all 10 types in one run of the fault tests ({len(trend)} rows of trends in the other file).")
    for y, (code, name) in enumerate(reversed(text.items())):
        x = at[alarms["name"] == code]
        color = FAULT if code[4:6] <= "06" else OCHRE if code[4:6] <= "08" else ASH
        ax.axhline(y, color=HAIR, lw=0.8, zorder=0); ax.plot(x, [y] * len(x), "o", ms=11, color=color, mec=PAPER, mew=1.5)
        ax.annotate(str(len(x)), (1.0, y), (10, 0), xycoords=("axes fraction", "data"), textcoords="offset points", va="center", fontsize=11.5)
    ax.set_yticks(range(len(text)), list(reversed(text.values())), fontsize=11.5, color=BASALT); ax.grid(False)
    ticks = range(0, int(np.ceil(at.max())) + 1); ax.set_xticks(ticks, [f"{m} min" for m in ticks]); ax.set_xlim(-0.08, at.max() + 0.12)
    for k, (color, name) in enumerate(((FAULT, "stops the motor"), (OCHRE, "sends the row to rest"), (ASH, "only informs"))):
        fig.text(0.60 + 0.125 * k, 0.80, "●", color=color, fontsize=13); fig.text(0.613 + 0.125 * k, 0.802, name, fontsize=11, color=ASH)
    fig.subplots_adjust(left=0.17, right=0.965, top=0.77, bottom=0.08)
    fig.savefig(OUT / "e4_scada_exported_history.png"); plt.close(fig)


class DemoPlant:
    """Tracker loop for the screenshots: a clean PLC start, tracking from 09:00 and one 19 m/s gust at 14:00."""

    def __init__(self):
        import sys
        import threading
        import time
        sys.path.insert(0, str(ROOT / "tests"))
        from sil_loop import Loop, Plc, at_rest

        # A restart clears the last-fault message and the counters left by earlier tests
        plc = Plc()
        subprocess.run(["docker", "restart", "-t", "1", "fv-openplc-runtime"], check=True, capture_output=True)
        plc.reconnect()
        plc.settings()  # the settings the PLC uses by default, so the screen shows them instead of 0
        self.loop = Loop(plc, -44.0, 540.0)
        self.running, self.started = True, None  # started: wall time when tracking begins
        plc.send(8)

        def speed(rx):
            if abs(rx["cmd"]) > 0.001:
                return 5
            return 60 if rx["state"] == 3 else 120

        def run():
            loop = self.loop
            loop.step()
            loop.y = at_rest(loop.rx["table"])
            loop.run(3.0, until=lambda rx: rx["state"] == 2)
            self.started = time.time()
            loop.clock_runs, loop.choose_accel = True, speed
            while self.running:
                loop.wind = 19.0 if 840.0 <= loop.t_min < 845.0 else 3.0
                loop.step()
            plc.close()

        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()

    def wait_until(self, t_min: float):
        import time
        while self.loop.t_min < t_min:
            time.sleep(0.2)

    def stop(self):
        self.running = False
        self.thread.join(timeout=5)


def capture_fuxa_screens():
    """Screenshot the running FUXA client (real tag values) through headless Edge. Needs the Docker stack up."""
    import base64
    import shutil
    import tempfile
    import time
    import requests
    import websocket  # websocket-client, installed with jupyter

    edge = Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")
    port = 9333
    profile = tempfile.mkdtemp()
    proc = subprocess.Popen([
        str(edge), "--headless=new", "--disable-gpu", "--no-first-run", f"--remote-debugging-port={port}",
        f"--remote-allow-origins=http://127.0.0.1:{port}", f"--user-data-dir={profile}",
        "--window-size=1300,860", "about:blank"])
    plant = None
    try:
        for _ in range(40):
            try:
                tabs = requests.get(f"http://127.0.0.1:{port}/json", timeout=1).json()
                page = next(t for t in tabs if t["type"] == "page")
                break
            except Exception:
                time.sleep(0.25)
        ws = websocket.create_connection(page["webSocketDebuggerUrl"], origin=f"http://127.0.0.1:{port}", timeout=90)
        n = 0

        def call(method, **params):
            nonlocal n
            n += 1
            ws.send(json.dumps({"id": n, "method": method, "params": params}))
            while True:
                msg = json.loads(ws.recv())
                if msg.get("id") == n:
                    return msg.get("result", {})

        def open_view(name):
            call("Page.navigate", url=f"http://127.0.0.1:8081/home?viewName={name}")

        def save(fname):
            (OUT / fname).write_bytes(base64.b64decode(call("Page.captureScreenshot", format="png")["data"]))
            print(f"Captured {fname}")

        def mouse(kind, x, y, buttons):
            call("Input.dispatchMouseEvent", type=kind, x=x, y=y, button="left", buttons=buttons, clickCount=1)

        call("Emulation.setDeviceMetricsOverride", width=1300, height=800, deviceScaleFactor=1, mobile=False)
        plant = DemoPlant()
        plant.wait_until(560.0)
        for alarm in requests.get("http://127.0.0.1:8081/api/alarms", timeout=5).json():  # left by earlier tests
            requests.post("http://127.0.0.1:8081/api/alarmack", json={"params": alarm["name"]}, timeout=5)

        open_view("Overview")
        plant.wait_until(660.0)
        save("e4_fuxa_overview_screen.png")
        open_view("Operation")
        time.sleep(8)
        save("e4_fuxa_operation_screen.png")

        open_view("Overview")
        plant.wait_until(840.2)
        time.sleep(6)
        save("e4_fuxa_wind_screen.png")

        plant.wait_until(990.0)
        open_view("Trends")
        time.sleep(12)
        # The chart opens on the last 8 hours. Drag over the end of the axis to zoom in on this scenario.
        share = (time.time() - plant.started - 12.0) / (8 * 3600.0)
        areas = json.loads(call("Runtime.evaluate", returnByValue=True, expression=(
            "JSON.stringify([...document.querySelectorAll('.u-over')].map(e => {"
            "const r = e.getBoundingClientRect(); return [r.x, r.y, r.width, r.height]}))"))["result"]["value"])
        for x, y, w, h in areas:
            x0, x1, ym = x + w * (1.0 - share), x + w - 1, y + h / 2
            mouse("mouseMoved", x0, ym, 0)
            mouse("mousePressed", x0, ym, 1)
            for k in range(1, 6):
                mouse("mouseMoved", x0 + (x1 - x0) * k / 5, ym, 1)
            mouse("mouseReleased", x1, ym, 0)
            time.sleep(3)
        mouse("mouseMoved", 5, 780, 0)
        time.sleep(2)
        save("e4_fuxa_trends_screen.png")
        call("Browser.close")
    finally:
        if plant:
            plant.stop()
        time.sleep(1)
        proc.terminate()
        shutil.rmtree(profile, ignore_errors=True)


if __name__ == "__main__":
    make_architecture_and_plc_photo()
    make_scada_csv_photo()
    if "--figures-only" not in sys.argv:
        capture_fuxa_screens()
    print("Generated all docs/evidence/ PNGs!")
