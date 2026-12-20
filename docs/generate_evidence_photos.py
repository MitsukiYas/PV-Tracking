"""Generate crisp PNG visual evidence for Phases E3 (PLC State Machine & SiL Architecture)
and E4 (SCADA Exported Trends & Alarm History Chronicle)."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "docs" / "evidence"
OUT.mkdir(parents=True, exist_ok=True)


def make_architecture_and_plc_photo():
    fig, (left, right) = plt.subplots(1, 2, figsize=(16, 7.6), dpi=170)
    fig.patch.set_facecolor("#ffffff")
    for ax, title in [(left, "How the parts connect (simulation only)"), (right, "PLC states")]:
        ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.axis("off")
        ax.set_title(title, fontsize=14, fontweight="bold", pad=8, color="#0f172a")

    def box(ax, x, y, w, h, title, body, fill, edge, dashed=False):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.18", fc=fill, ec=edge,
                                    lw=1.8, ls="--" if dashed else "-"))
        ax.text(x + w / 2, y + h - 0.2, title, ha="center", va="top", fontsize=11, fontweight="bold", color=edge)
        ax.text(x + w / 2, y + h - 0.66, body, ha="center", va="top", fontsize=9.3, color="#1e293b", linespacing=1.4)

    def arrow(ax, start, end, label="", at=None, color="#334155", dashed=False):
        ax.add_patch(FancyArrowPatch(start, end, arrowstyle="-|>,head_length=6,head_width=3.5", lw=1.7, color=color,
                                     shrinkA=0, shrinkB=0, ls="--" if dashed else "-"))
        if label:
            ax.text(*at, label, ha="center", va="center", fontsize=8.8, color=color, linespacing=1.25,
                    bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none"))

    # --- Left: parts and data flow ---
    box(left, 0.3, 7.9, 9.4, 1.7, "Target angles (Python, pvlib)",
        "Sun position and backtracking adapted to the slope, 1-minute tables for 4 days of the year\n"
        "Hypothetical site: Arequipa climate with an assumed 10° slope", "#eff6ff", "#1d4ed8")
    box(left, 0.3, 3.75, 3.7, 3.0, "Tracker model",
        "24 V motor, worm gear with\n0.40° backlash, 28 modules,\nwind, sensors and faults\n\n"
        "Python: 24-hour and fault tests\nSimulink: test NT-04", "#f0fdf4", "#15803d")
    box(left, 6.0, 3.75, 3.7, 3.0, "PLC (OpenPLC, 50 ms scan)",
        "State machine\nMotor control\nWind and fault protection\nChecks every operator command\n\n"
        "All the protections are here", "#fefce8", "#a16207")
    box(left, 6.0, 0.4, 3.7, 2.2, "SCADA (FUXA)",
        "Overview, operation and trends\n10 alarms with acknowledgement\nCSV export", "#fff7ed", "#c2410c")
    box(left, 0.3, 0.4, 3.7, 2.2, "Controller electronics",
        "Written specification only\nNo schematic, PCB or prototype", "#f8fafc", "#64748b", dashed=True)
    arrow(left, (7.85, 7.9), (7.85, 6.75), "angle tables", (7.85, 7.33), "#1d4ed8")
    arrow(left, (4.0, 5.85), (6.0, 5.85), "angle, wind,\ncurrent, limits", (5.0, 6.35), "#15803d")
    arrow(left, (6.0, 4.6), (4.0, 4.6), "motor\ncommand", (5.0, 4.1), "#a16207")
    arrow(left, (7.1, 2.6), (7.1, 3.75), "commands", (6.75, 3.17), "#c2410c")
    arrow(left, (8.6, 3.75), (8.6, 2.6), "state, alarms", (8.75, 3.17), "#a16207")
    arrow(left, (2.15, 2.6), (2.15, 3.75), "future link to a real tracker", (2.15, 3.17), "#64748b", dashed=True)
    left.text(5.0, 0.02, "Links between tracker, PLC and SCADA: Modbus TCP, local only", ha="center", fontsize=9, color="#475569")

    # --- Right: states, priority and transitions ---
    box(right, 0.3, 7.0, 4.1, 2.5, "3  WIND PROTECTION  (priority 2)",
        "Moves to 0° and waits\nEnters at 14 m/s for 3 s, a gust of 18 m/s,\na wind sensor fault or an operator order",
        "#fffbeb", "#b45309")
    box(right, 5.6, 7.0, 4.1, 2.5, "5  FAULT  (priority 1)",
        "Motor off: jam, inclinometer, limit switch\nor tracker communication lost\n"
        "On a limit switch: acknowledge, then\nLIMIT ESCAPE at 30% drive, then reset", "#fef2f2", "#b91c1c")
    box(right, 3.3, 4.75, 3.4, 1.2, "0  START", "Motor off, 2 s of checks", "#f1f5f9", "#334155")
    right.add_patch(FancyBboxPatch((0.3, 1.0), 9.4, 2.7, boxstyle="round,pad=0,rounding_size=0.18",
                                   fc="#ffffff", ec="#94a3b8", lw=1.4))
    right.text(5.0, 3.5, "Normal operation", ha="center", va="top", fontsize=10.5, fontweight="bold", color="#475569")
    box(right, 0.6, 1.25, 2.4, 1.75, "1  NIGHT", "Sun below 2°\nRow at 0°", "#eef2ff", "#3730a3")
    box(right, 3.8, 1.25, 2.4, 1.75, "2  TRACKING", "Follows the table\nStarts at 1.20° error\nStops 0.75° ahead", "#f0fdf4", "#15803d")
    box(right, 7.0, 1.25, 2.4, 1.75, "4  MANUAL", "Operator angle\nwithin ±55°", "#faf5ff", "#7e22ce")
    arrow(right, (3.0, 2.35), (3.8, 2.35), color="#475569"); arrow(right, (3.8, 1.85), (3.0, 1.85), color="#475569")
    arrow(right, (6.2, 2.35), (7.0, 2.35), color="#475569"); arrow(right, (7.0, 1.85), (6.2, 1.85), color="#475569")
    arrow(right, (0.95, 3.7), (0.95, 7.0), "high\nwind", (0.95, 5.35), "#b45309")
    arrow(right, (2.3, 7.0), (2.3, 3.7), "below 11 m/s\nfor 600 s", (2.3, 5.35), "#475569")
    arrow(right, (8.9, 3.7), (8.9, 7.0), "critical\nfault", (8.9, 5.35), "#b91c1c")
    arrow(right, (4.4, 8.9), (5.6, 8.9), "critical\nfault", (5.0, 9.42), "#b91c1c")
    arrow(right, (5.9, 5.95), (5.9, 7.0), "critical\nfault", (5.4, 6.45), color="#b91c1c")
    arrow(right, (7.2, 7.0), (6.7, 5.6), "fault cleared\nand reset", (7.75, 6.2), "#475569")
    arrow(right, (3.8, 5.95), (3.8, 7.0), "high\nwind", (4.25, 6.45), "#b45309")
    arrow(right, (5.0, 4.75), (5.0, 3.7), "checks OK", (5.0, 4.22), "#475569")
    right.text(5.0, 0.5, "The PLC keeps tracking and protecting the row if the SCADA stops (test FT-05).\n"
               "Manual mode can be entered from night or tracking.", ha="center", va="center", fontsize=9, color="#475569",
               linespacing=1.4)

    fig.tight_layout()
    fig.savefig(OUT / "e3_architecture_and_plc_states.png", dpi=170)
    plt.close(fig)


def make_scada_csv_photo():
    df_t = pd.read_csv(ROOT / "scada" / "exports" / "scada_trends.csv", parse_dates=["dt"])
    df_a = pd.read_csv(ROOT / "scada" / "exports" / "scada_alarms_history.csv")

    fig, axes = plt.subplots(2, 2, figsize=(14.5, 7.6), dpi=160)
    t_rel = (df_t["dt"] - df_t["dt"].iloc[0]).dt.total_seconds() / 60.0

    # Panel 1: Angle & Target from real FUXA DAQ export
    ax = axes[0, 0]
    ax.plot(t_rel, df_t["t_plc_target"], "k--", lw=1.2, label="PLC Target [°]")
    ax.plot(t_rel, df_t["t_plc_incl_filt"], "#2563eb", lw=1.5, label="PLC Filtered Angle [°]")
    ax.set_xlabel("FUXA Recording Elapsed Time [min]"); ax.set_ylabel("Angle [°]")
    ax.set_title(f"FUXA Exported DAQ Trends ({len(df_t)} rows · scada_trends.csv)")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=8.5)

    # Panel 2: Wind & Motor Current from real FUXA DAQ export
    ax = axes[0, 1]
    ax.plot(t_rel, df_t["t_plant_wind"], "#d97706", lw=1.4, label="Wind Speed [m/s]")
    ax.set_ylabel("Wind [m/s]", color="#b45309"); ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    ax2.plot(t_rel, df_t["t_plant_curr"], "#dc2626", lw=1.2, alpha=0.85, label="Motor Current [A]")
    ax2.set_ylabel("Motor Current [A]", color="#dc2626")
    ax.set_xlabel("FUXA Recording Elapsed Time [min]")
    ax.set_title("FUXA Exported Wind Gusts & Overcurrent Events")
    ax.legend(loc="upper left", fontsize=8.5); ax2.legend(loc="upper right", fontsize=8.5)

    # Panel 3: PLC State & Active Alarm Bitmask
    ax = axes[1, 0]
    ax.step(t_rel, df_t["t_plc_state"], where="post", color="#16a34a", lw=1.6, label="PLC State (0..5)")
    ax.set_yticks([0, 1, 2, 3, 4, 5])
    ax.set_yticklabels(["0:START", "1:NIGHT", "2:TRACK", "3:WIND", "4:MAN", "5:FAULT"], fontsize=8)
    ax.set_xlabel("FUXA Recording Elapsed Time [min]"); ax.set_ylabel("PLC State")
    ax.set_title("FUXA Exported State Transitions (Live SiL Fault Campaign)")
    ax.grid(True, alpha=0.3); ax.legend(fontsize=8.5)

    # Panel 4: Alarm History Breakdown (scada_alarms_history.csv)
    ax = axes[1, 1]
    counts = df_a["name"].value_counts()
    colors = ["#dc2626" if "PLANT" in n or "OVER" in n else ("#d97706" if "WIND" in n else "#475569") for n in counts.index]
    bars = ax.barh(range(len(counts)), counts.values, color=colors, height=0.55)
    ax.set_yticks(range(len(counts))); ax.set_yticklabels(counts.index, fontsize=8.5, fontweight="bold")
    ax.invert_yaxis()
    for b, v in zip(bars, counts.values):
        ax.text(v + 0.25, b.get_y() + b.get_height()/2, f"{v} events", va="center", fontsize=8.5, fontweight="bold")
    ax.set_xlim(0, max(counts.values) * 1.28)
    ax.set_xlabel("Logged Alarm Occurrences")
    ax.set_title(f"FUXA Alarm Chronicle ({len(df_a)} total records · scada_alarms_history.csv)")
    ax.grid(True, axis="x", alpha=0.3)

    fig.tight_layout()
    fig.savefig(OUT / "e4_scada_exported_history.png", dpi=160)
    plt.close(fig)


class DemoPlant:
    """Plant loop for the screenshots: a clean PLC start, tracking from 09:00 and one 19 m/s gust at 14:00."""

    def __init__(self):
        import math
        import sys
        import threading
        import time
        sys.path.insert(0, str(ROOT / "tests"))
        from pymodbus.client import ModbusTcpClient
        from run_e5_normal_sil import step_rk4, _i16, _u16

        # A restart clears the last-fault message and the counters left by earlier tests
        subprocess.run(["docker", "restart", "fv-openplc-runtime"], check=True, capture_output=True)
        self.t_min, self.state, self.running = 540.0, 0, True
        self.started = None  # wall time when tracking begins

        def loop():
            mb = ModbusTcpClient("127.0.0.1", port=502, timeout=2.0)
            while not mb.connect():
                time.sleep(0.1)
            y, current, cmd, hb = None, 0.0, 0.0, 0
            while self.running:
                try:
                    if hb == 0:  # the settings the PLC uses by default, so the screen shows them instead of 0
                        mb.write_registers(14, [0, 120, 140, 110, 180, 600])
                    if y is None:
                        target = _i16(mb.read_holding_registers(36, count=1).registers[0]) / 100.0
                        ready = hb > 3
                        y0 = target if ready else 0.0
                        probe = np.array([math.radians(y0), 0.0, math.radians(y0), 0.0, y0])
                        y = probe if ready else None
                    pos = probe if y is None else y
                    gust = 840.0 <= self.t_min < 845.0
                    moving = abs(cmd) > 0.001
                    holding = self.state == 3 and not moving
                    dt = 0.25 if moving else (3.0 if holding else 6.0)
                    hb = hb % 29000 + 1
                    mb.write_registers(0, [_u16(round((pos[4] + 0.10) * 100)), 190 if gust else 30,
                                           _u16(round((abs(current) + 0.02) * 100)), 0, int(self.t_min * 10), 0,
                                           5 if moving else (60 if holding else 10), hb, 1])
                    time.sleep(0.052)
                    r = mb.read_holding_registers(20, count=2).registers
                    self.state, cmd = _i16(r[0]), _i16(r[1]) / 1000.0
                    if y is None or self.state == 0:
                        continue
                    if self.started is None:
                        self.started = time.time()
                    if abs(cmd) > 0.001:
                        y, current, _ = step_rk4(y, cmd, 19.0 if gust else 3.0, 1.0, 0.25)
                    else:
                        y[1] = y[3] = 0.0
                        y[4], current = math.degrees(y[0]), 0.0
                    self.t_min += dt / 60.0
                except Exception:  # the Modbus server is still starting
                    mb.close()
                    time.sleep(0.2)
                    mb.connect()
            mb.close()

        self.thread = threading.Thread(target=loop, daemon=True)
        self.thread.start()

    def wait_until(self, t_min: float):
        import time
        while self.t_min < t_min:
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
        open_view("Operation%20%26%20Config")
        time.sleep(8)
        save("e4_fuxa_operation_screen.png")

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
    capture_fuxa_screens()
    print("Generated all docs/evidence/ PNGs!")
