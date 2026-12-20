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
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15.5, 6.8), dpi=180)
    fig.patch.set_facecolor("#ffffff")

    # --- Left panel: 3-Tier Closed-Loop SiL Architecture ---
    ax1.set_xlim(0, 10); ax1.set_ylim(0, 10); ax1.axis("off")
    ax1.set_title("3-Tier Software-in-the-Loop (SiL) Architecture & Modbus Contract", fontsize=12, fontweight="bold", pad=10, color="#0f172a")

    def box(ax, x, y, w, h, title, body, fc, ec, tc="#0f172a"):
        p = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.15,rounding_size=0.22", fc=fc, ec=ec, lw=2.0)
        ax.add_patch(p)
        ax.text(x + w/2, y + h - 0.38, title, ha="center", va="top", fontsize=9.5, fontweight="bold", color=tc)
        ax.text(x + w/2, y + h - 0.85, body, ha="center", va="top", fontsize=8.0, color="#1e293b", linespacing=1.35)

    box(ax1, 0.4, 7.3, 9.2, 2.1, "1. Solar Geometry & Backtracking Engine (Python · pvlib 0.16.1)",
        "NREL SPA validated vs. NOAA (0.0038° MAE) · Yura/Arequipa (-16.27°, +10° slope, GCR=0.40)\n"
        "Anderson & Mikofski (2020) sloped backtracking · 0.0% shading · 1-min PLC tables (1440 pts/day, 0.0055° max err)",
        "#eff6ff", "#2563eb", "#1d4ed8")

    box(ax1, 0.25, 3.8, 4.05, 2.5, "2. Dynamic Plant (Simulink R2026a)",
        "tracker_plant.slx & solar_tracker_sil.slx\n"
        "• 24 V / 200 W DC motor (I_lim=16 A)\n"
        "• Worm drive 27,000:1 (0.40° backlash)\n"
        "• 28-mod row J=420 kg·m² + Wind torque\n"
        "• Noisy sensors + fault switches",
        "#f0fdf4", "#16a34a", "#15803d")

    box(ax1, 5.70, 3.8, 4.05, 2.5, "3. Virtual PLC (OpenPLC v4 · Docker)",
        "IEC 61131-3 ST · T#50ms (20 Hz)\n"
        "• 6-State Machine + strict safety priority\n"
        "• Lead-step deadband (1.20° / 0.75°)\n"
        "• Wind hysteresis (14/11/18 m/s, 600 s)\n"
        "• Wall vs. Sim-clock watchdogs",
        "#fefce8", "#ca8a04", "#a16207")

    box(ax1, 0.25, 0.5, 4.05, 2.2, "Phase E6.1 Hardware TCU (WIP)",
        "Specification Defined (Spec Only)\n"
        "• 24 V/16 A H-Bridge + 5 mΩ shunt\n"
        "• MEMS incl. + 4–20 mA wind + NC limits\n"
        "• Isolated RS-485 (2.5 kVrms) · KiCad TBD",
        "#f8fafc", "#94a3b8", "#475569")

    box(ax1, 5.70, 0.5, 4.05, 2.2, "4. SCADA Supervision (FUXA · Docker)",
        "ISA-101 UI (http://127.0.0.1:8081)\n"
        "• Overview, Operation/Config, Trends\n"
        "• 10 bitmask alarms + 1 s HB script\n"
        "• Automated CSV history export",
        "#fff7ed", "#ea580c", "#c2410c")

    # Arrows
    def arrow(ax, x1, y1, x2, y2, lbl="", lx=0, ly=0, ls="-", col="#334155"):
        a = FancyArrowPatch((x1, y1), (x2, y2), arrowstyle="-|>,head_length=6,head_width=3.5",
                            lw=1.6, linestyle=ls, color=col)
        ax.add_patch(a)
        if lbl:
            ax.text(lx, ly, lbl, ha="center", va="center", fontsize=7.5, fontweight="bold",
                    color=col, bbox=dict(boxstyle="round,pad=0.18", fc="white", ec="none", alpha=0.9))

    arrow(ax1, 7.72, 7.3, 7.72, 6.3, "Embedded ST Tables", 7.72, 6.82, col="#1d4ed8")
    arrow(ax1, 4.35, 5.45, 5.65, 5.45, "%MW0..8\nSensors", 5.0, 5.92, col="#15803d")
    arrow(ax1, 5.65, 4.55, 4.35, 4.55, "%MW20..26\nCmd/State", 5.0, 4.05, col="#a16207")
    arrow(ax1, 7.30, 2.7, 7.30, 3.8, "%MW10..19\nCmd/Cfg/HB", 6.25, 3.25, col="#c2410c")
    arrow(ax1, 8.15, 3.8, 8.15, 2.7, "%MW20..36\nTelemetry", 9.15, 3.25, col="#a16207")
    arrow(ax1, 2.28, 2.7, 2.28, 3.8, "Future HW\nReplacement", 2.28, 3.25, ls="--", col="#64748b")

    # --- Right panel: PLC 6-State Machine & Priority Hierarchy ---
    ax2.set_xlim(0, 10); ax2.set_ylim(0, 10); ax2.axis("off")
    ax2.set_title("OpenPLC v4 6-State Machine & Safety Priority Hierarchy", fontsize=12, fontweight="bold", pad=10, color="#0f172a")

    states = {
        "FAULT":  (5.5, 7.6, 4.0, 1.7, "5: FAULT (Priority 1 — Latching)",
                   "u_cmd = 0 IMMEDIATELY (1 scan)\nOvercurrent (2 s), Incl OOR/Frozen,\nHard Limits (±60°), Plant HB (3 s)", "#fef2f2", "#dc2626", "#b91c1c"),
        "WIND":   (0.5, 7.6, 4.2, 1.7, "3: WIND_PROTECTION (Priority 2)",
                   "Overrides TRACKING, NIGHT & MANUAL\n≥14 m/s (3 s) | ≥18 m/s gust | Wind OOR\nStow 0° · Exit <11 m/s for 600 s", "#fffbeb", "#d97706", "#b45309"),
        "START":  (3.0, 5.0, 4.0, 1.5, "0: START (Priority 3 — Boot Check)",
                   "u_cmd = 0 · 2.0 s wall-clock self-check\nSensors OK + Limits OK + Plant HB OK", "#f1f5f9", "#475569", "#334155"),
        "NIGHT":  (0.5, 2.4, 2.7, 1.6, "1: NIGHT",
                   "elev < 2.0°\nRest stow 0.0°\nMotor de-energized", "#eef2ff", "#4f46e5", "#3730a3"),
        "TRACK":  (3.65, 2.4, 2.7, 1.6, "2: TRACKING",
                   "elev ≥ 2.0° (AUTO)\nSloped BT 1-min tbl\nLead-step 1.2°/0.75°", "#f0fdf4", "#16a34a", "#15803d"),
        "MANUAL": (6.8, 2.4, 2.7, 1.6, "4: MANUAL",
                   "Operator GOTO/STOP\nPLC clamped ±55°\nBlocked by Wind/Fault", "#faf5ff", "#9333ea", "#7e22ce"),
    }
    for k, (x, y, w, h, t, b, fc, ec, tc) in states.items():
        box(ax2, x, y, w, h, t, b, fc, ec, tc)

    arrow(ax2, 4.7, 8.45, 5.5, 8.45, "Crit Fault", 5.1, 8.85, col="#dc2626")
    arrow(ax2, 7.5, 7.6, 6.2, 6.5, "Cleared +\nFAULT_RESET", 7.85, 7.0, col="#b91c1c")
    arrow(ax2, 3.8, 6.5, 2.6, 7.6, "Wind High", 2.5, 7.0, col="#d97706")
    arrow(ax2, 3.6, 5.0, 1.85, 4.0, "Night", 2.2, 4.55, col="#4f46e5")
    arrow(ax2, 5.0, 5.0, 5.0, 4.0, "Day", 5.35, 4.55, col="#16a34a")
    arrow(ax2, 3.2, 3.35, 3.65, 3.35, "", 0, 0, col="#16a34a")
    arrow(ax2, 3.65, 2.95, 3.2, 2.95, "", 0, 0, col="#4f46e5")
    arrow(ax2, 6.35, 3.35, 6.8, 3.35, "", 0, 0, col="#9333ea")
    arrow(ax2, 6.8, 2.95, 6.35, 2.95, "", 0, 0, col="#16a34a")

    # Autonomy banner at bottom
    p_bot = FancyBboxPatch((0.5, 0.45), 9.0, 1.25, boxstyle="round,pad=0.12,rounding_size=0.18",
                           fc="#ecfeff", ec="#0891b2", lw=1.6)
    ax2.add_patch(p_bot)
    ax2.text(5.0, 1.07,
             "Safety Autonomy Guarantee (Verified in FT-05, FT-07, FT-08):\n"
             "• If FUXA SCADA stops (≥5 s) → Warning bit 8 only; PLC keeps tracking & autonomous stow.\n"
             "• If OpenPLC restarts mid-day → Boots in START (u=0), 2 s self-check, resumes TRACKING.",
             ha="center", va="center", fontsize=7.5, color="#155e75", fontweight="bold")

    fig.tight_layout()
    fig.savefig(OUT / "e3_architecture_and_plc_states.png", dpi=180)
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
