"""Build and deploy the complete ISA-101 FUXA SCADA project for Project E (Phase E4).

Creates scada/solar_tracker_fuxa.json and deploys it to http://127.0.0.1:8081/api/project:
  - Device OpenPLC_v4 (ModbusTCP -> openplc:502, 200 ms polling) matching docs/variable_map.md
  - DAQ logging enabled on angle, target, wind, current, state, and alarms (REQ-16)
  - 10 named bitmask alarms with priorities & operator acknowledgement (E4.2)
  - Server scripts: 1 s SCADA heartbeat + edge-triggered command sender (no stuck buttons, E4.3)
  - 3 ISA-101 HMI views: Overview (with tracker cross-section graphic), Operation & Config, Trends
  - Built-in FUXA Alarms view enabled in header & navigation bar
"""

from __future__ import annotations

import json
from pathlib import Path
import requests

ROOT = Path(__file__).resolve().parent.parent
OUT_JSON = ROOT / "scada" / "solar_tracker_fuxa.json"
FUXA_URL = "http://127.0.0.1:8081"


def _tag(tid: str, name: str, addr_1based: int, divisor: float = 1, daq: bool = False, fmt: int = 0) -> dict:
    t = {
        "id": tid,
        "name": name,
        "type": "Int16",
        "memaddress": "400000",
        "address": str(addr_1based),
        "divisor": divisor,
    }
    if fmt > 0:
        t["format"] = fmt
    if daq:
        t["daq"] = {"enabled": True, "changed": False, "interval": 1, "restored": False}
    return t


def _alarm(name: str, bitmask: int, level: str, text: str, group: str, ackmode: str = "ackactive", tag: str = "t_plc_active_alarms") -> dict:
    """Create a FUXA bitmask alarm.

    FUXA checks its alarms once per second, so it must read a value that lasts. Critical faults come from the
    latched mask (%MW27): some live bits, such as a frozen inclinometer, clear as soon as the motor stops.
    The SCADA loss comes from the unacknowledged mask (%MW28), because FUXA is off while it is active.
    """
    sub_off = {"enabled": False, "min": 0, "max": 0, "timedelay": 0, "checkdelay": 1, "text": "", "group": "", "ackmode": "float"}
    sub_on = {
        "enabled": True,
        "min": 1,
        "max": 1,
        "timedelay": 0,
        "checkdelay": 1,
        "text": text,
        "group": group,
        "ackmode": ackmode,
        "bkcolor": "#dc2626" if level == "highhigh" else ("#d97706" if level == "high" else ("#ca8a04" if level == "low" else "#475569")),
        "color": "#ffffff",
    }
    alr = {
        "name": name,
        "property": {
            "variableId": tag,
            "variableSrc": "d_openplc",
            "bitmask": bitmask,
        },
        "highhigh": sub_on if level == "highhigh" else dict(sub_off),
        "high": sub_on if level == "high" else dict(sub_off),
        "low": sub_on if level == "low" else dict(sub_off),
        "info": sub_on if level == "info" else dict(sub_off),
    }
    return alr


def _val_item(vid: str, name: str, tag_id: str, ranges: list | None = None, fmt: str = "") -> dict:
    prop = {
        "events": [],
        "variable": name,
        "variableId": tag_id,
        "variableSrc": "d_openplc",
        "alarmId": "",
        "alarmSrc": "",
        "alarm": "",
        "alarmColor": "",
        "ranges": ranges or [],
    }
    if fmt:
        prop["format"] = fmt
    return {"id": vid, "type": "svg-ext-value", "name": name, "property": prop, "label": "Value"}


def _btn_script_item(bid: str, label: str, script_id: str, cmd_code: int) -> dict:
    # The parameter value must be a string: the FUXA client calls value.startsWith() on it.
    # FUXA script events have no confirmation dialog, so confirmation is enforced in the PLC where it matters.
    ev = {
        "type": "click",
        "action": "onRunScript",
        "actparam": script_id,
        "actoptions": {
            "params": [{"name": "cmdCode", "type": "value", "value": str(cmd_code)}],
        },
    }
    return {
        "id": bid,
        "type": "svg-ext-html_button",
        "name": label,
        "property": {"events": [ev]},
        "label": "HtmlButton",
    }


def _text_items(vid: str, name: str, tag_id: str, ranges: list) -> dict:
    """One static label per tag value. FUXA value widgets cannot map numbers to text, so each label is
    shown only for its own value (show/hide actions)."""
    items = {}
    for rg in ranges:
        k = rg["min"]
        act = lambda kind, lo, hi: {"variableId": tag_id, "type": kind, "range": {"min": lo, "max": hi}, "options": {}}
        items[f"{vid}_{k}"] = {
            "id": f"{vid}_{k}", "type": "svg-ext-value", "name": f"{name}_{k}", "label": "Value",
            "property": {"events": [], "variableId": "", "ranges": [],
                         "actions": [act("hide", -9999, k - 1), act("hide", k + 1, 9999), act("show", k, k)]},
        }
    return items


def _rotate_item(vid: str, tag_id: str) -> dict:
    """Shape rotated by a tag in degrees. Positive = West side down = clockwise on screen."""
    return {
        "id": vid, "type": "svg-ext-shapes-line", "name": vid, "label": "Shapes",
        "property": {"events": [], "variableId": "", "ranges": [], "actions": [{
            "variableId": tag_id, "type": "rotate", "range": {"min": -65, "max": 65},
            "options": {"minAngle": -65, "maxAngle": 65, "delay": 0},
        }]},
    }


def _input_item(iid: str, name: str, tag_id: str, lo: float, hi: float) -> dict:
    return {
        "id": iid,
        "type": "svg-ext-html_input",
        "name": name,
        "property": {
            "events": [],
            "variable": name,
            "variableId": tag_id,
            "variableSrc": "d_openplc",
            "options": {"updated": True, "numeric": True, "min": lo, "max": hi},
        },
        "label": "HtmlInput",
    }


def _svg_value(vid: str, x: int, y: int, placeholder: str = "---", size: int = 22, color: str = "#0f172a", anchor: str = "middle") -> str:
    return (
        f'<g id="{vid}" type="svg-ext-value" fill="{color}" font-size="{size}" '
        f'font-family="Segoe UI, Arial, sans-serif" font-weight="600" text-anchor="{anchor}">'
        f'<text x="{x}" y="{y}">{placeholder}</text></g>'
    )


def _svg_texts(vid: str, x: int, y: int, ranges: list, size: int = 22, anchor: str = "middle") -> str:
    """Stacked labels for _text_items. A background band is drawn when the range defines one."""
    out = []
    for rg in ranges:
        k, txt, col, bg = rg["min"], rg["text"], rg.get("color", "#0f172a"), rg.get("bkcolor")
        if bg:
            txt = txt.replace("&", "&amp;")
        style = f'stroke="{bg}" stroke-width="{size * 0.55:.0f}" stroke-linejoin="round" paint-order="stroke"' if bg else ""
        out.append(
            f'<g id="{vid}_{k}" type="svg-ext-value" fill="{col}" font-size="{size}" style="display:none" '
            f'font-family="Segoe UI, Arial, sans-serif" font-weight="600" text-anchor="{anchor}">'
            f'<text x="{x}" y="{y}" {style}>{txt.replace(">", "&gt;")}</text></g>'
        )
    return "".join(out)


def _svg_button(bid: str, x: int, y: int, w: int, h: int, text: str, bg: str = "#334155", fg: str = "#ffffff") -> str:
    return (
        f'<g id="{bid}" type="svg-ext-html_button">'
        f'<foreignObject x="{x}" y="{y}" width="{w}" height="{h}">'
        f'<div xmlns="http://www.w3.org/1999/xhtml" id="B-HXB_{bid}" style="width:100%;height:100%;display:flex;'
        f'align-items:center;justify-content:center;background:{bg};color:{fg};border-radius:6px;'
        f'font-family:Segoe UI,Arial,sans-serif;font-size:13px;font-weight:600;cursor:pointer;'
        f'border:1px solid rgba(0,0,0,0.15);box-sizing:border-box;">{text}</div>'
        f'</foreignObject></g>'
    )


def _svg_input(iid: str, x: int, y: int, w: int, h: int) -> str:
    return (
        f'<g id="{iid}" type="svg-ext-html_input">'
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="4" fill="#ffffff" stroke="#94a3b8"/>'  # required by FUXA
        f'<foreignObject x="{x}" y="{y}" width="{w}" height="{h}">'
        f'<input xmlns="http://www.w3.org/1999/xhtml" id="I-HXI_{iid}" type="text" '
        f'style="width:100%;height:100%;padding:4px 8px;font-size:14px;border:none;'
        f'border-radius:4px;background:#ffffff;color:#0f172a;box-sizing:border-box;" />'
        f'</foreignObject></g>'
    )


def _svg_chart(cid: str, x: int, y: int, w: int, h: int) -> str:
    return (
        f'<g id="{cid}" type="svg-ext-html_chart">'
        f'<foreignObject x="{x}" y="{y}" width="{w}" height="{h}">'
        f'<div xmlns="http://www.w3.org/1999/xhtml" id="D-HXC_{cid}" style="width:100%;height:100%;'
        f'background:#ffffff;border:1px solid #cbd5e1;border-radius:6px;"></div>'
        f'</foreignObject></g>'
    )


def build_project() -> dict:
    # -----------------------------------------------------------------------
    # 1. Device & Tags (matching docs/variable_map.md 1:1, 1-based Modbus HR)
    # -----------------------------------------------------------------------
    tags = {
        # Block 1: Plant -> PLC (%MW0..%MW8 -> addr 1..9)
        "t_plant_incl":       _tag("t_plant_incl",       "plant_incl_deg",      1,  divisor=100, daq=True, fmt=2),
        "t_plant_wind":       _tag("t_plant_wind",       "plant_wind_ms",       2,  divisor=10,  daq=True, fmt=1),
        "t_plant_curr":       _tag("t_plant_curr",       "plant_curr_a",        3,  divisor=100, daq=True, fmt=2),
        "t_plant_limits":     _tag("t_plant_limits",     "plant_limits_bits",   4,  divisor=1,   daq=False),
        "t_plant_sim_time":   _tag("t_plant_sim_time",   "plant_sim_time_min",  5,  divisor=10,  daq=True, fmt=1),
        "t_plant_day_sel":    _tag("t_plant_day_sel",    "plant_sim_day_sel",   6,  divisor=1,   daq=False),
        "t_plant_accel":      _tag("t_plant_accel",      "plant_sim_accel_x",   7,  divisor=1,   daq=False),
        "t_plant_hb":         _tag("t_plant_hb",         "plant_heartbeat",     8,  divisor=1,   daq=False),
        "t_plant_slope_mode": _tag("t_plant_slope_mode", "plant_slope_mode",    9,  divisor=1,   daq=False),

        # Block 2: SCADA -> PLC (%MW10..%MW19 -> addr 11..20)
        "t_scada_cmd_code":   _tag("t_scada_cmd_code",   "scada_cmd_code",      11, divisor=1),
        "t_scada_cmd_seq":    _tag("t_scada_cmd_seq",    "scada_cmd_seq",       12, divisor=1),
        "t_scada_manual_sp":  _tag("t_scada_manual_sp",  "scada_manual_sp_deg", 13, divisor=100, fmt=2),
        "t_scada_heartbeat":  _tag("t_scada_heartbeat",  "scada_heartbeat",     14, divisor=1),
        "t_cfg_stow":         _tag("t_cfg_stow",         "cfg_stow_angle_deg",  15, divisor=100, fmt=1),
        "t_cfg_deadband":     _tag("t_cfg_deadband",     "cfg_deadband_deg",    16, divisor=100, fmt=2),
        "t_cfg_wind_enter":   _tag("t_cfg_wind_enter",   "cfg_wind_enter_ms",   17, divisor=10,  fmt=1),
        "t_cfg_wind_exit":    _tag("t_cfg_wind_exit",    "cfg_wind_exit_ms",    18, divisor=10,  fmt=1),
        "t_cfg_wind_gust":    _tag("t_cfg_wind_gust",    "cfg_wind_gust_ms",    19, divisor=10,  fmt=1),
        "t_cfg_wind_dwell":   _tag("t_cfg_wind_dwell",   "cfg_wind_dwell_s",    20, divisor=1),

        # Block 3: PLC -> Plant & SCADA (%MW20..%MW36 -> addr 21..37)
        "t_plc_state":          _tag("t_plc_state",          "plc_state",            21, divisor=1,   daq=True),
        "t_plc_motor_cmd":      _tag("t_plc_motor_cmd",      "plc_motor_cmd_pct",    22, divisor=10,  daq=True, fmt=1),
        "t_plc_target":         _tag("t_plc_target",         "plc_target_deg",       23, divisor=100, daq=True, fmt=2),
        "t_plc_incl_filt":      _tag("t_plc_incl_filt",      "plc_incl_filt_deg",    24, divisor=100, daq=True, fmt=2),
        "t_plc_error":          _tag("t_plc_error",          "plc_error_deg",        25, divisor=100, daq=True, fmt=2),
        "t_plc_motor_starts":   _tag("t_plc_motor_starts",   "plc_motor_starts",     26, divisor=1,   daq=True),
        "t_plc_active_alarms":  _tag("t_plc_active_alarms",  "plc_active_alarms",    27, divisor=1,   daq=True),
        "t_plc_latched_faults": _tag("t_plc_latched_faults", "plc_latched_faults",   28, divisor=1),
        "t_plc_unack_alarms":   _tag("t_plc_unack_alarms",   "plc_unack_alarms",     29, divisor=1),
        "t_plc_last_fault":     _tag("t_plc_last_fault",     "plc_last_fault_code",  30, divisor=1),
        "t_plc_last_fault_min": _tag("t_plc_last_fault_min", "plc_last_fault_min",   31, divisor=10, fmt=1),
        "t_plc_cmd_ack_seq":    _tag("t_plc_cmd_ack_seq",    "plc_cmd_ack_seq",      32, divisor=1),
        "t_plc_cmd_reject":     _tag("t_plc_cmd_reject",     "plc_cmd_reject_code",  33, divisor=1),
        "t_plc_wind_dwell_rem": _tag("t_plc_wind_dwell_rem", "plc_wind_dwell_rem_s", 34, divisor=1),
        "t_plc_mode_flags":     _tag("t_plc_mode_flags",     "plc_mode_flags",       35, divisor=1),
        "t_plc_heartbeat":      _tag("t_plc_heartbeat",      "plc_heartbeat",        36, divisor=1),
        "t_plc_cfg_status":     _tag("t_plc_cfg_status",     "plc_cfg_status",       38, divisor=1),
        "t_plc_table_target":   _tag("t_plc_table_target",   "plc_table_target_deg", 37, divisor=100, daq=True, fmt=2),
    }

    # -----------------------------------------------------------------------
    # 2. Alarms (10 named bitmask alarms with priorities & acknowledgement)
    # -----------------------------------------------------------------------
    alarms = [
        _alarm("ALM_01_OVERCURRENT",   1,   "highhigh", "Motor Overcurrent / Stall (> 12.75 A for 2 s) — Motor Stopped", "Safety", tag="t_plc_latched_faults"),
        _alarm("ALM_02_INCL_OOR",      2,   "highhigh", "Inclinometer Out-of-Range / Disconnected (> ±65°)",              "Sensors", tag="t_plc_latched_faults"),
        _alarm("ALM_03_INCL_FROZEN",   4,   "highhigh", "Row Not Moving or Inclinometer Frozen (motor on for 5 s)",      "Sensors", tag="t_plc_latched_faults"),
        _alarm("ALM_04_LIMIT_EAST",    8,   "highhigh", "East Hard Limit Switch Tripped (-60°)",                          "Safety", tag="t_plc_latched_faults"),
        _alarm("ALM_05_LIMIT_WEST",    16,  "highhigh", "West Hard Limit Switch Tripped (+60°)",                          "Safety", tag="t_plc_latched_faults"),
        _alarm("ALM_06_PLANT_COMM",    32,  "highhigh", "Plant (Simulink) Communication Loss (HB ≥ 3 s)",                 "Comms", tag="t_plc_latched_faults"),
        _alarm("ALM_07_WIND_OOR",      64,  "high",     "Anemometer Fault (out of range or frozen) — Wind Stow",         "Wind"),
        _alarm("ALM_08_HIGH_WIND",     128, "high",     "High Wind Protection Active (≥ 14 m/s 3 s or ≥ 18 m/s gust)",    "Wind"),
        _alarm("ALM_09_SCADA_COMM",    256, "low",      "SCADA Was Disconnected (PLC Ran Autonomously)",                  "Comms", ackmode="float", tag="t_plc_unack_alarms"),
        _alarm("ALM_10_CMD_REJECTED",  512, "info",     "Operator Command Rejected by PLC Interlock",                     "Operator", ackmode="float"),
    ]

    # -----------------------------------------------------------------------
    # 3. Charts (E4.2 Trends: Angle/Target + Wind/Current/State)
    # -----------------------------------------------------------------------
    charts = [
        {
            "id": "chart_tracking",
            "name": "Tracker Angle vs Target",
            "lines": [
                {"id": "t_plc_incl_filt",    "name": "Actual Angle (Filtered) [deg]", "device": "OpenPLC_v4", "color": "#1d4ed8", "yaxis": 1},
                {"id": "t_plc_target",       "name": "Active Target [deg]",           "device": "OpenPLC_v4", "color": "#dc2626", "yaxis": 1},
                {"id": "t_plc_table_target", "name": "Solar Table Target [deg]",      "device": "OpenPLC_v4", "color": "#64748b", "yaxis": 1},
            ],
        },
        {
            "id": "chart_wind_curr",
            "name": "Wind Speed, Motor Current & State",
            "lines": [
                {"id": "t_plant_wind", "name": "Wind Speed [m/s]",   "device": "OpenPLC_v4", "color": "#0284c7", "yaxis": 1},
                {"id": "t_plant_curr", "name": "Motor Current [A]",  "device": "OpenPLC_v4", "color": "#d97706", "yaxis": 1},
                {"id": "t_plc_state",  "name": "PLC State [0..5]",   "device": "OpenPLC_v4", "color": "#334155", "yaxis": 2},
            ],
        },
    ]

    # -----------------------------------------------------------------------
    # 4. Server Scripts (1 s SCADA Heartbeat + Edge-Triggered Command Sender)
    # -----------------------------------------------------------------------
    scripts = [
        {
            "id": "scr_scada_hb",
            "name": "scada_heartbeat_tick",
            "mode": "SERVER",
            "parameters": [],
            "scheduling": {"mode": "interval", "interval": 1},
            "code": (
                "let cur = Number($getTag('t_scada_heartbeat')) || 0;\n"
                "let nxt = (cur + 1) % 30000;\n"
                "$setTag('t_scada_heartbeat', nxt);\n"
            ),
        },
        {
            "id": "scr_send_cmd",
            "name": "send_plc_command",
            "mode": "SERVER",
            "parameters": [{"name": "cmdCode", "type": "value"}],
            # One command at a time. The sequence number (which triggers the PLC) is written only after the
            # command code has been read back from the PLC, so an old code can never be executed again.
            "code": """
const wait = (ms) => new Promise((done) => setTimeout(done, ms));
const reads = async (tag, want) => {
  for (let i = 0; i < 12; i++) {
    if (Number($getTag(tag)) === want) return true;
    await wait(100);
  }
  return false;
};
const send = async (code) => {
  let ready = false;
  for (let n = 0; n < 3 && !ready; n++) {
    await $setTag('t_scada_cmd_code', code);
    await wait(250);
    ready = await reads('t_scada_cmd_code', code);
  }
  if (!ready) { console.log('command ' + code + ' not sent: the PLC did not confirm the code'); return; }
  const seq = (((Number($getTag('t_scada_cmd_seq')) || 0) + 1) % 29000) + 1;
  for (let n = 0; n < 3; n++) {
    await $setTag('t_scada_cmd_seq', seq);
    if (await reads('t_plc_cmd_ack_seq', seq)) return;
  }
  console.log('command ' + code + ' not acknowledged by the PLC');
};
globalThis.trackerCmdQueue = (globalThis.trackerCmdQueue || Promise.resolve())
  .then(() => send(Number(cmdCode))).catch((err) => console.log(err));
await globalThis.trackerCmdQueue;
""",
        },
    ]

    # -----------------------------------------------------------------------
    # 5. State & Reject Code Value Mappings (ISA-101 muted normal, vivid abnormal)
    # -----------------------------------------------------------------------
    state_ranges = [
        {"type": "step", "min": 0, "max": 0, "text": "START (SELF-CHECK)", "color": "#334155", "bkcolor": "#e2e8f0"},
        {"type": "step", "min": 1, "max": 1, "text": "NIGHT (STOW)",       "color": "#334155", "bkcolor": "#cbd5e1"},
        {"type": "step", "min": 2, "max": 2, "text": "TRACKING (AUTO)",    "color": "#166534", "bkcolor": "#dcfce7"},
        {"type": "step", "min": 3, "max": 3, "text": "WIND PROTECTION",    "color": "#ffffff", "bkcolor": "#d97706"},
        {"type": "step", "min": 4, "max": 4, "text": "MANUAL MODE",        "color": "#1e40af", "bkcolor": "#dbeafe"},
        {"type": "step", "min": 5, "max": 5, "text": "FAULT — STOPPED",    "color": "#ffffff", "bkcolor": "#dc2626"},
    ]
    reject_ranges = [
        {"type": "step", "min": 0, "max": 0, "text": "OK (Accepted)",                "color": "#475569"},
        {"type": "step", "min": 1, "max": 1, "text": "REJECTED: Outside ±55° Limit", "color": "#dc2626"},
        {"type": "step", "min": 2, "max": 2, "text": "REJECTED: Blocked by Wind",    "color": "#d97706"},
        {"type": "step", "min": 3, "max": 3, "text": "REJECTED: Blocked by Fault",   "color": "#dc2626"},
        {"type": "step", "min": 4, "max": 4, "text": "REJECTED: Not in Manual Mode", "color": "#d97706"},
        {"type": "step", "min": 5, "max": 5, "text": "REJECTED: Fault Still Active", "color": "#dc2626"},
        {"type": "step", "min": 6, "max": 6, "text": "REJECTED: Unknown Command",    "color": "#dc2626"},
        {"type": "step", "min": 7, "max": 7, "text": "REJECTED: Escape Not Allowed (ACK first)", "color": "#dc2626"},
    ]
    cfg_ranges = [
        {"type": "step", "min": 0, "max": 0, "text": "All settings in use", "color": "#475569"},
        {"type": "step", "min": 1, "max": 1, "text": "Stow angle out of range: limited to ±30°", "color": "#dc2626"},
        {"type": "step", "min": 2, "max": 2, "text": "Deadband out of range: using 1.05°", "color": "#dc2626"},
        {"type": "step", "min": 3, "max": 3, "text": "Wind entry out of range: using 14 m/s", "color": "#dc2626"},
        {"type": "step", "min": 4, "max": 4, "text": "Wind exit out of range: using 11 m/s", "color": "#dc2626"},
        {"type": "step", "min": 5, "max": 5, "text": "Gust limit out of range: using 18 m/s", "color": "#dc2626"},
        {"type": "step", "min": 6, "max": 6, "text": "Wait time out of range: using 600 s", "color": "#dc2626"},
    ]
    fault_code_ranges = [
        {"type": "step", "min": 0,  "max": 0,  "text": "None"},
        {"type": "step", "min": 1,  "max": 1,  "text": "1: Motor Overcurrent / Stall", "color": "#dc2626"},
        {"type": "step", "min": 2,  "max": 2,  "text": "2: Inclinometer OOR / Disc.",  "color": "#dc2626"},
        {"type": "step", "min": 3,  "max": 3,  "text": "3: Row Not Moving / Incl.",       "color": "#dc2626"},
        {"type": "step", "min": 4,  "max": 4,  "text": "4: East Hard Limit (-60°)",    "color": "#dc2626"},
        {"type": "step", "min": 5,  "max": 5,  "text": "5: West Hard Limit (+60°)",    "color": "#dc2626"},
        {"type": "step", "min": 6,  "max": 6,  "text": "6: Plant Comm Loss (HB)",      "color": "#dc2626"},
        {"type": "step", "min": 7,  "max": 7,  "text": "7: Wind Sensor Fault -> Stow", "color": "#d97706"},
        {"type": "step", "min": 8,  "max": 8,  "text": "8: High Wind Stow",            "color": "#d97706"},
        {"type": "step", "min": 9,  "max": 9,  "text": "9: SCADA Comm Warning",        "color": "#ca8a04"},
        {"type": "step", "min": 10, "max": 10, "text": "10: Operator Cmd Rejected",    "color": "#475569"},
    ]

    # -----------------------------------------------------------------------
    # 6. View 1: Main Overview (ISA-101 High-Performance HMI, 1280 x 720)
    # -----------------------------------------------------------------------
    v1_svg = f"""<svg width="1280" height="720" xmlns="http://www.w3.org/2000/svg" style="background:#f1f5f9">
  <!-- Top Header Banner -->
  <rect x="0" y="0" width="1280" height="64" fill="#1e293b"/>
  <text x="24" y="30" fill="#f8fafc" font-family="Segoe UI,Arial" font-size="20" font-weight="700">SOLAR TRACKER SiL — HYPOTHETICAL +10° SITE, AREQUIPA CLIMATE</text>
  <text x="24" y="50" fill="#94a3b8" font-family="Segoe UI,Arial" font-size="12">1P Single-Axis Tracker · OpenPLC Runtime v4 (Modbus TCP) · ISA-101 High-Performance HMI</text>

  <!-- State Card -->
  <rect x="24" y="84" width="420" height="110" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="42" y="108" fill="#64748b" font-family="Segoe UI,Arial" font-size="12" font-weight="700">OPERATING STATE</text>
  {_svg_texts("v1_state", 234, 152, state_ranges, 26, "middle")}
  <text x="42" y="182" fill="#64748b" font-family="Segoe UI,Arial" font-size="12">Sim Time [min]:</text>
  {_svg_value("v1_sim_time", 155, 182, "0.0", 13, "#334155", "start")}
  <text x="240" y="182" fill="#64748b" font-family="Segoe UI,Arial" font-size="12">Wind Dwell Rem [s]:</text>
  {_svg_value("v1_dwell", 375, 182, "0", 13, "#334155", "start")}

  <!-- Tracker Geometry Schematic Card (shows +10 deg slope & live actual vs target angle) -->
  <rect x="24" y="210" width="600" height="340" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="42" y="236" fill="#64748b" font-family="Segoe UI,Arial" font-size="12" font-weight="700">TRACKER CROSS-SECTION (+10° WEST-DOWN SLOPE · EAST &lt; 0° &lt; WEST)</text>
  <!-- Sloped terrain polygon -->
  <polygon points="50,435 600,532 600,542 50,542" fill="#e2e8f0"/>
  <line x1="50" y1="435" x2="600" y2="532" stroke="#64748b" stroke-width="2.5"/>
  <!-- 3 Posts (East, Center, West) -->
  <line x1="145" y1="452" x2="145" y2="365" stroke="#475569" stroke-width="4"/>
  <line x1="325" y1="484" x2="325" y2="395" stroke="#1e293b" stroke-width="5"/>
  <line x1="505" y1="515" x2="505" y2="425" stroke="#475569" stroke-width="4"/>
  <!-- Neighbor rows (reference visual) -->
  <g id="v1_row_e" type="svg-ext-shapes-line"><line x1="95" y1="365" x2="195" y2="365" stroke="#94a3b8" stroke-width="6" stroke-linecap="round"/></g>
  <g id="v1_row_w" type="svg-ext-shapes-line"><line x1="455" y1="425" x2="555" y2="425" stroke="#94a3b8" stroke-width="6" stroke-linecap="round"/></g>
  <!-- Center primary tracker row + pivot (blue = actual angle, dashed red = target) -->
  <g id="v1_row" type="svg-ext-shapes-line"><line x1="255" y1="395" x2="395" y2="395" stroke="#1d4ed8" stroke-width="9" stroke-linecap="round"/></g>
  <g id="v1_row_tgt" type="svg-ext-shapes-line"><line x1="245" y1="395" x2="405" y2="395" stroke="#dc2626" stroke-width="1.5" stroke-dasharray="6 4"/></g>
  <circle cx="325" cy="395" r="7" fill="#0f172a"/>
  <text x="64" y="528" fill="#64748b" font-family="Segoe UI,Arial" font-size="11">EAST (-55°)</text>
  <text x="150" y="528" fill="#64748b" font-family="Segoe UI,Arial" font-size="11">blue: actual · dashed: target</text>
  <text x="530" y="504" fill="#64748b" font-family="Segoe UI,Arial" font-size="11">WEST (+55°)</text>
  <!-- Live Angle KPI boxes inside schematic card -->
  <rect x="44" y="254" width="175" height="72" rx="6" fill="#f8fafc" stroke="#cbd5e1"/>
  <text x="131" y="274" fill="#64748b" font-family="Segoe UI,Arial" font-size="11" font-weight="700" text-anchor="middle">ACTUAL ANGLE [°]</text>
  {_svg_value("v1_incl", 131, 310, "0.00", 26, "#1d4ed8")}

  <rect x="236" y="254" width="175" height="72" rx="6" fill="#f8fafc" stroke="#cbd5e1"/>
  <text x="323" y="274" fill="#64748b" font-family="Segoe UI,Arial" font-size="11" font-weight="700" text-anchor="middle">TARGET ANGLE [°]</text>
  {_svg_value("v1_target", 323, 310, "0.00", 26, "#0f172a")}

  <rect x="428" y="254" width="175" height="72" rx="6" fill="#f8fafc" stroke="#cbd5e1"/>
  <text x="515" y="274" fill="#64748b" font-family="Segoe UI,Arial" font-size="11" font-weight="700" text-anchor="middle">TRACKING ERROR [°]</text>
  {_svg_value("v1_err", 515, 310, "0.00", 26, "#334155")}

  <!-- Right Column: Process Telemetry Cards -->
  <rect x="464" y="84" width="190" height="110" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="559" y="108" fill="#64748b" font-family="Segoe UI,Arial" font-size="12" font-weight="700" text-anchor="middle">WIND SPEED [m/s]</text>
  {_svg_value("v1_wind", 559, 154, "0.0", 30, "#0f172a")}
  <text x="559" y="182" fill="#64748b" font-family="Segoe UI,Arial" font-size="11" text-anchor="middle">Stow ≥ 14.0 · Gust ≥ 18.0</text>

  <rect x="674" y="84" width="190" height="110" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="769" y="108" fill="#64748b" font-family="Segoe UI,Arial" font-size="12" font-weight="700" text-anchor="middle">MOTOR CURRENT [A]</text>
  {_svg_value("v1_curr", 769, 154, "0.00", 30, "#0f172a")}
  <text x="769" y="182" fill="#64748b" font-family="Segoe UI,Arial" font-size="11" text-anchor="middle">Nom 8.5 A · Trip 12.75 A</text>

  <rect x="884" y="84" width="180" height="110" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="974" y="108" fill="#64748b" font-family="Segoe UI,Arial" font-size="12" font-weight="700" text-anchor="middle">DRIVE CMD [%]</text>
  {_svg_value("v1_mcmd", 974, 154, "0.0", 28, "#0f172a")}
  <text x="974" y="182" fill="#64748b" font-family="Segoe UI,Arial" font-size="11" text-anchor="middle">Daily Starts:</text>
  {_svg_value("v1_starts", 1030, 182, "0", 12, "#334155", "start")}

  <rect x="1084" y="84" width="172" height="110" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="1170" y="108" fill="#64748b" font-family="Segoe UI,Arial" font-size="12" font-weight="700" text-anchor="middle">HEARTBEATS</text>
  <text x="1100" y="142" fill="#64748b" font-family="Segoe UI,Arial" font-size="12">PLC:</text>
  {_svg_value("v1_plc_hb", 1150, 142, "0", 14, "#334155", "start")}
  <text x="1100" y="172" fill="#64748b" font-family="Segoe UI,Arial" font-size="12">Plant:</text>
  {_svg_value("v1_plt_hb", 1150, 172, "0", 14, "#334155", "start")}

  <!-- Active Alarms & Diagnostics Card -->
  <rect x="644" y="210" width="612" height="160" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="664" y="236" fill="#64748b" font-family="Segoe UI,Arial" font-size="12" font-weight="700">DIAGNOSTICS &amp; ACTIVE ALARMS</text>
  <text x="664" y="272" fill="#64748b" font-family="Segoe UI,Arial" font-size="13">Active Alarm Mask:</text>
  {_svg_value("v1_alm_mask", 820, 272, "0", 16, "#0f172a", "start")}
  <text x="920" y="272" fill="#64748b" font-family="Segoe UI,Arial" font-size="13">Latched Faults:</text>
  {_svg_value("v1_latched", 1045, 272, "0", 16, "#dc2626", "start")}
  <text x="664" y="308" fill="#64748b" font-family="Segoe UI,Arial" font-size="13">Last Event Cause:</text>
  {_svg_texts("v1_last_fault", 805, 308, fault_code_ranges, 15, "start")}
  <text x="664" y="344" fill="#64748b" font-family="Segoe UI,Arial" font-size="13">Last Cmd Status:</text>
  {_svg_texts("v1_cmd_rej", 805, 344, reject_ranges, 15, "start")}

  <!-- Quick Operator Controls Card -->
  <rect x="644" y="390" width="612" height="160" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="664" y="416" fill="#64748b" font-family="Segoe UI,Arial" font-size="12" font-weight="700">QUICK OPERATOR COMMANDS (VALIDATED BY PLC)</text>
  {_svg_button("v1_btn_auto",  664, 434, 130, 44, "SET AUTO",       "#334155")}
  {_svg_button("v1_btn_man",   810, 434, 130, 44, "SET MANUAL",     "#475569")}
  {_svg_button("v1_btn_wstow", 956, 434, 138, 44, "WIND STOW ON",   "#b45309")}
  {_svg_button("v1_btn_wclr",  1110, 434, 128, 44, "WIND STOW OFF", "#475569")}
  {_svg_button("v1_btn_rst",   664, 492, 180, 42, "RESET FAULTS",   "#b91c1c")}
  {_svg_button("v1_btn_ack",   860, 492, 180, 42, "ACK PLC ALARMS", "#334155")}

  <!-- Mini Real-Time Angle Trend Strip -->
  <rect x="24" y="566" width="1232" height="138" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="42" y="586" fill="#64748b" font-family="Segoe UI,Arial" font-size="11" font-weight="700">LIVE ANGLE TREND (REAL vs TARGET)</text>
  {_svg_chart("v1_mini_chart", 36, 594, 1208, 102)}
</svg>"""

    mini_chart_options = {
        "fontFamily": "Roboto-Regular", "titleHeight": 0, "axisLabelFontSize": 11, "labelsDivWidth": 0,
        "legendMode": "never", "legendFontSize": 11, "axisLineColor": "rgba(0,0,0,1)",
        "axisLabelColor": "rgba(0,0,0,1)", "colorBackground": "rgba(255,255,255,0)",
        "legendBackground": "rgba(255,255,255,0)", "gridLineColor": "#e2e8f0", "decimalsPrecision": 2,
        "realtime": 10, "dateFormat": "MM_DD_YYYY", "timeFormat": "hh_mm_ss_AA", "axisLabelX": " ", "series": [],
        "panel": {"height": 185, "width": 1200},  # FUXA reserves space for title and legend even when hidden
    }
    v1_items = {
        "v1_row":        _rotate_item("v1_row",     "t_plc_incl_filt"),
        "v1_row_e":      _rotate_item("v1_row_e",   "t_plc_incl_filt"),
        "v1_row_w":      _rotate_item("v1_row_w",   "t_plc_incl_filt"),
        "v1_row_tgt":    _rotate_item("v1_row_tgt", "t_plc_target"),
        **_text_items("v1_state", "plc_state", "t_plc_state", state_ranges),
        "v1_sim_time":   _val_item("v1_sim_time",   "plant_sim_time_min",  "t_plant_sim_time"),
        "v1_dwell":      _val_item("v1_dwell",      "plc_wind_dwell_rem",  "t_plc_wind_dwell_rem"),
        "v1_incl":       _val_item("v1_incl",       "plc_incl_filt_deg",   "t_plc_incl_filt"),
        "v1_target":     _val_item("v1_target",     "plc_target_deg",      "t_plc_target"),
        "v1_err":        _val_item("v1_err",        "plc_error_deg",       "t_plc_error"),
        "v1_wind":       _val_item("v1_wind",       "plant_wind_ms",       "t_plant_wind"),
        "v1_curr":       _val_item("v1_curr",       "plant_curr_a",        "t_plant_curr"),
        "v1_mcmd":       _val_item("v1_mcmd",       "plc_motor_cmd_pct",   "t_plc_motor_cmd"),
        "v1_starts":     _val_item("v1_starts",     "plc_motor_starts",    "t_plc_motor_starts"),
        "v1_plc_hb":     _val_item("v1_plc_hb",     "plc_heartbeat",       "t_plc_heartbeat"),
        "v1_plt_hb":     _val_item("v1_plt_hb",     "plant_heartbeat",     "t_plant_hb"),
        "v1_alm_mask":   _val_item("v1_alm_mask",   "plc_active_alarms",   "t_plc_active_alarms"),
        "v1_latched":    _val_item("v1_latched",    "plc_latched_faults",  "t_plc_latched_faults"),
        **_text_items("v1_last_fault", "plc_last_fault_code", "t_plc_last_fault", fault_code_ranges),
        **_text_items("v1_cmd_rej", "plc_cmd_reject_code", "t_plc_cmd_reject", reject_ranges),
        "v1_btn_auto":   _btn_script_item("v1_btn_auto",  "SET AUTO",       "scr_send_cmd", 1),
        "v1_btn_man":    _btn_script_item("v1_btn_man",   "SET MANUAL",     "scr_send_cmd", 2),
        "v1_btn_wstow":  _btn_script_item("v1_btn_wstow", "WIND STOW ON",   "scr_send_cmd", 5),
        "v1_btn_wclr":   _btn_script_item("v1_btn_wclr",  "WIND STOW OFF",  "scr_send_cmd", 6),
        "v1_btn_rst":    _btn_script_item("v1_btn_rst",   "RESET FAULTS",   "scr_send_cmd", 7),
        "v1_btn_ack":    _btn_script_item("v1_btn_ack",   "ACK PLC ALARMS", "scr_send_cmd", 8),
        "v1_mini_chart": {"id": "v1_mini_chart", "type": "svg-ext-html_chart", "name": "Live Angle", "property": {"id": "chart_tracking", "type": "realtime1", "options": mini_chart_options}, "label": "HtmlChart"},
    }

    # -----------------------------------------------------------------------
    # 7. View 2: Operation & Configuration (E4.3 & E4.1 Detail/Config)
    # -----------------------------------------------------------------------
    v2_svg = f"""<svg width="1280" height="720" xmlns="http://www.w3.org/2000/svg" style="background:#f1f5f9">
  <rect x="0" y="0" width="1280" height="64" fill="#1e293b"/>
  <text x="24" y="38" fill="#f8fafc" font-family="Segoe UI,Arial" font-size="20" font-weight="700">OPERATION &amp; CONFIGURATION — PLC-VALIDATED COMMANDS</text>

  <!-- Manual Control Card -->
  <rect x="24" y="88" width="600" height="330" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="44" y="116" fill="#64748b" font-family="Segoe UI,Arial" font-size="13" font-weight="700">MANUAL POSITIONING (VALIDATED IN PLC: ±55.0°)</text>
  <text x="44" y="152" fill="#334155" font-family="Segoe UI,Arial" font-size="13">Current State:</text>
  {_svg_texts("v2_state", 180, 152, state_ranges, 16, "start")}
  <text x="44" y="186" fill="#334155" font-family="Segoe UI,Arial" font-size="13">Actual / Target [°]:</text>
  {_svg_value("v2_incl", 205, 186, "0.00", 16, "#1d4ed8", "start")}
  <text x="275" y="186" fill="#64748b" font-family="Segoe UI,Arial" font-size="14">/</text>
  {_svg_value("v2_target", 295, 186, "0.00", 16, "#0f172a", "start")}

  <text x="44" y="232" fill="#334155" font-family="Segoe UI,Arial" font-size="13" font-weight="600">Manual Setpoint [deg] (-55.0 to +55.0):</text>
  {_svg_input("v2_in_sp", 44, 244, 180, 38)}
  {_svg_button("v2_btn_goto", 240, 244, 175, 38, "SEND MANUAL GOTO", "#1d4ed8")}
  {_svg_button("v2_btn_stop", 430, 244, 165, 38, "MANUAL STOP",      "#dc2626")}

  {_svg_button("v2_btn_auto",  44, 304, 170, 42, "SET AUTO",       "#334155")}
  {_svg_button("v2_btn_man",   230, 304, 170, 42, "SET MANUAL",    "#475569")}
  {_svg_button("v2_btn_wstow", 416, 304, 180, 42, "WIND STOW ON",  "#b45309")}

  <text x="44" y="382" fill="#64748b" font-family="Segoe UI,Arial" font-size="13">PLC Command Feedback:</text>
  {_svg_texts("v2_rej", 220, 382, reject_ranges, 15, "start")}

  <!-- Configuration Parameters Card -->
  <rect x="654" y="88" width="602" height="330" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="674" y="116" fill="#64748b" font-family="Segoe UI,Arial" font-size="13" font-weight="700">PLC PROTECTION &amp; CONTROL PARAMETERS</text>

  <text x="674" y="156" fill="#334155" font-family="Segoe UI,Arial" font-size="13">Stow Angle [deg] (default 0.0):</text>
  {_svg_input("v2_cfg_stow", 980, 134, 130, 34)}

  <text x="674" y="200" fill="#334155" font-family="Segoe UI,Arial" font-size="13">Control Deadband [deg] (1.03 to 1.10):</text>
  {_svg_input("v2_cfg_db", 980, 178, 130, 34)}

  <text x="674" y="244" fill="#334155" font-family="Segoe UI,Arial" font-size="13">Wind Stow Entry [m/s] (8 to 14):</text>
  {_svg_input("v2_cfg_we", 980, 222, 130, 34)}

  <text x="674" y="288" fill="#334155" font-family="Segoe UI,Arial" font-size="13">Wind Stow Exit [m/s] (5 to 11):</text>
  {_svg_input("v2_cfg_wx", 980, 266, 130, 34)}

  <text x="674" y="332" fill="#334155" font-family="Segoe UI,Arial" font-size="13">Wind Instant Gust [m/s] (up to 18):</text>
  {_svg_input("v2_cfg_wg", 980, 310, 130, 34)}

  <text x="674" y="376" fill="#334155" font-family="Segoe UI,Arial" font-size="13">Wind Exit Dwell [s] (600 to 1800):</text>
  {_svg_input("v2_cfg_wd", 980, 354, 130, 34)}

  <text x="674" y="406" fill="#64748b" font-family="Segoe UI,Arial" font-size="12">Settings (can only be stricter than the defaults):</text>
  {_svg_texts("v2_cfgst", 960, 406, cfg_ranges, 12, "start")}

  <!-- Safety & Fault Recovery Card -->
  <rect x="24" y="440" width="1232" height="140" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <text x="44" y="468" fill="#64748b" font-family="Segoe UI,Arial" font-size="13" font-weight="700">SAFETY RECOVERY &amp; ALARM ACKNOWLEDGEMENT</text>
  {_svg_button("v2_btn_rst",  44, 492, 220, 44, "RESET LATCHED FAULTS", "#b91c1c")}
  {_svg_button("v2_btn_ack",  284, 492, 220, 44, "ACK PLC ALARMS",      "#334155")}
  {_svg_button("v2_btn_wclr", 524, 492, 220, 44, "RELEASE MANUAL STOW", "#475569")}
  {_svg_button("v2_btn_esc",  44, 544, 220, 30, "LIMIT ESCAPE (SLOW)",  "#b45309")}
  <text x="284" y="564" fill="#64748b" font-family="Segoe UI,Arial" font-size="12">±60° switch pressed: 1) ACK alarm  2) LIMIT ESCAPE (30 % drive)  3) RESET.</text>
  <text x="774" y="510" fill="#64748b" font-family="Segoe UI,Arial" font-size="13">Last Fault Cause:</text>
  {_svg_texts("v2_last_fault", 900, 510, fault_code_ranges, 15, "start")}
  <text x="774" y="542" fill="#64748b" font-family="Segoe UI,Arial" font-size="13">Last Fault Sim Time [min]:</text>
  {_svg_value("v2_last_fmin", 960, 542, "0.0", 14, "#334155", "start")}
</svg>"""

    v2_items = {
        **_text_items("v2_state", "plc_state", "t_plc_state", state_ranges),
        "v2_incl":       _val_item("v2_incl",       "plc_incl_filt_deg",   "t_plc_incl_filt"),
        "v2_target":     _val_item("v2_target",     "plc_target_deg",      "t_plc_target"),
        **_text_items("v2_rej", "plc_cmd_reject_code", "t_plc_cmd_reject", reject_ranges),
        **_text_items("v2_last_fault", "plc_last_fault_code", "t_plc_last_fault", fault_code_ranges),
        "v2_last_fmin":  _val_item("v2_last_fmin",  "plc_last_fault_min",  "t_plc_last_fault_min"),
        **_text_items("v2_cfgst", "plc_cfg_status", "t_plc_cfg_status", cfg_ranges),
        "v2_in_sp":      _input_item("v2_in_sp",    "scada_manual_sp_deg", "t_scada_manual_sp", -90, 90),
        "v2_cfg_stow":   _input_item("v2_cfg_stow", "cfg_stow_angle_deg",  "t_cfg_stow", -30, 30),
        "v2_cfg_db":     _input_item("v2_cfg_db",   "cfg_deadband_deg",    "t_cfg_deadband", 1.03, 1.1),
        "v2_cfg_we":     _input_item("v2_cfg_we",   "cfg_wind_enter_ms",   "t_cfg_wind_enter", 8, 14),
        "v2_cfg_wx":     _input_item("v2_cfg_wx",   "cfg_wind_exit_ms",    "t_cfg_wind_exit", 5, 11),
        "v2_cfg_wg":     _input_item("v2_cfg_wg",   "cfg_wind_gust_ms",    "t_cfg_wind_gust", 8, 18),
        "v2_cfg_wd":     _input_item("v2_cfg_wd",   "cfg_wind_dwell_s",    "t_cfg_wind_dwell", 600, 1800),
        "v2_btn_goto":   _btn_script_item("v2_btn_goto",  "SEND MANUAL GOTO", "scr_send_cmd", 3),
        "v2_btn_stop":   _btn_script_item("v2_btn_stop",  "MANUAL STOP",      "scr_send_cmd", 4),
        "v2_btn_auto":   _btn_script_item("v2_btn_auto",  "SET AUTO",         "scr_send_cmd", 1),
        "v2_btn_man":    _btn_script_item("v2_btn_man",   "SET MANUAL",       "scr_send_cmd", 2),
        "v2_btn_wstow":  _btn_script_item("v2_btn_wstow", "WIND STOW ON",     "scr_send_cmd", 5),
        "v2_btn_wclr":   _btn_script_item("v2_btn_wclr",  "RELEASE STOW",     "scr_send_cmd", 6),
        "v2_btn_rst":    _btn_script_item("v2_btn_rst",   "RESET FAULTS",     "scr_send_cmd", 7),
        "v2_btn_esc":    _btn_script_item("v2_btn_esc",   "LIMIT ESCAPE",     "scr_send_cmd", 9),
        "v2_btn_ack":    _btn_script_item("v2_btn_ack",   "ACK PLC ALARMS",   "scr_send_cmd", 8),
    }

    # -----------------------------------------------------------------------
    # 8. View 3: Historical & Real-Time Trends (E4.2)
    # -----------------------------------------------------------------------
    v3_svg = f"""<svg width="1280" height="720" xmlns="http://www.w3.org/2000/svg" style="background:#f1f5f9">
  <rect x="0" y="0" width="1280" height="64" fill="#1e293b"/>
  <text x="24" y="38" fill="#f8fafc" font-family="Segoe UI,Arial" font-size="20" font-weight="700">TRENDS &amp; EVENT RECONSTRUCTION (ADJUSTABLE TIME RANGE)</text>
  <text x="24" y="56" fill="#94a3b8" font-family="Segoe UI,Arial" font-size="12">Note: FUXA timestamps use wall-clock time; simulated time-of-day is logged in plant_sim_time_min for accelerated runs.</text>

  <text x="28" y="88" fill="#334155" font-family="Segoe UI,Arial" font-size="13" font-weight="700">1. TRACKING ANGLE vs. ACTIVE TARGET &amp; SOLAR TABLE [deg]</text>
  {_svg_chart("v3_chart_angle", 24, 96, 1232, 290)}

  <text x="28" y="414" fill="#334155" font-family="Segoe UI,Arial" font-size="13" font-weight="700">2. WIND SPEED [m/s], MOTOR CURRENT [A], AND PLC STATE [0..5]</text>
  {_svg_chart("v3_chart_wind", 24, 422, 1232, 282)}
</svg>"""

    v3_items = {
        "v3_chart_angle": {"id": "v3_chart_angle", "type": "svg-ext-html_chart", "name": "Angle Trends",        "property": {"id": "chart_tracking",  "type": "history"}, "label": "HtmlChart"},
        "v3_chart_wind":  {"id": "v3_chart_wind",  "type": "svg-ext-html_chart", "name": "Wind/Current Trends", "property": {"id": "chart_wind_curr", "type": "history"}, "label": "HtmlChart"},
    }

    project = {
        "version": "1.00",
        "name": "Solar_Tracker_SiL",
        "server": {"id": "0", "name": "FUXA Server", "type": "FuxaServer", "property": {}, "polling": 500},
        "devices": {
            "d_openplc": {
                "id": "d_openplc",
                "name": "OpenPLC_v4",
                "enabled": True,
                "type": "ModbusTCP",
                "polling": 200,
                "property": {
                    "address": "openplc:502",
                    "slaveid": 1,
                    "timeout": 2000,
                    "delay": 10,
                    "connectionOption": "TcpPort",
                    "socketReuse": "ReuseSerial",  # turns on FUXA's write lock; without it, writes that overlap are lost
                },
                "tags": tags,
            }
        },
        "alarms": alarms,
        "charts": charts,
        "scripts": scripts,
        "hmi": {
            "layout": {
                "start": "v_overview",
                "navigation": {
                    "mode": "over",
                    "type": "block",
                    "bkcolor": "#1e293b",
                    "fgcolor": "#f8fafc",
                    "items": [
                        {"icon": "dashboard", "text": "Overview",           "view": "v_overview",  "link": ""},
                        {"icon": "tune",      "text": "Operation & Config", "view": "v_operation", "link": ""},
                        {"icon": "timeline",  "text": "Trends",             "view": "v_trends",    "link": ""},
                        {"icon": "notifications", "text": "Alarms",         "view": "",            "link": "[alarms]"},
                    ],
                },
                "header": {
                    "title": "Solar Tracker SCADA",
                    "bkcolor": "#0f172a",
                    "fgcolor": "#f8fafc",
                    "alarms": "fix",
                    "infos": "fix",
                },
            },
            "views": [
                {"id": "v_overview",  "name": "Overview",           "profile": {"width": 1280, "height": 720, "bkcolor": "#f1f5f9"}, "svgcontent": v1_svg, "items": v1_items, "variables": {}},
                {"id": "v_operation", "name": "Operation & Config", "profile": {"width": 1280, "height": 720, "bkcolor": "#f1f5f9"}, "svgcontent": v2_svg, "items": v2_items, "variables": {}},
                {"id": "v_trends",    "name": "Trends",             "profile": {"width": 1280, "height": 720, "bkcolor": "#f1f5f9"}, "svgcontent": v3_svg, "items": v3_items, "variables": {}},
            ],
        },
        "recipes": [],
        "ar": {"enabled": False, "markers": []},
    }
    return project


def main() -> None:
    proj = build_project()
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(proj, indent=2), encoding="utf-8")
    print(f"Wrote FUXA project to {OUT_JSON} ({OUT_JSON.stat().st_size} bytes)")

    r = requests.post(f"{FUXA_URL}/api/project", json=proj, timeout=10)
    print(f"POST {FUXA_URL}/api/project -> HTTP {r.status_code}")
    r.raise_for_status()


if __name__ == "__main__":
    main()
