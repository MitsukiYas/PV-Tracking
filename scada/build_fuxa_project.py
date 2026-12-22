"""Build and deploy the complete ISA-101 FUXA SCADA project for Project E (Phase E4).

Creates scada/solar_tracker_fuxa.json and deploys it to http://127.0.0.1:8081/api/project:
  - Device OpenPLC_v4 (ModbusTCP -> openplc:502, 200 ms polling) matching docs/variable_map.md
  - DAQ logging enabled on angle, target, wind, current, state, and alarms (REQ-16)
  - 10 named bitmask alarms with priorities & operator acknowledgement (E4.2)
  - Server scripts: 1 s SCADA heartbeat + edge-triggered command sender (no stuck buttons, E4.3)
  - 3 views: Overview (section of the hillside with the live angles), Operation, Trends. Style: docs/DESIGN.md
  - Built-in FUXA Alarms view enabled in header & navigation bar
"""

from __future__ import annotations

import json
import math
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
        "bkcolor": FAULT if level == "highhigh" else (OCHRE if level == "high" else ("#8A5200" if level == "low" else ASH)),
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
        if "bkcolor" in rg:  # the plate is another item: FUXA ignores a text that has more than one element inside
            plate = f"{vid}_plate_{k}"
            items[plate] = items[f"{vid}_{k}"] | {"id": plate, "type": "svg-ext-shapes-rect", "name": plate, "label": "Shapes"}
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


# Colours and rules: docs/DESIGN.md
SILLAR, PAPER, BASALT, ASH, HAIR, GROUND = "#EDEFEA", "#F6F7F3", "#1B2230", "#59616B", "#C9CDC5", "#DDE0D8"
INDIGO, OCHRE, FAULT = "#2F4FB5", "#C77700", "#B3261E"
FONT = "Bahnschrift, 'DIN Alternate', 'Segoe UI', Arial, sans-serif"


def _bar_item(vid: str, tag_id: str, hi: float, normal: str = INDIGO, warn: float | None = None, warn_color: str = OCHRE) -> dict:
    """Bar from 0 to hi. It changes colour from warn upwards."""
    steps = [(0, hi, normal)] if warn is None else [(0, warn, normal), (warn, hi, warn_color)]
    return {"id": vid, "type": "svg-ext-gauge_progress", "name": vid, "label": "HtmlProgress",
            "property": {"events": [], "variableId": tag_id, "variableSrc": "d_openplc",
                         "ranges": [{"type": "range", "min": a, "max": b, "color": c, "stroke": c, "style": [False, False]}
                                    for a, b, c in reversed(steps)]}}


def _text(x: float, y: float, text: str, size: float = 14, color: str = ASH, anchor: str = "start", weight: int = 400) -> str:
    return (f'<text x="{x}" y="{y}" fill="{color}" font-family="{FONT}" font-size="{size}" font-weight="{weight}" '
            f'text-anchor="{anchor}">{text}</text>')


def _rule(x1: float, y1: float, x2: float, y2: float, color: str = HAIR, width: float = 1) -> str:
    return f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" stroke-width="{width}"/>'


def _svg_value(vid: str, x: float, y: float, placeholder: str = "---", size: int = 22, color: str = BASALT, anchor: str = "middle") -> str:
    return (
        f'<g id="{vid}" type="svg-ext-value" fill="{color}" font-size="{size}" '
        f'font-family="{FONT}" font-weight="400" text-anchor="{anchor}">'
        f'<text x="{x}" y="{y}">{placeholder}</text></g>'
    )


def _svg_texts(vid: str, x: float, y: float, ranges: list, size: int = 22, anchor: str = "start", plate: tuple | None = None, band: bool = False) -> str:
    """Stacked labels for _text_items. plate = (x, y, w, h): filled behind the states that define bkcolor.
    band: also a strip across the top of the screen in those states."""
    out = []
    for rg in ranges:
        k, bg = rg["min"], rg.get("bkcolor")
        shapes = ""
        if bg and plate:
            shapes = f'<rect x="{plate[0]}" y="{plate[1]}" width="{plate[2]}" height="{plate[3]}" fill="{bg}"/>'
            if band:
                shapes += f'<rect x="0" y="0" width="1280" height="8" fill="{bg}"/>'
            shapes = f'<g id="{vid}_plate_{k}" type="svg-ext-shapes-rect" style="display:none">{shapes}</g>'
        out.append(
            f'{shapes}<g id="{vid}_{k}" type="svg-ext-value" fill="{rg.get("color", BASALT)}" font-size="{size}" style="display:none" '
            f'font-family="{FONT}" font-weight="400" text-anchor="{anchor}">'
            f'<text x="{x}" y="{y}">{rg["text"].replace("&", "&amp;").replace(">", "&gt;")}</text></g>'
        )
    return "".join(out)


def _svg_button(bid: str, x: int, y: int, w: int, h: int, text: str, kind: str = "plain") -> str:
    bg, fg, edge = {"main": (INDIGO, "#ffffff", INDIGO), "plain": (PAPER, BASALT, "#8C939B"), "wind": (PAPER, "#8A5200", OCHRE),
                    "stop": (PAPER, FAULT, FAULT)}[kind]
    return (
        f'<g id="{bid}" type="svg-ext-html_button">'
        f'<foreignObject x="{x}" y="{y}" width="{w}" height="{h}">'
        f'<div xmlns="http://www.w3.org/1999/xhtml" id="B-HXB_{bid}" style="width:100%;height:100%;display:flex;'
        f'align-items:center;justify-content:center;background:{bg};color:{fg};border-radius:3px;'
        f'font-family:{FONT};font-size:15px;cursor:pointer;border:1.5px solid {edge};box-sizing:border-box;">{text}</div>'
        f'</foreignObject></g>'
    ).replace("'", "&#39;")


def _svg_input(iid: str, x: int, y: int, w: int, h: int) -> str:
    return (
        f'<g id="{iid}" type="svg-ext-html_input">'
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="3" fill="{PAPER}" stroke="#8C939B"/>'  # required by FUXA
        f'<foreignObject x="{x}" y="{y}" width="{w}" height="{h}">'
        f'<input xmlns="http://www.w3.org/1999/xhtml" id="I-HXI_{iid}" type="text" '
        f'style="width:100%;height:100%;padding:4px 10px;font-size:17px;font-family:Bahnschrift,Segoe UI,Arial;border:none;'
        f'border-radius:3px;background:{PAPER};color:{BASALT};box-sizing:border-box;" />'
        f'</foreignObject></g>'
    )


def _svg_chart(cid: str, x: int, y: int, w: int, h: int) -> str:
    return (
        f'<g id="{cid}" type="svg-ext-html_chart">'
        f'<foreignObject x="{x}" y="{y}" width="{w}" height="{h}">'
        f'<div xmlns="http://www.w3.org/1999/xhtml" id="D-HXC_{cid}" style="width:100%;height:100%;background:transparent;"></div>'
        f'</foreignObject></g>'
    )


def _svg_bar(vid: str, x: float, y: float, w: float, hi: float, marks: list) -> str:
    """Horizontal bar with its limits marked. FUXA only draws vertical bars, so it is drawn standing and turned."""
    h = 10
    ticks = "".join(_rule(x + w * v / hi, y - 4, x + w * v / hi, y + h + 4, BASALT, 1.5) + _text(x + w * v / hi, y + h + 18, label, 12, ASH, "middle")
                    for v, label in marks)
    return (f'<g transform="translate({x} {y + h}) rotate(90) translate({-h} {-w})">'
            f'<g id="{vid}" type="svg-ext-gauge_progress">'
            f'<rect id="A-GXP_{vid}" x="0" y="0" width="{h}" height="{w}" fill="{GROUND}" stroke="none"/>'
            f'<rect id="B-GXP_{vid}" x="0" y="{w}" width="{h}" height="0" fill="{INDIGO}" stroke="none"/>'
            f'<text id="H-GXP_{vid}" x="0" y="0" font-size="1" fill="none"></text></g></g>{ticks}')


def _section(cx: float, cy: float, scale: float, x0: float, x1: float, bottom: float, radius: float) -> str:
    """Section across the slope at real proportions, with a protractor over the middle row."""
    tan = math.tan(math.radians(10.0))
    ground = lambda x: cy + 1.5 * scale + (x - cx) * tan
    half, pitch = 1.14 * scale, 5.70 * scale
    out = [f'<polygon points="{x0},{ground(x0):.1f} {x1},{ground(x1):.1f} {x1},{bottom} {x0},{bottom}" fill="{GROUND}"/>']
    x = x0 + 14
    while x < x1:  # hatching under the ground line
        out.append(_rule(round(x, 1), round(ground(x), 1), round(x - 11, 1), round(ground(x) + 13, 1), "#9BA19F", 1))
        x += 13
    out.append(_rule(x0, round(ground(x0), 1), x1, round(ground(x1), 1), BASALT, 1.6))
    at = lambda deg, r: (cx + r * math.sin(math.radians(deg)), cy - r * math.cos(math.radians(deg)))
    (ax, ay), (bx, by) = at(-60, radius), at(60, radius)
    out.append(f'<path d="M{ax:.1f} {ay:.1f} A{radius} {radius} 0 0 1 {bx:.1f} {by:.1f}" fill="none" stroke="{ASH}" stroke-width="1"/>')
    for deg in range(-60, 61, 5):
        (px, py), (qx, qy) = at(deg, radius), at(deg, radius + (12 if deg % 30 == 0 else 7 if deg % 10 == 0 else 4))
        out.append(_rule(round(px, 1), round(py, 1), round(qx, 1), round(qy, 1), ASH, 1))
        if deg % 30 == 0:
            tx, ty = at(deg, radius + 26)
            out.append(_text(round(tx, 1), round(ty + 5, 1), f"{abs(deg)}°", 14, ASH, "middle"))
    for side in (-1, 1):  # software limits
        (px, py), (qx, qy) = at(55 * side, radius - 10), at(55 * side, radius + 16)
        out.append(_rule(round(px, 1), round(py, 1), round(qx, 1), round(qy, 1), BASALT, 2.5))
    # FUXA turns a shape around the centre of its box: the invisible circle puts that centre on the pivot
    turn = lambda r: f'<circle cx="{cx}" cy="{cy}" r="{r}" fill="none" stroke="none"/>'
    out.append(f'<g id="v1_row_tgt" type="svg-ext-shapes-line">{turn(radius)}{_rule(cx - half - 26, cy, cx + half + 26, cy, BASALT, 1.4)}'
               f'<path d="M{cx} {cy - radius + 1} l-7 13 h14 z" fill="none" stroke="{BASALT}" stroke-width="1.6"/></g>')
    out.append(f'<g id="v1_row" type="svg-ext-shapes-line">{turn(radius)}{_rule(cx, cy, cx, cy - radius + 16, INDIGO, 1.4)}'
               f'<path d="M{cx} {cy - radius + 1} l-7 13 h14 z" fill="{INDIGO}"/>'
               f'<rect x="{cx - half:.1f}" y="{cy - 6}" width="{2 * half:.1f}" height="9" fill="{INDIGO}"/></g>')
    for name, k in (("v1_row_e", -1), ("v1_row_w", 1)):
        px, py = cx + k * pitch, cy + k * pitch * tan
        out.append(f'<g id="{name}" type="svg-ext-shapes-line"><rect x="{px - half:.1f}" y="{py - 3.5:.1f}" width="{2 * half:.1f}" height="7" fill="#8FA0D4"/></g>')
    for k in (-1, 0, 1):
        px, py = cx + k * pitch, cy + k * pitch * tan
        out.append(_rule(round(px, 1), round(py, 1), round(px, 1), round(py + 1.5 * scale, 1), BASALT, 4))
        out.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="6" fill="{PAPER}" stroke="{BASALT}" stroke-width="2"/>')
    return "".join(out)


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
    line = lambda tag, name, color: {"id": tag, "name": name, "device": "OpenPLC_v4", "color": color, "yaxis": 1}
    charts = [
        {"id": "chart_tracking", "name": "Row and target angle", "lines": [
            line("t_plc_table_target", "Sun table [deg]", OCHRE), line("t_plc_target", "Target [deg]", BASALT), line("t_plc_incl_filt", "Row [deg]", INDIGO)]},
        {"id": "chart_wind", "name": "Wind speed", "lines": [line("t_plant_wind", "Wind [m/s]", OCHRE)]},
        {"id": "chart_current", "name": "Motor current", "lines": [line("t_plant_curr", "Current [A]", INDIGO)]},
        {"id": "chart_state", "name": "PLC state", "lines": [line("t_plc_state", "State [0..5]", BASALT)]},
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
    # 5. Texts for the codes of the PLC
    # -----------------------------------------------------------------------
    step = lambda k, text, color=BASALT, bg=None: {"type": "step", "min": k, "max": k, "text": text, "color": color} | ({"bkcolor": bg} if bg else {})
    state_ranges = [step(0, "Starting, checking sensors"), step(1, "Night, row at rest"), step(2, "Tracking the sun"),
                    step(3, "Wind protection", BASALT, "#F2B347"), step(4, "Manual"), step(5, "Fault, motor stopped", "#ffffff", FAULT)]
    reject_ranges = [step(0, "Accepted"), step(1, "Rejected: outside ±55°", FAULT), step(2, "Rejected: wind protection is on", FAULT),
                     step(3, "Rejected: there is a fault", FAULT), step(4, "Rejected: switch to manual first", FAULT),
                     step(5, "Rejected: the fault is still there", FAULT), step(6, "Rejected: unknown order", FAULT),
                     step(7, "Rejected: acknowledge the alarm first", FAULT)]
    cfg_ranges = [step(0, "All settings in use")] + [step(k, text, FAULT) for k, text in enumerate((
        "Rest angle out of range: limited to ±30°", "Start error out of range: using 1.05°", "Wind to stow out of range: using 14 m/s",
        "Wind to return out of range: using 11 m/s", "Gust out of range: using 18 m/s", "Wait out of range: using 600 s"), 1)]
    fault_code_ranges = [step(0, "None"), step(1, "Motor overcurrent", FAULT), step(2, "Inclinometer out of range", FAULT),
                         step(3, "Row not moving", FAULT), step(4, "East limit switch", FAULT), step(5, "West limit switch", FAULT),
                         step(6, "Tracker not communicating", FAULT), step(7, "Anemometer fault, row stowed", "#8A5200"),
                         step(8, "High wind, row stowed", "#8A5200"), step(9, "SCADA was disconnected", "#8A5200"), step(10, "Order rejected")]

    # -----------------------------------------------------------------------
    # 6. View 1: overview (1280 x 720)
    # -----------------------------------------------------------------------
    svg = lambda body: f'<svg width="1280" height="720" xmlns="http://www.w3.org/2000/svg" style="background:{SILLAR}">\n{body}\n</svg>'
    rail, end = 940, 1248
    v1_svg = svg(f"""
  {_section(450, 368, 66, 0, 900, 596, 212)}
  {_svg_texts("v1_state", 32, 56, state_ranges, 34, plate=(0, 14, 400, 58), band=True)}
  {_text(32, 94, "Simulated time, minutes of the day", 14)}
  {_svg_value("v1_sim_time", 262, 94, "0.0", 14, BASALT, "start")}
  {_text(200, 352, "East", 15, ASH, "middle")}{_text(748, 348, "West", 15, ASH, "middle")}

  {_text(32, 508, "Row", 15)}{_svg_value("v1_incl", 32, 562, "0.00", 54, INDIGO, "start")}
  {_text(238, 536, "Target", 15)}{_svg_value("v1_target", 238, 568, "0.00", 28, BASALT, "start")}
  {_text(360, 536, "Error", 15)}{_svg_value("v1_err", 360, 568, "0.00", 28, BASALT, "start")}
  {_text(32, 584, "degrees, West side down is positive", 12.5)}

  {_text(rail, 50, "Wind", 16, BASALT)}{_text(end, 50, "m/s", 14, ASH, "end")}
  {_svg_value("v1_wind", end - 36, 50, "0.0", 32, BASALT, "end")}
  {_svg_bar("v1_wind_bar", rail, 66, end - rail, 25, [(11, "return 11"), (14, "14"), (18, "stow 18")])}
  {_rule(rail, 112, end, 112)}
  {_text(rail, 150, "Motor current", 16, BASALT)}{_text(end, 150, "A", 14, ASH, "end")}
  {_svg_value("v1_curr", end - 20, 150, "0.00", 32, BASALT, "end")}
  {_svg_bar("v1_curr_bar", rail, 166, end - rail, 17, [(8.5, "rated 8.5"), (12.75, "trip 12.75")])}
  {_rule(rail, 212, end, 212)}
  {_text(rail, 250, "Motor starts today", 16, BASALT)}
  {_svg_value("v1_starts", end, 250, "0", 32, BASALT, "end")}
  {_svg_bar("v1_starts_bar", rail, 266, end - rail, 150, [(120, "limit 120")])}
  {_rule(rail, 312, end, 312)}
  {_text(rail, 341, "Motor drive, %", 15)}{_svg_value("v1_mcmd", end, 341, "0", 19, BASALT, "end")}
  {_text(rail, 371, "Wait after wind, s", 15)}{_svg_value("v1_dwell", end, 371, "0", 19, BASALT, "end")}
  {_text(rail, 401, "PLC and tracker heartbeats", 15)}
  {_svg_value("v1_plc_hb", end - 62, 401, "0", 15, ASH, "end")}{_svg_value("v1_plt_hb", end, 401, "0", 15, ASH, "end")}
  {_rule(rail, 420, end, 420)}
  {_text(rail, 446, "Last event", 14)}{_svg_texts("v1_last_fault", rail, 471, fault_code_ranges, 19)}
  {_text(rail, 502, "Last order", 14)}{_svg_texts("v1_cmd_rej", rail, 527, reject_ranges, 19)}
  {_text(rail, 562, "Alarm codes: active, latched", 14)}
  {_svg_value("v1_alm_mask", end - 62, 562, "0", 15, BASALT, "end")}{_svg_value("v1_latched", end, 562, "0", 15, BASALT, "end")}

  {_rule(0, 596, 1280, 596, BASALT, 1.6)}
  {_text(32, 621, "Row and target, last minutes", 13)}
  {_svg_chart("v1_mini_chart", 20, 626, 590, 90)}
  {_svg_button("v1_btn_auto",  640, 612, 192, 42, "Automatic", "main")}
  {_svg_button("v1_btn_man",   848, 612, 192, 42, "Manual")}
  {_svg_button("v1_btn_wstow", 1056, 612, 192, 42, "Stow now", "wind")}
  {_svg_button("v1_btn_ack",   640, 664, 192, 42, "Acknowledge alarms")}
  {_svg_button("v1_btn_rst",   848, 664, 192, 42, "Reset faults", "stop")}
  {_svg_button("v1_btn_wclr",  1056, 664, 192, 42, "Release stow", "wind")}
""")

    chart_options = {
        "fontFamily": "Bahnschrift, Segoe UI, Arial", "titleHeight": 0, "axisLabelFontSize": 12, "labelsDivWidth": 0,
        "legendMode": "never", "legendFontSize": 12, "axisLineColor": HAIR, "axisLabelColor": ASH,
        "colorBackground": "rgba(0,0,0,0)", "legendBackground": "rgba(0,0,0,0)", "gridLineColor": "#DFE2DB", "decimalsPrecision": 2,
        "realtime": 10, "dateFormat": "MM_DD_YYYY", "timeFormat": "hh_mm_ss_AA", "axisLabelX": " ", "series": [],
    }
    # FUXA reserves space for title and legend even when hidden
    mini_chart_options = chart_options | {"panel": {"height": 172, "width": 585}}
    chart_item = lambda cid, chart, kind, options: {"id": cid, "type": "svg-ext-html_chart", "name": cid, "label": "HtmlChart",
                                                    "property": {"id": chart, "type": kind, "options": options}}
    button = lambda bid, label, code: _btn_script_item(bid, label, "scr_send_cmd", code)  # FUXA shows this label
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
        "v1_wind_bar":   _bar_item("v1_wind_bar",   "t_plant_wind", 25, "#8C939B", 14),
        "v1_curr":       _val_item("v1_curr",       "plant_curr_a",        "t_plant_curr"),
        "v1_curr_bar":   _bar_item("v1_curr_bar",   "t_plant_curr", 17, INDIGO, 12.75, FAULT),
        "v1_mcmd":       _val_item("v1_mcmd",       "plc_motor_cmd_pct",   "t_plc_motor_cmd"),
        "v1_starts":     _val_item("v1_starts",     "plc_motor_starts",    "t_plc_motor_starts"),
        "v1_starts_bar": _bar_item("v1_starts_bar", "t_plc_motor_starts", 150, INDIGO, 120),
        "v1_plc_hb":     _val_item("v1_plc_hb",     "plc_heartbeat",       "t_plc_heartbeat"),
        "v1_plt_hb":     _val_item("v1_plt_hb",     "plant_heartbeat",     "t_plant_hb"),
        "v1_alm_mask":   _val_item("v1_alm_mask",   "plc_active_alarms",   "t_plc_active_alarms"),
        "v1_latched":    _val_item("v1_latched",    "plc_latched_faults",  "t_plc_latched_faults"),
        **_text_items("v1_last_fault", "plc_last_fault_code", "t_plc_last_fault", fault_code_ranges),
        **_text_items("v1_cmd_rej", "plc_cmd_reject_code", "t_plc_cmd_reject", reject_ranges),
        "v1_btn_auto":   button("v1_btn_auto", "Automatic", 1),
        "v1_btn_man":    button("v1_btn_man", "Manual", 2),
        "v1_btn_wstow":  button("v1_btn_wstow", "Stow now", 5),
        "v1_btn_wclr":   button("v1_btn_wclr", "Release stow", 6),
        "v1_btn_rst":    button("v1_btn_rst", "Reset faults", 7),
        "v1_btn_ack":    button("v1_btn_ack", "Acknowledge alarms", 8),
        "v1_mini_chart": chart_item("v1_mini_chart", "chart_tracking", "realtime1", mini_chart_options),
    }

    # -----------------------------------------------------------------------
    # 7. View 2: operation and settings
    # -----------------------------------------------------------------------
    settings = [  # item, name, unit, allowed, default
        ("v2_cfg_stow", "Rest angle", "°", "−30 to 30", "0"),
        ("v2_cfg_db", "Error that starts the motor", "°", "1.03 to 1.10", "1.05"),
        ("v2_cfg_we", "Wind to stow, for 3 s", "m/s", "8 to 14", "14"),
        ("v2_cfg_wg", "Gust to stow at once", "m/s", "up to 18", "18"),
        ("v2_cfg_wx", "Wind to return", "m/s", "5 to 11", "11"),
        ("v2_cfg_wd", "Calm needed to return", "s", "600 to 1800", "600"),
    ]
    rows = "".join(
        _text(668, 164 + 48 * k, name, 16, BASALT) + _svg_input(iid, 900, 142 + 48 * k, 100, 34) + _text(1010, 164 + 48 * k, unit, 14)
        + _text(1158, 164 + 48 * k, allowed, 15, ASH, "end") + _text(1248, 164 + 48 * k, default, 15, ASH, "end")
        + _rule(668, 184 + 48 * k, 1248, 184 + 48 * k)
        for k, (iid, name, unit, allowed, default) in enumerate(settings))
    number = lambda x, y, n: f'<circle cx="{x}" cy="{y}" r="13" fill="none" stroke="{ASH}"/>' + _text(x, y + 5, n, 15, ASH, "middle")
    v2_svg = svg(f"""
  {_svg_texts("v2_state", 32, 56, state_ranges, 34, plate=(0, 14, 400, 58), band=True)}

  {_text(32, 116, "Move the row by hand", 21, BASALT)}
  {_rule(32, 130, 600, 130, BASALT, 1.4)}
  {number(45, 169, 1)}{_svg_button("v2_btn_man", 76, 148, 200, 42, "Switch to manual")}
  {number(45, 229, 2)}{_text(76, 222, "Type an angle", 16, BASALT)}{_text(76, 241, "−55° to 55°, West is positive", 13)}
  {_svg_input("v2_in_sp", 290, 208, 100, 42)}{_svg_button("v2_btn_goto", 404, 208, 196, 42, "Move the row", "main")}
  {number(45, 289, 3)}{_svg_button("v2_btn_auto", 76, 268, 200, 42, "Back to automatic")}
  {_svg_button("v2_btn_stop", 404, 268, 196, 42, "Stop the motor", "stop")}
  {_text(32, 354, "Row", 14)}{_svg_value("v2_incl", 32, 388, "0.00", 32, INDIGO, "start")}
  {_text(170, 354, "Target", 14)}{_svg_value("v2_target", 170, 388, "0.00", 32, BASALT, "start")}
  {_text(308, 354, "Answer of the PLC to the last order", 14)}{_svg_texts("v2_rej", 308, 386, reject_ranges, 18)}

  {_text(668, 116, "Settings", 21, BASALT)}{_svg_texts("v2_cfgst", 768, 116, cfg_ranges, 15)}
  {_text(1158, 118, "Allowed", 13, ASH, "end")}{_text(1248, 118, "Default", 13, ASH, "end")}
  {_rule(668, 130, 1248, 130, BASALT, 1.4)}
  {rows}
  {_text(668, 448, "The PLC checks every value. The wind limits can only be made stricter.", 13.5)}

  {_text(32, 498, "Recover from a fault", 21, BASALT)}
  {_text(248, 498, "Last cause:", 15)}{_svg_texts("v2_last_fault", 326, 498, fault_code_ranges, 15)}
  {_text(668, 498, "Wind", 21, BASALT)}
  {_rule(32, 512, 600, 512, BASALT, 1.4)}{_rule(668, 512, 1248, 512, BASALT, 1.4)}
  {number(45, 551, 1)}{_svg_button("v2_btn_ack", 76, 530, 200, 42, "Acknowledge alarms")}
  {_text(296, 548, "Time of the last fault, minutes of the day", 13.5)}{_svg_value("v2_last_fmin", 296, 569, "0.0", 16, BASALT, "start")}
  {number(45, 609, 2)}{_svg_button("v2_btn_esc", 76, 588, 200, 42, "Leave the limit switch", "wind")}
  {_text(296, 606, "Only with a 60° switch pressed.", 13.5)}{_text(296, 624, "The row moves away slowly and stops by itself.", 13.5)}
  {number(45, 667, 3)}{_svg_button("v2_btn_rst", 76, 646, 200, 42, "Reset faults", "stop")}
  {_text(296, 672, "After the cause is gone.", 13.5)}
  {_svg_button("v2_btn_wstow", 668, 530, 200, 42, "Stow now", "wind")}
  {_text(888, 556, "The row goes to its rest angle and stays there.", 13.5)}
  {_svg_button("v2_btn_wclr", 668, 588, 200, 42, "Release stow", "wind")}
  {_text(888, 614, "Tracking returns if the wind is low.", 13.5)}
""")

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
        "v2_btn_goto":   button("v2_btn_goto", "Move the row", 3),
        "v2_btn_stop":   button("v2_btn_stop", "Stop the motor", 4),
        "v2_btn_auto":   button("v2_btn_auto", "Back to automatic", 1),
        "v2_btn_man":    button("v2_btn_man", "Switch to manual", 2),
        "v2_btn_wstow":  button("v2_btn_wstow", "Stow now", 5),
        "v2_btn_wclr":   button("v2_btn_wclr", "Release stow", 6),
        "v2_btn_rst":    button("v2_btn_rst", "Reset faults", 7),
        "v2_btn_esc":    button("v2_btn_esc", "Leave the limit switch", 9),
        "v2_btn_ack":    button("v2_btn_ack", "Acknowledge alarms", 8),
    }

    # -----------------------------------------------------------------------
    # 8. View 3: trends, one quantity per chart
    # -----------------------------------------------------------------------
    small = [("v3_chart_wind", "chart_wind", "Wind, m/s"), ("v3_chart_curr", "chart_current", "Motor current, A"),
             ("v3_chart_state", "chart_state", "PLC state: 1 night, 2 tracking, 3 wind, 4 manual, 5 fault")]
    v3_svg = svg(f"""
  {_text(32, 40, "Row, target and sun table, degrees", 21, BASALT)}
  {_text(1248, 40, "The time shown is real time. Drag on a chart to zoom in.", 14, ASH, "end")}
  {_rule(32, 52, 1248, 52, BASALT, 1.4)}
  {_svg_chart("v3_chart_angle", 32, 58, 1216, 352)}
  {"".join(_text(32 + 416 * k, 440, title, 15, BASALT) + _rule(32 + 416 * k, 450, 416 + 416 * k, 450, BASALT, 1.4)
           + _svg_chart(cid, 32 + 416 * k, 456, 384, 256) for k, (cid, _, title) in enumerate(small))}
""")
    v3_items = {"v3_chart_angle": chart_item("v3_chart_angle", "chart_tracking", "history", chart_options | {"legendMode": "always"}),
                **{cid: chart_item(cid, chart, "history", chart_options) for cid, chart, _ in small}}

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
                    "bkcolor": BASALT,
                    "fgcolor": PAPER,
                    "items": [
                        {"icon": "dashboard", "text": "Overview",           "view": "v_overview",  "link": ""},
                        {"icon": "tune",      "text": "Operation", "view": "v_operation", "link": ""},
                        {"icon": "timeline",  "text": "Trends",             "view": "v_trends",    "link": ""},
                        {"icon": "notifications", "text": "Alarms",         "view": "",            "link": "[alarms]"},
                    ],
                },
                "header": {
                    "title": "Solar tracker",
                    "bkcolor": BASALT,
                    "fgcolor": PAPER,
                    "alarms": "fix",
                    "infos": "fix",
                },
            },
            "views": [
                {"id": "v_overview",  "name": "Overview",           "profile": {"width": 1280, "height": 720, "bkcolor": SILLAR}, "svgcontent": v1_svg, "items": v1_items, "variables": {}},
                {"id": "v_operation", "name": "Operation", "profile": {"width": 1280, "height": 720, "bkcolor": SILLAR}, "svgcontent": v2_svg, "items": v2_items, "variables": {}},
                {"id": "v_trends",    "name": "Trends",             "profile": {"width": 1280, "height": 720, "bkcolor": SILLAR}, "svgcontent": v3_svg, "items": v3_items, "variables": {}},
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
