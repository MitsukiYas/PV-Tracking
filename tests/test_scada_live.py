"""Live FUXA SCADA <-> OpenPLC verification tests (Tasks E4.2 & E4.3)."""

from __future__ import annotations

import json
from pathlib import Path
import sys
import threading
import time
import pandas as pd
import pytest
import requests
from pymodbus.client import ModbusTcpClient

from scada.export_scada_csv import export_daq_csv

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sil_loop import Plc, clean_start

FUXA_URL = "http://127.0.0.1:8081"


def _fuxa_get_tags(ids: list[str]) -> dict[str, float]:
    r = requests.get(f"{FUXA_URL}/api/getTagValue", params={"ids": json.dumps(ids)}, timeout=5)
    r.raise_for_status()
    return {item["id"]: item["value"] for item in r.json()}


def _fuxa_set_tags(tags: list[dict]) -> None:
    r = requests.post(f"{FUXA_URL}/api/setTagValue", json={"tags": tags}, timeout=5)
    r.raise_for_status()


def _fuxa_send_cmd(cmd_code: int, manual_sp_deg: float | None = None) -> dict[str, float]:
    """Send edge-triggered command through FUXA (same sequence logic as FUXA scr_send_cmd)."""
    if manual_sp_deg is not None:
        _fuxa_set_tags([{"id": "t_scada_manual_sp", "value": manual_sp_deg}])
        time.sleep(0.2)
    cur = _fuxa_get_tags(["t_scada_cmd_seq"])
    seq = int(cur.get("t_scada_cmd_seq") or 0)
    next_seq = ((seq + 1) % 29000) + 1
    _fuxa_set_tags([
        {"id": "t_scada_cmd_code", "value": cmd_code},
        {"id": "t_scada_cmd_seq", "value": next_seq},
    ])
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 2.5:
        st = _fuxa_get_tags(["t_plc_cmd_ack_seq", "t_plc_cmd_reject", "t_plc_state", "t_plc_target", "t_plc_motor_cmd"])
        if int(st["t_plc_cmd_ack_seq"] or 0) == next_seq:
            return st
        time.sleep(0.15)
    return _fuxa_get_tags(["t_plc_cmd_ack_seq", "t_plc_cmd_reject", "t_plc_state", "t_plc_target", "t_plc_motor_cmd"])


@pytest.fixture(scope="module")
def plant_sim():
    """Minimal plant heartbeat & healthy sensor feeder so OpenPLC runs in AUTO during SCADA tests."""
    mb = ModbusTcpClient("127.0.0.1", port=502, timeout=2.0)
    assert mb.connect()
    stop = False
    hb = 1
    lock = threading.Lock()
    state = {"incl_cdeg": 153, "wind_dms": 20, "curr_ca": 100}

    def loop():
        nonlocal hb
        while not stop:
            with lock:
                hb = (hb + 1) % 30000
                mb.write_registers(0, [
                    state["incl_cdeg"] & 0xFFFF,
                    state["wind_dms"] & 0xFFFF,
                    state["curr_ca"] & 0xFFFF,
                    0, 7200, 0, 1, hb, 1, 0,
                ])
            time.sleep(0.15)

    # A previous run leaves the row in its 600 s wind wait. Its angle is fixed here, so the PLC would see it blocked
    plc = Plc()
    clean_start(plc, theta_deg=1.43)
    plc.close()
    t = threading.Thread(target=loop, daemon=True)
    t.start()
    time.sleep(1.2)
    # Reset any prior comm-loss fault via FUXA and wait for TRACKING (2)
    _fuxa_send_cmd(6)  # MANUAL_WIND_STOW_OFF
    _fuxa_send_cmd(7)  # FAULT_RESET
    _fuxa_send_cmd(1)  # SET_AUTO
    t_wait = time.perf_counter()
    while time.perf_counter() - t_wait < 4.5:
        st_cur = _fuxa_get_tags(["t_plc_state"])
        if int(st_cur["t_plc_state"] or 0) == 2:
            break
        time.sleep(0.25)
    yield state
    stop = True
    t.join(timeout=1.0)
    mb.close()


def test_e4_scada_heartbeat_and_live_polling(plant_sim):
    """FUXA server script keeps SCADA heartbeat alive in OpenPLC (mode_flags bit 5)."""
    v1 = _fuxa_get_tags(["t_scada_heartbeat", "t_plc_state", "t_plc_mode_flags"])
    time.sleep(2.2)
    v2 = _fuxa_get_tags(["t_scada_heartbeat", "t_plc_state", "t_plc_mode_flags"])
    assert v2["t_scada_heartbeat"] != v1["t_scada_heartbeat"], "FUXA scada_heartbeat_tick not ticking!"
    assert int(v2["t_plc_state"]) == 2, f"Expected TRACKING (2), got {v2}"
    assert (int(v2["t_plc_mode_flags"]) & 32) != 0, "PLC did not report scada_comm_ok (bit 5)!"


def test_e4_operator_commands_and_plc_rejection_via_fuxa(plant_sim):
    """Test AUTO/MANUAL, invalid +70 deg rejection, valid +20 deg setpoint, and WIND STOW via FUXA (E4.3)."""
    # Switch to MANUAL via FUXA
    st = _fuxa_send_cmd(2)
    assert int(st["t_plc_state"]) == 4 and int(st["t_plc_cmd_reject"]) == 0

    # Invalid manual order (+70.0 deg) -> PLC rejects with code 1 (OutOfLimits)
    st_rej = _fuxa_send_cmd(3, manual_sp_deg=70.0)
    assert int(st_rej["t_plc_cmd_reject"]) == 1, f"Expected reject code 1, got {st_rej}"
    assert abs(float(st_rej["t_plc_target"])) <= 55.0

    # Valid manual order (+20.0 deg) -> accepted (divisor=100 scaling works on write!)
    st_ok = _fuxa_send_cmd(3, manual_sp_deg=20.0)
    assert int(st_ok["t_plc_cmd_reject"]) == 0
    assert abs(float(st_ok["t_plc_target"]) - 20.0) < 0.1

    # Manual stop & return to AUTO
    _fuxa_send_cmd(4)
    st_auto = _fuxa_send_cmd(1)
    assert int(st_auto["t_plc_state"]) == 2


def test_e4_alarms_ack_and_csv_export(plant_sim, tmp_path):
    """Trigger High Wind alarm, verify FUXA alarm & acknowledgement, and verify CSV trend/alarm export (E4.2)."""
    # Inject 19 m/s gust -> PLC enters WIND_PROTECTION (bit 7 = 128) -> FUXA raises ALM_08_HIGH_WIND
    plant_sim["wind_dms"] = 190
    plant_sim["incl_cdeg"] = 0
    alarms = []
    t_wait = time.perf_counter()
    while time.perf_counter() - t_wait < 5.0:
        alarms = requests.get(f"{FUXA_URL}/api/alarms", timeout=5).json()
        if any("ALM_08_HIGH_WIND" in a["name"] for a in alarms):
            break
        time.sleep(0.35)
    alm_names = [a["name"] for a in alarms]
    assert any("ALM_08_HIGH_WIND" in n for n in alm_names), f"Expected ALM_08_HIGH_WIND in {alm_names}"

    # Acknowledge alarm via FUXA /api/alarmack
    high_wind = [a for a in alarms if "ALM_08_HIGH_WIND" in a["name"]][0]
    r_ack = requests.post(f"{FUXA_URL}/api/alarmack", json={"params": high_wind["name"]}, timeout=5)
    assert r_ack.status_code == 200

    # Export recorded trends and alarm history to CSV
    daq_csv, alm_csv = export_daq_csv(tmp_path, minutes_back=15)
    assert daq_csv.exists() and alm_csv.exists()
    df_daq = pd.read_csv(daq_csv)
    df_alm = pd.read_csv(alm_csv)
    assert len(df_daq) >= 1, "Expected at least 1 DAQ trend sample exported to CSV"
    assert len(df_alm) >= 1, "Expected at least 1 alarm history row exported to CSV"

    # Restore calm wind cleanly after test
    plant_sim["wind_dms"] = 20
    plant_sim["incl_cdeg"] = 153


def test_e4_hmi_widgets_are_bound_the_way_fuxa_expects():
    """The FUXA client silently ignores widgets that break these rules, and the API tests above cannot see it."""
    from scada.build_fuxa_project import build_project

    project = build_project()
    tags = project["devices"]["d_openplc"]["tags"]
    prefix = {"svg-ext-html_button": "B-HXB_", "svg-ext-html_input": "I-HXI_", "svg-ext-html_chart": "D-HXC_"}
    for view in project["hmi"]["views"]:
        svg = view["svgcontent"]
        for item in view["items"].values():
            assert f'<g id="{item["id"]}"' in svg, f"{item['id']} has no drawing"
            if item["type"] in prefix:
                assert f'id="{prefix[item["type"]]}{item["id"]}"' in svg, f"{item['id']} is not bound"
            for ev in item["property"].get("events", []):
                assert all(isinstance(p["value"], str) for p in ev["actoptions"]["params"]), f"{item['id']}: button would fail"
            for act in item["property"].get("actions", []):
                assert act["variableId"] in tags
