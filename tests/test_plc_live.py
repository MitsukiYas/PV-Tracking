"""Live Modbus TCP integration tests for plc/solar_tracker_plc on OpenPLC Runtime v4 (Phase E3).

Requires fv-openplc-runtime running on 127.0.0.1:502 with plc/solar_tracker_plc uploaded.
Tests every state transition (E3.2), deadband/backlash/soft-start motor control (E3.3),
and every protection/alarm/watchdog requirement (E3.4, REQ-01..REQ-15).
"""

from __future__ import annotations

import subprocess
import threading
import time
import pytest
import requests
from pymodbus.client import ModbusTcpClient


def _to_u16(val: int) -> int:
    return int(val) & 0xFFFF


def _to_i16(val: int) -> int:
    v = int(val) & 0xFFFF
    return v - 65536 if v >= 32768 else v


class PLCHarness:
    """Thread-safe Modbus TCP test harness maintaining optional Plant & SCADA heartbeats."""

    def __init__(self, host: str = "127.0.0.1", port: int = 502):
        self.client = ModbusTcpClient(host, port=port, timeout=2.0)
        assert self.client.connect(), f"Cannot connect to OpenPLC Modbus TCP at {host}:{port}"
        self.lock = threading.Lock()
        self.plant_hb_on = True
        self.scada_hb_on = False
        self._plant_hb = 1
        self._scada_hb = 1
        self._cmd_seq = 1
        self._stop = False
        self._thread = threading.Thread(target=self._hb_loop, daemon=True)
        self._thread.start()

    def _hb_loop(self):
        while not self._stop:
            with self.lock:
                if self.plant_hb_on:
                    self._plant_hb = (self._plant_hb + 1) % 30000
                    self.client.write_register(7, self._plant_hb)
                if self.scada_hb_on:
                    self._scada_hb = (self._scada_hb + 1) % 30000
                    self.client.write_register(13, self._scada_hb)
            time.sleep(0.15)

    def write_plant(
        self,
        incl_deg: float = 0.0,
        wind_ms: float = 2.0,
        curr_a: float = 1.0,
        limits: int = 0,
        time_min: float = 720.0,
        day_sel: int = 0,
        accel_x: int = 1,
        slope_mode: int = 1,
    ):
        regs = [
            _to_u16(round(incl_deg * 100)),
            _to_u16(round(wind_ms * 10)),
            _to_u16(round(curr_a * 100)),
            _to_u16(limits),
            _to_u16(round(time_min * 10)),
            _to_u16(day_sel),
            _to_u16(accel_x),
        ]
        with self.lock:
            self.client.write_registers(0, regs)
            self.client.write_register(8, _to_u16(slope_mode))

    def write_cfg(
        self,
        stow_deg: float = 0.0,
        deadband_deg: float = 1.20,
        wind_enter: float = 14.0,
        wind_exit: float = 11.0,
        wind_gust: float = 18.0,
        wind_dwell_s: int = 600,
    ):
        regs = [
            _to_u16(round(stow_deg * 100)),
            _to_u16(round(deadband_deg * 100)),
            _to_u16(round(wind_enter * 10)),
            _to_u16(round(wind_exit * 10)),
            _to_u16(round(wind_gust * 10)),
            _to_u16(wind_dwell_s),
        ]
        with self.lock:
            self.client.write_registers(14, regs)

    def send_cmd(self, code: int, manual_sp_deg: float | None = None) -> dict:
        with self.lock:
            if manual_sp_deg is not None:
                self.client.write_register(12, _to_u16(round(manual_sp_deg * 100)))
            self._cmd_seq = (self._cmd_seq + 1) % 29000 + 1
            seq = self._cmd_seq
            self.client.write_registers(10, [_to_u16(code), _to_u16(seq)])
        # Wait until PLC acknowledges sequence number
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 1.5:
            st = self.read_plc()
            if st["cmd_ack_seq"] == seq:
                return st
            time.sleep(0.05)
        return self.read_plc()

    def read_plc(self) -> dict:
        with self.lock:
            rr = self.client.read_holding_registers(20, count=17)
        assert not rr.isError(), f"Modbus read error: {rr}"
        v = [_to_i16(x) for x in rr.registers]
        return {
            "state": v[0],
            "motor_cmd_pm": v[1],
            "target_deg": v[2] / 100.0,
            "incl_filt_deg": v[3] / 100.0,
            "error_deg": v[4] / 100.0,
            "motor_starts": v[5],
            "active_alarms": v[6],
            "latched_faults": v[7],
            "unack_alarms": v[8],
            "last_fault_code": v[9],
            "last_fault_dmin": v[10],
            "cmd_ack_seq": v[11],
            "cmd_reject_code": v[12],
            "wind_dwell_rem_s": v[13],
            "mode_flags": v[14],
            "heartbeat": v[15],
            "table_target_deg": v[16] / 100.0,
        }

    def wait_state(self, target_state: int, timeout_s: float = 5.0) -> dict:
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout_s:
            st = self.read_plc()
            if st["state"] == target_state:
                return st
            time.sleep(0.1)
        return self.read_plc()

    def recover_to_auto(self, time_min: float = 720.0, incl_deg: float = 0.0, accel_x: int = 1) -> dict:
        self.plant_hb_on = True
        # First flush any residual wind dwell quickly (10 s dwell @ 60x = 0.17 s wall)
        self.write_cfg(wind_dwell_s=10)
        self.write_plant(incl_deg=0.0, wind_ms=2.0, curr_a=1.0, limits=0, time_min=time_min, accel_x=60)
        self.send_cmd(6)  # MANUAL_WIND_STOW_OFF
        time.sleep(0.55)
        self.write_cfg(wind_dwell_s=600)
        self.write_plant(incl_deg=incl_deg, wind_ms=2.0, curr_a=1.0, limits=0, time_min=time_min, accel_x=accel_x)
        time.sleep(0.35)
        self.send_cmd(7)  # FAULT_RESET
        self.send_cmd(8)  # ALARM_ACK
        # Wait through START (2 s wall-clock) into NIGHT or TRACKING
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 4.5:
            st = self.read_plc()
            if st["state"] in (1, 2):
                return st
            if st["state"] == 4:
                self.send_cmd(1)  # SET_AUTO
            elif st["state"] == 5 and st["active_alarms"] == 0:
                self.send_cmd(7)
            time.sleep(0.15)
        return self.read_plc()

    def close(self):
        self._stop = True
        self._thread.join(timeout=1.0)
        self.client.close()


@pytest.fixture(scope="module")
def plc():
    h = PLCHarness()
    # Sync initial cmd_seq past whatever PLC currently has
    st0 = h.read_plc()
    h._cmd_seq = (st0["cmd_ack_seq"] + 10) % 28000
    yield h
    h.recover_to_auto(time_min=720.0, incl_deg=0.0)
    h.close()


def test_01_startup_night_tracking_and_slope_tables(plc: PLCHarness):
    """Verify START -> NIGHT -> TRACKING -> NIGHT and sloped vs flat table lookup."""
    st = plc.recover_to_auto(time_min=120.0, incl_deg=0.0)  # 02:00 AM -> NIGHT
    assert st["state"] == 1, f"Expected NIGHT (1) at 02:00, got {st}"
    assert abs(st["target_deg"] - 0.0) < 0.05

    # Advance to 07:15 (435 min) on Mar 20 (day_sel=0) with slope_mode=1 (+10 deg)
    plc.write_plant(incl_deg=-5.30, wind_ms=2.0, time_min=435.0, day_sel=0, slope_mode=1)
    st = plc.wait_state(2, timeout_s=2.0)
    assert st["state"] == 2, f"Expected TRACKING (2) at 07:15, got {st}"
    assert abs(st["table_target_deg"] - (-5.33)) < 0.25, f"Unexpected sloped 07:15 target: {st['table_target_deg']}"

    # Toggle slope_mode=0 (flat ground) -> 07:15 target jumps to ~-37.1 deg!
    plc.write_plant(incl_deg=-37.1, wind_ms=2.0, time_min=435.0, day_sel=0, slope_mode=0)
    time.sleep(0.25)
    st_flat = plc.read_plc()
    assert abs(st_flat["table_target_deg"] - (-37.1)) < 0.35, f"Unexpected flat 07:15 target: {st_flat['table_target_deg']}"

    # Advance to 20:00 (1200 min) -> NIGHT (1), stow 0.0 deg
    plc.write_plant(incl_deg=0.0, wind_ms=2.0, time_min=1200.0, day_sel=0, slope_mode=1)
    st_night = plc.wait_state(1, timeout_s=2.0)
    assert st_night["state"] == 1
    assert abs(st_night["target_deg"]) < 0.05


def test_02_deadband_soft_start_and_starts_counter(plc: PLCHarness):
    """Verify lead-step deadband (1.20 deg start, 0.75 deg lead stop), soft-start ramp, and start counter."""
    # 07:15 sloped target is ~-5.33 deg
    plc.recover_to_auto(time_min=435.0, incl_deg=-5.33)
    time.sleep(0.5)
    st0 = plc.read_plc()
    assert st0["state"] == 2
    assert st0["motor_cmd_pm"] == 0
    starts_before = st0["motor_starts"]

    # Error = +0.50 deg (< 1.20 deg enter deadband) -> motor MUST stay OFF
    plc.write_plant(incl_deg=st0["target_deg"] - 0.50, time_min=435.0)
    time.sleep(0.5)
    assert plc.read_plc()["motor_cmd_pm"] == 0

    # Error = +2.50 deg (>= 1.20 deg) -> ramps to +1000 pm (West) after optional 1 s reversal pause
    plc.write_plant(incl_deg=st0["target_deg"] - 2.50, time_min=435.0)
    t0 = time.perf_counter()
    st_run = plc.read_plc()
    while time.perf_counter() - t0 < 2.5:
        st_run = plc.read_plc()
        if st_run["motor_cmd_pm"] == 1000:
            break
        time.sleep(0.1)
    assert st_run["motor_cmd_pm"] == 1000, f"Expected +1000 pm Westward, got {st_run}"
    assert st_run["motor_starts"] == starts_before + 1

    # Bring past +0.85 deg lead-step stop threshold (< 1.20 deg enter) -> EMA filter + soft-stop ramp reaches 0
    plc.write_plant(incl_deg=st0["target_deg"] + 0.85, time_min=435.0)
    time.sleep(1.5)
    assert plc.read_plc()["motor_cmd_pm"] == 0


def test_03_manual_mode_and_command_validation(plc: PLCHarness):
    """Verify MANUAL mode, PLC-side +-55 deg limit enforcement, and rejection codes (REQ-15)."""
    plc.recover_to_auto(time_min=720.0, incl_deg=0.0)
    st = plc.send_cmd(2)  # SET_MANUAL
    assert st["state"] == 4 and st["cmd_reject_code"] == 0

    # Invalid out-of-limits order (+70.0 deg) -> MUST be rejected (code 1)
    st_rej = plc.send_cmd(3, manual_sp_deg=70.0)
    assert st_rej["cmd_reject_code"] == 1, f"Expected OutOfLimits (1), got {st_rej}"
    assert abs(st_rej["target_deg"]) <= 55.0

    # Valid manual target (+25.0 deg) -> accepted (code 0), motor drives West (+1000 pm)
    st_ok = plc.send_cmd(3, manual_sp_deg=25.0)
    assert st_ok["cmd_reject_code"] == 0 and abs(st_ok["target_deg"] - 25.0) < 0.05
    time.sleep(0.8)
    assert plc.read_plc()["motor_cmd_pm"] == 1000

    # MANUAL_STOP -> motor stops cleanly
    plc.send_cmd(4)
    time.sleep(0.7)
    assert plc.read_plc()["motor_cmd_pm"] == 0

    # SET_AUTO -> returns to TRACKING
    st_auto = plc.send_cmd(1)
    assert st_auto["state"] == 2


def test_04_wind_protection_override_and_anti_chattering(plc: PLCHarness):
    """Verify wind gust overrides MANUAL, blocks SET_MANUAL, and enforces exit hysteresis + dwell (REQ-07/08)."""
    plc.recover_to_auto(time_min=720.0, incl_deg=1.53, accel_x=60)
    # Use 60 s dwell at 60x acceleration (= 1.0 s wall time) for deterministic fast test
    plc.write_cfg(wind_dwell_s=60)
    plc.send_cmd(2)  # Enter MANUAL
    assert plc.read_plc()["state"] == 4

    # Inject 19.0 m/s gust -> immediate override to WIND_PROTECTION (3), target = 0 deg
    plc.write_plant(incl_deg=0.0, wind_ms=19.0, time_min=720.0, accel_x=60)
    st_w = plc.wait_state(3, timeout_s=1.5)
    assert st_w["state"] == 3
    assert abs(st_w["target_deg"]) < 0.05
    assert (st_w["active_alarms"] & 128) != 0  # bit 7 High Wind

    # Operator trying SET_MANUAL during wind protection -> rejected (code 2: BlockedByWind)
    st_blk = plc.send_cmd(2)
    assert st_blk["cmd_reject_code"] == 2
    assert st_blk["state"] == 3

    # Anti-chattering: oscillate wind between 12.0 and 15.0 m/s (above 11.0 exit) -> MUST stay in WIND_PROTECTION
    for v in [12.5, 14.8, 11.5, 15.0, 12.0]:
        plc.write_plant(incl_deg=0.0, wind_ms=v, time_min=720.0, accel_x=60)
        time.sleep(0.3)
        assert plc.read_plc()["state"] == 3, "Premature exit from WIND_PROTECTION during oscillating wind!"

    # Drop wind to 9.0 m/s (< 11.0 exit) -> exits cleanly after 60 s simulated (1.0 s wall)
    plc.write_plant(incl_deg=0.0, wind_ms=9.0, time_min=720.0, accel_x=60)
    st_exit = plc.wait_state(2, timeout_s=3.0)
    assert st_exit["state"] == 2, f"Did not exit WIND_PROTECTION after dwell: {st_exit}"
    plc.write_cfg(wind_dwell_s=600)


def test_05_critical_faults_and_wind_sensor_failsafe(plc: PLCHarness):
    """Verify overcurrent, incl OOR, incl frozen, hard limit, and wind sensor fail-safe (REQ-10/11/12)."""
    # 5a. Motor Overcurrent (> 12.75 A for 2.0 s sim @ 10x = 0.2 s wall)
    # Use incl_deg=1.53 (on-target @ 12:00) so open-loop harness does not trip frozen inclinometer
    plc.recover_to_auto(time_min=720.0, incl_deg=1.53, accel_x=10)
    plc.write_plant(incl_deg=1.53, wind_ms=2.0, curr_a=16.0, time_min=720.0, accel_x=10)
    st = plc.wait_state(5, timeout_s=1.5)
    assert st["state"] == 5 and st["motor_cmd_pm"] == 0 and (st["latched_faults"] & 1) != 0
    assert st["last_fault_code"] == 1
    # Reset while fault still active -> rejected (code 5: FaultStillActive)
    assert plc.send_cmd(7)["cmd_reject_code"] == 5
    # Clear current & reset -> recovers safely via START
    plc.recover_to_auto(time_min=720.0, incl_deg=1.53, accel_x=10)

    # 5b. Inclinometer Out-of-Range (+99.99 deg)
    plc.write_plant(incl_deg=99.99, wind_ms=2.0, curr_a=1.0, time_min=720.0, accel_x=10)
    st = plc.wait_state(5, timeout_s=1.5)
    assert st["state"] == 5 and (st["latched_faults"] & 2) != 0 and st["last_fault_code"] == 2
    plc.recover_to_auto(time_min=720.0, incl_deg=1.53, accel_x=10)

    # 5c. Inclinometer Frozen while motor commanded (5.0 s sim @ 10x = 0.5 s wall)
    plc.write_plant(incl_deg=-20.0, wind_ms=2.0, curr_a=1.5, time_min=720.0, accel_x=10)
    st = plc.wait_state(5, timeout_s=3.0)
    assert st["state"] == 5 and st["motor_cmd_pm"] == 0 and (st["latched_faults"] & 4) != 0
    assert st["last_fault_code"] == 3
    plc.recover_to_auto(time_min=720.0, incl_deg=1.53, accel_x=10)

    # 5d. Hard Limit Switch West (bit1 = 2) -> immediate FAULT
    plc.write_plant(incl_deg=1.53, wind_ms=2.0, curr_a=1.0, limits=2, time_min=720.0, accel_x=10)
    st = plc.wait_state(5, timeout_s=1.0)
    assert st["state"] == 5 and (st["latched_faults"] & 16) != 0 and st["last_fault_code"] == 5
    plc.recover_to_auto(time_min=720.0, incl_deg=1.53, accel_x=10)

    # 5e. Wind Sensor OOR (99.9 m/s) -> fail-safe WIND_PROTECTION (NOT FAULT, NOT blind tracking!)
    # Use incl_deg=0.0 at stow and accel_x=1 so slow dwell doesn't trigger frozen fault
    plc.write_plant(incl_deg=0.0, wind_ms=99.9, curr_a=1.0, time_min=720.0, accel_x=1)
    st = plc.wait_state(3, timeout_s=1.5)
    assert st["state"] == 3 and (st["active_alarms"] & 64) != 0 and st["last_fault_code"] == 7
    assert (st["active_alarms"] & 128) == 0, "Wind OOR must NOT falsely trigger High Wind alarm!"
    assert abs(st["target_deg"]) < 0.05
    plc.write_plant(incl_deg=1.53, wind_ms=2.0, curr_a=1.0, time_min=720.0, accel_x=1)
    assert plc.wait_state(2, timeout_s=2.0)["state"] == 2


def test_06_comm_loss_scada_autonomy_vs_plant_fault(plc: PLCHarness):
    """Verify SCADA comm loss leaves PLC autonomous & safe (REQ-13b), while Plant loss trips FAULT (REQ-13a)."""
    plc.scada_hb_on = True
    plc.recover_to_auto(time_min=720.0, incl_deg=1.53, accel_x=1)
    time.sleep(0.5)
    assert (plc.read_plc()["mode_flags"] & 32) != 0  # scada_comm_ok

    # If live FUXA container is running, pause it so %MW13 genuinely stops ticking
    fuxa_was_up = False
    try:
        if requests.get("http://127.0.0.1:8081/api/settings", timeout=1.5).status_code == 200:
            fuxa_was_up = True
            subprocess.run(["docker", "stop", "fv-fuxa-scada"], check=True, capture_output=True)
    except Exception:
        fuxa_was_up = False

    try:
        # Kill SCADA heartbeat for 5.5 s -> warning bit 8 set, PLC STAYS in TRACKING & still stows on wind gust!
        plc.scada_hb_on = False
        time.sleep(5.4)
        st = plc.read_plc()
        assert (st["active_alarms"] & 256) != 0, f"Expected SCADA comm warning bit 8, got {st}"
        assert st["state"] == 2, f"PLC should remain autonomous in TRACKING without SCADA, got {st}"

        # Inject wind gust while SCADA is dead -> PLC MUST still protect the tracker!
        plc.write_plant(incl_deg=0.0, wind_ms=19.0, time_min=720.0, accel_x=60)
        plc.write_cfg(wind_dwell_s=20)
        assert plc.wait_state(3, timeout_s=1.5)["state"] == 3
        plc.scada_hb_on = True
        # Keep incl_deg=0.0 while in WIND_PROTECTION dwell (target=0.0) until state exits to TRACKING
        plc.write_plant(incl_deg=0.0, wind_ms=2.0, time_min=720.0, accel_x=10)
        assert plc.wait_state(2, timeout_s=3.5)["state"] == 2
        plc.write_plant(incl_deg=1.53, wind_ms=2.0, time_min=720.0, accel_x=1)
        plc.write_cfg(wind_dwell_s=600)
    finally:
        if fuxa_was_up:
            subprocess.run(["docker", "start", "fv-fuxa-scada"], check=True, capture_output=True)
            t_wait = time.perf_counter()
            while time.perf_counter() - t_wait < 15.0:
                try:
                    if requests.get("http://127.0.0.1:8081/api/settings", timeout=1.5).status_code == 200:
                        break
                except Exception:
                    pass
                time.sleep(0.5)

    # Now kill Plant (Simulink) heartbeat for 3.5 s -> MUST trip FAULT (5), bit 5 (code 6), motor OFF!
    plc.plant_hb_on = False
    st_f = plc.wait_state(5, timeout_s=4.2)
    assert st_f["state"] == 5 and st_f["motor_cmd_pm"] == 0
    assert (st_f["latched_faults"] & 32) != 0 and st_f["last_fault_code"] == 6
    plc.scada_hb_on = False
    plc.recover_to_auto(time_min=720.0, incl_deg=1.53, accel_x=1)


def test_07_limit_escape_needs_ack_and_moves_away(plc: PLCHarness):
    """Verify cmd 9 (REQ-12): rejected without ACK, slow drive away from the switch, MANUAL_STOP stops it."""
    plc.scada_hb_on = True  # the escape stops without a SCADA heartbeat, and FUXA may still be restarting after test_06
    for side, limit_bit, alarm_bit in [(1, 2, 16), (-1, 1, 8)]:
        plc.recover_to_auto(time_min=720.0, incl_deg=1.53)
        assert plc.send_cmd(9)["cmd_reject_code"] == 7, "Escape must be rejected outside FAULT"

        plc.write_plant(incl_deg=side * 60.1, limits=limit_bit)
        st = plc.wait_state(5, timeout_s=1.0)
        assert st["state"] == 5 and (st["active_alarms"] & alarm_bit) and st["motor_cmd_pm"] == 0

        assert plc.send_cmd(7)["cmd_reject_code"] == 5
        assert plc.send_cmd(9)["cmd_reject_code"] == 7, "Escape must be rejected before the alarm is acknowledged"
        assert (plc.send_cmd(8)["unack_alarms"] & alarm_bit) == 0
        time.sleep(0.2)
        assert (plc.read_plc()["unack_alarms"] & alarm_bit) == 0, "ACK must not be undone by another alarm change"

        assert plc.send_cmd(9)["cmd_reject_code"] == 0
        time.sleep(0.4)
        st = plc.read_plc()
        assert st["motor_cmd_pm"] == -side * 300 and (st["mode_flags"] & 128) and st["state"] == 5, f"Escape not moving: {st}"

        assert plc.send_cmd(4)["cmd_reject_code"] == 0
        time.sleep(0.15)
        st = plc.read_plc()
        assert st["motor_cmd_pm"] == 0 and not (st["mode_flags"] & 128)
    plc.recover_to_auto(time_min=720.0, incl_deg=1.53)
    plc.scada_hb_on = False
