"""Closed loop between the Python tracker model and a live PLC, shared by all the live tests.

The model advances by exactly the number of PLC scans that have passed (%MW35 counts them), so both use the
same time. Waiting a fixed time per step does not achieve that: a step took about 55 ms against a 50 ms scan.
"""

from __future__ import annotations

import math
import time

import numpy as np
from pymodbus.client import ModbusTcpClient

SCAN_S = 0.05
DEFAULT_SETTINGS = [0, 105, 140, 110, 180, 600]  # stow, start threshold, wind entry, exit, gust, wait


def _u16(v: int) -> int:
    return int(v) & 0xFFFF


def _i16(v: int) -> int:
    v = int(v) & 0xFFFF
    return v - 65536 if v >= 32768 else v


# Exact mirror of model/tracker_params.m
P = {
    "rho_air": 101325.0 * (1.0 - 2.25577e-5 * 2530.0) ** 5.25588 / (287.05 * 288.15),
    "g": 9.81,
    "W": 2.28,
    "area": 2.28 * (28 * 1.15),
    "m_mod": 28 * 32.0,
    "h_cg": 0.08,
    "e_lat": 0.015,
    "J_load": 28 * 32.0 * (2.28 ** 2 / 12.0 + 0.08 ** 2) + 420.0 * (0.25 ** 2),
    "T_coulomb": 120.0,
    "B_viscous": 800.0,
    "w_tanh": 1e-4,
    "soft_rad": math.radians(55.0),
    "hard_rad": math.radians(60.0),
    "K_stop": 5.0e5,
    "B_stop": 2.0e4,
    "Cm_sin": 0.22,
    "Cm_stow": 0.035,
    "V_nom": 24.0,
    "R_a": 0.45,
    "K_t": 0.098,
    "K_e": 0.098,
    "J_m": 1.8e-4,
    "B_m": 8.0e-5,
    "T_m0": 0.098,
    "I_limit": 16.0,
    "N": 27000.0,
    "eta_fwd": 0.38,
    "half_bl": 0.5 * math.radians(0.40),
    "K_mesh": 1.5e6,
    "B_mesh": 3.5e4,
    "incl_offset": 0.10,
    "incl_noise": 0.05,
    "incl_tau": 0.15,
    "wind_offset": 0.05,
    "wind_noise": 0.15,
    "curr_offset": 0.02,
    "curr_noise": 0.05,
    "dt": 0.005,
}


def _derivatives(y, u_cmd, T_wind, motor_jam):
    """Plain-float version of the model equations (the fast path of step_rk4)."""
    th_r, w_r, th_g, w_m, incl_f = y
    u = max(-1.0, min(1.0, u_cmd))
    energized = abs(u) >= 0.01
    w_g = 0.0 if ((not energized) or motor_jam) else (w_m / P["N"])

    delta = th_g - th_r
    dw = w_g - w_r
    if delta > P["half_bl"]:
        T_mesh = max(0.0, P["K_mesh"] * (delta - P["half_bl"]) + P["B_mesh"] * dw)
    elif delta < -P["half_bl"]:
        T_mesh = min(0.0, P["K_mesh"] * (delta + P["half_bl"]) + P["B_mesh"] * dw)
    else:
        T_mesh = 0.0

    V_arm = u * P["V_nom"]
    if not energized:
        I_m, P_el, dw_m = 0.0, 0.0, -200.0 * w_m
    elif motor_jam:
        I_m = max(-P["I_limit"], min(P["I_limit"], V_arm / P["R_a"]))
        P_el, dw_m = abs(V_arm * I_m), -200.0 * w_m
    else:
        I_m = max(-P["I_limit"], min(P["I_limit"], (V_arm - P["K_e"] * w_m) / P["R_a"]))
        P_el = abs(V_arm * I_m)
        T_em = P["K_t"] * I_m
        if T_mesh * u > 0.0:
            T_refl = T_mesh / (P["N"] * P["eta_fwd"])
        else:
            T_refl = 0.15 * abs(T_mesh) / P["N"] * (1.0 if u > 0 else -1.0)
        T_fm = P["T_m0"] * math.tanh(w_m / 2.0) + P["B_m"] * w_m
        dw_m = (T_em - T_fm - T_refl) / P["J_m"]

    sin_r = math.sin(th_r)
    T_grav = P["m_mod"] * P["g"] * (P["h_cg"] * sin_r + P["e_lat"] * math.cos(th_r))
    Cm = P["Cm_stow"] + (P["Cm_sin"] - P["Cm_stow"]) * min(1.0, abs(sin_r) / math.sin(P["soft_rad"]))
    T_fric = P["T_coulomb"] * math.tanh(w_r / P["w_tanh"]) + P["B_viscous"] * w_r

    if th_r > P["hard_rad"]:
        T_stop = P["K_stop"] * (th_r - P["hard_rad"]) + P["B_stop"] * max(0.0, w_r)
    elif th_r < -P["hard_rad"]:
        T_stop = P["K_stop"] * (th_r + P["hard_rad"]) + P["B_stop"] * min(0.0, w_r)
    else:
        T_stop = 0.0

    dw_r = (T_mesh + Cm * T_wind + T_grav - T_fric - T_stop) / P["J_load"]
    dincl = (math.degrees(th_r) - incl_f) / P["incl_tau"]
    return (w_r, dw_r, w_g, dw_m, dincl), I_m, P_el


def _wind_factor(wind_speed: float, wind_dir: float) -> float:
    return wind_dir * 0.5 * P["rho_air"] * max(0.0, wind_speed) ** 2 * P["area"] * P["W"]


def plant_ode(y, u_cmd, wind_speed, wind_dir, motor_jam=False):
    d, i_m, p_el = _derivatives(tuple(float(v) for v in y), u_cmd, _wind_factor(wind_speed, wind_dir), motor_jam)
    return np.array(d), i_m, p_el


def step_rk4(y, u_cmd, wind_speed, wind_dir, dt_total, motor_jam=False):
    """Advance the model dt_total seconds in 5 ms RK4 steps. Returns state, last motor current, energy [J]."""
    dt = P["dt"]
    tw = _wind_factor(wind_speed, wind_dir)
    y = tuple(float(v) for v in y)
    energy, last_i = 0.0, 0.0
    h, s = 0.5 * dt, dt / 6.0
    for _ in range(max(1, int(round(dt_total / dt)))):
        k1, last_i, p1 = _derivatives(y, u_cmd, tw, motor_jam)
        k2, _, _ = _derivatives(tuple(a + h * b for a, b in zip(y, k1)), u_cmd, tw, motor_jam)
        k3, _, _ = _derivatives(tuple(a + h * b for a, b in zip(y, k2)), u_cmd, tw, motor_jam)
        k4, _, _ = _derivatives(tuple(a + dt * b for a, b in zip(y, k3)), u_cmd, tw, motor_jam)
        y = tuple(a + s * (b + 2.0 * c + 2.0 * d + e) for a, b, c, d, e in zip(y, k1, k2, k3, k4))
        energy += p1 * dt
    return np.array(y), last_i, energy


def at_rest(theta_deg: float) -> np.ndarray:
    th = math.radians(theta_deg)
    return np.array([th, 0.0, th, 0.0, theta_deg])


class Plc:
    """Modbus access to one PLC, by register name."""

    def __init__(self, host: str = "127.0.0.1"):
        self.host = host
        self.mb = ModbusTcpClient(host, port=502, timeout=2.0)
        assert self.mb.connect(), f"OpenPLC not reachable at {host}"

    def reconnect(self, timeout_s: float = 30.0) -> None:
        self.mb.close()
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout_s:
            self.mb = ModbusTcpClient(self.host, port=502, timeout=1.0)
            try:
                if self.mb.connect():
                    self.read()
                    return
            except Exception:
                pass
            self.mb.close()
            time.sleep(0.02)
        raise RuntimeError(f"PLC at {self.host} did not come back")

    def close(self) -> None:
        self.mb.close()

    def read(self) -> dict:
        r = [_i16(x) for x in self.mb.read_holding_registers(20, count=18).registers]
        return {
            "state": r[0], "cmd": r[1] / 1000.0, "target": r[2] / 100.0, "incl_filt": r[3] / 100.0, "err": r[4] / 100.0,
            "starts": r[5], "alarms": r[6], "latched": r[7], "unack": r[8], "cause": r[9], "cause_min": r[10] / 10.0,
            "ack_seq": r[11], "reject": r[12], "dwell_s": r[13], "flags": r[14], "scan": r[15], "table": r[16] / 100.0,
            "cfg_status": r[17],
        }

    def settings(self, stow=0, start=105, enter=140, leave=110, gust=180, wait=600) -> None:
        self.mb.write_registers(14, [_u16(v) for v in (stow, start, enter, leave, gust, wait)])

    def send(self, code: int, setpoint_deg: float | None = None) -> int:
        if setpoint_deg is not None:
            self.mb.write_register(12, _u16(round(setpoint_deg * 100)))
        seq = (_i16(self.mb.read_holding_registers(11, count=1).registers[0]) + 1) % 29000 + 1
        self.mb.write_registers(10, [_u16(code), _u16(seq)])
        return seq


class Loop:
    """Tracker model in closed loop with a PLC. One step() = one PLC scan.

    accel: simulated seconds per real second (the PLC scales its physical timers with it).
    Set jam, wind, wind_dir, limits, or the *_reading fields (what the PLC is told) to inject faults.
    """

    def __init__(self, plc: Plc, theta_deg: float = 0.0, t_min: float = 720.0, day: int = 0, slope: int = 1, seed: int = 42):
        self.plc, self.y = plc, at_rest(theta_deg)
        self.t_min, self.day, self.slope = t_min, day, slope
        self.rng = np.random.default_rng(seed)
        self.accel = 1
        self.wind, self.wind_dir, self.jam = 2.0, 1.0, False
        self.incl_reading = self.wind_reading = self.current_reading = self.limits = None
        self.clock_runs = False
        self.choose_accel = None     # function(rx) -> accel for the next scan
        self.current = self.energy_J = self.t = 0.0
        self.extra_scans = 0
        self.heartbeat = 1
        self.on = True               # False: stop the plant heartbeat
        plc.mb.write_registers(40, [0])  # free-running clock, also after a Simulink run
        self.rx = plc.read()
        self.u = 0.0

    @property
    def theta(self) -> float:
        return math.degrees(self.y[0])

    def _advance(self, dt: float) -> None:
        self.y, self.current, e = step_rk4(self.y, self.u, self.wind, self.wind_dir, dt, self.jam)
        self.energy_J += e

    def _limit_bits(self) -> int:
        if self.limits is not None:
            return self.limits
        return 1 if self.theta <= -60.0 else (2 if self.theta >= 60.0 else 0)

    def step(self, move: bool = True) -> dict:
        n = self.rng.standard_normal(3)
        incl = self.y[4] + P["incl_offset"] + P["incl_noise"] * n[0] if self.incl_reading is None else self.incl_reading
        wind = max(0.0, self.wind + P["wind_offset"] + P["wind_noise"] * n[1]) if self.wind_reading is None else self.wind_reading
        curr = max(0.0, abs(self.current) + P["curr_offset"] + P["curr_noise"] * n[2]) if self.current_reading is None else self.current_reading
        if self.on:
            self.heartbeat = self.heartbeat % 29000 + 1
        scan0 = self.rx["scan"]
        clock_ds = int(self.t_min * 600.0 + 1e-6)  # 0.1 s
        self.plc.mb.write_registers(0, [_u16(round(incl * 100)), _u16(round(wind * 10)), _u16(round(curr * 100)),
                                        self._limit_bits(), clock_ds // 60 % 14400, self.day, self.accel,
                                        self.heartbeat, self.slope, clock_ds % 60])
        while True:
            time.sleep(0.003)
            rx = self.plc.read()
            scans = (rx["scan"] - scan0) % 30000
            if scans:
                break
        self.rx, self.u = rx, rx["cmd"]
        missed = (scans - 1) * SCAN_S * self.accel
        if self.choose_accel is not None:  # speed of the next scan, known only after seeing the command
            self.accel = self.choose_accel(rx)
        dt = missed + SCAN_S * self.accel
        self.extra_scans += scans - 1
        if move:
            self._advance(dt)
        self.t = round(self.t + dt, 6)
        if self.clock_runs:
            self.t_min += dt / 60.0
        return rx

    def run(self, seconds: float, until=None, move: bool = True):
        """Step for a simulated time, or until until(rx) is true. Returns the simulated time used, or None."""
        t0 = self.t
        while self.t - t0 < seconds - 1e-9:
            rx = self.step(move)
            if until is not None and until(rx):
                return self.t - t0
        return None if until is not None else self.t - t0

    def command(self, code: int, setpoint_deg: float | None = None, move: bool = True) -> dict:
        seq = self.plc.send(code, setpoint_deg)
        for _ in range(20):
            rx = self.step(move)
            if rx["ack_seq"] == seq:
                return rx
        raise AssertionError(f"command {code} not processed")


def clean_start(plc: Plc, theta_deg: float | None = None, t_min: float = 720.0, day: int = 0, slope: int = 1, seed: int = 42) -> Loop:
    """Clear faults, waits and orders left by other tests. Ends in NIGHT or TRACKING with the row at theta_deg
    (None: on the target), and with the default settings."""
    plc.settings()
    loop = Loop(plc, 0.0, t_min, day, slope, seed)
    loop.wind_reading = None
    loop.accel = 1

    def park():
        # On the target of this hour. If the motor is on, 1 deg past it: in TRACKING it only stops ahead of the target
        past = math.copysign(1.0, loop.u) if loop.u else 0.0
        loop.y = at_rest(loop.rx["table"] - P["incl_offset"] + past)
        loop.current = 0.0
        loop.step(move=False)

    for _ in range(3):
        park()
    loop.command(6, move=False)
    if loop.rx["dwell_s"] > 0 or loop.rx["state"] == 3:
        loop.accel = 120  # 600 s of calm wind in 5 s
        loop.run(1500.0, until=lambda rx: rx["dwell_s"] == 0 and rx["state"] != 3, move=False)
        loop.accel = 1
    loop.command(8, move=False)
    for _ in range(3):
        if loop.rx["latched"] or loop.rx["state"] == 5:
            loop.command(7, move=False)
    if loop.rx["state"] == 4:
        loop.command(1, move=False)
    for _ in range(80):
        park()
        if loop.rx["state"] in (1, 2) and loop.rx["alarms"] & ~256 == 0:
            break
    assert loop.rx["state"] in (1, 2) and loop.rx["latched"] == 0, f"PLC did not recover: {loop.rx}"
    still = 0
    for _ in range(100):
        park()
        still = still + 1 if loop.u == 0.0 else 0
        if still >= 12:
            break
    assert loop.rx["cmd"] == 0.0, f"motor running after the start: {loop.rx}"
    if theta_deg is not None:
        loop.y = at_rest(theta_deg)
    loop.t = loop.energy_J = 0.0
    loop.extra_scans = 0
    return loop
