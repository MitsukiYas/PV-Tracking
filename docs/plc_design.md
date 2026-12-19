# PLC Architecture — State Machine, Motor Control & Protections (Tasks E3.2 – E3.4)

> **Platform:** OpenPLC Runtime v4 (Docker) · **Language:** IEC 61131-3 Structured Text (`.st`) · **Scan Cycle:** `T#50ms` (`20 Hz`)  
> **Project Path:** `plc/solar_tracker_plc/`

---

## 1. State Machine Diagram (Task E3.2)

```mermaid
stateDiagram-v2
    [*] --> START : Power-up / Restart

    START --> FAULT : Critical fault active
    START --> WIND_PROTECTION : Startup OK & (Wind high OR Wind sensor fault OR Manual stow)
    START --> TRACKING : Startup OK & is_day & Wind OK
    START --> NIGHT : Startup OK & !is_day & Wind OK

    NIGHT --> FAULT : Critical fault
    NIGHT --> WIND_PROTECTION : Wind >= 14 m/s (3s) OR Gust >= 18 m/s OR Wind sensor fault OR Manual stow
    NIGHT --> TRACKING : Sunrise (is_day = TRUE)
    NIGHT --> MANUAL : SCADA SET_MANUAL

    TRACKING --> FAULT : Critical fault
    TRACKING --> WIND_PROTECTION : Wind >= 14 m/s (3s) OR Gust >= 18 m/s OR Wind sensor fault OR Manual stow
    TRACKING --> NIGHT : Sunset (is_day = FALSE)
    TRACKING --> MANUAL : SCADA SET_MANUAL

    MANUAL --> FAULT : Critical fault
    MANUAL --> WIND_PROTECTION : Wind >= 14 m/s (3s) OR Gust >= 18 m/s OR Wind sensor fault OR Manual stow
    MANUAL --> TRACKING : SCADA SET_AUTO & is_day
    MANUAL --> NIGHT : SCADA SET_AUTO & !is_day

    WIND_PROTECTION --> FAULT : Critical fault
    WIND_PROTECTION --> TRACKING : Wind < 11 m/s for 600s & Wind sensor OK & !Manual stow & is_day
    WIND_PROTECTION --> NIGHT : Wind < 11 m/s for 600s & Wind sensor OK & !Manual stow & !is_day

    FAULT --> START : All critical faults cleared & SCADA FAULT_RESET
```

### Strict Priority Hierarchy
When multiple triggers occur in the same `50 ms` scan:
1. **`FAULT`** (Critical safety: overcurrent/stall, inclinometer OOR/frozen, hard limits `±60°`, plant comm loss) — immediate `plc_motor_cmd_pm := 0`.
2. **`WIND_PROTECTION`** (Structural safety: sustained wind `≥ 14 m/s` `3 s`, gust `≥ 18 m/s`, wind sensor fail-safe, or operator wind-stow order) — overrides `TRACKING`, `NIGHT`, and `MANUAL`.
3. **`START`** (Boot/restart self-check: `2.0 s` healthy sensors, inactive hard limits, active plant heartbeat before enabling motion).
4. **`MANUAL`** (Operator setpoint clamped strictly to `[-55.0°, +55.0°]`).
5. **`TRACKING` / `NIGHT`** (Autonomous solar schedule from E1.4 lookup table).

---

## 2. Motor Control & Backlash Strategy (Task E3.3)

* **Input Filtering:** Exponential moving average with `eff_accel`-scaled coefficient (`α = dt_sim / (150 ms + dt_sim)`, giving `α = 0.25` at `1×` and constant `τ = 150 ms` across accelerated SiL pacing) suppresses `0.05°` MEMS noise before computing `err = target - incl_filt`.
* **Industrial Lead-Step Deadband (REQ-02 & REQ-04, upgraded in E5.2):**
  * **Engage threshold:** `|err| >= cfg_deadband_cdeg` (`1.20°` default — strictly greater than `0.40°` backlash + `0.10°` bias + `0.05°` noise).
  * **Release threshold:** In `TRACKING`, the motor drives **`0.75°` ahead of the moving solar target** (`+ ~0.12°` physical soft-stop coast ≈ `0.87°` lead, clamped to `±55°`), advancing `~2.07°` per burst so daily starts remain **`86–91 starts/day ≤ 120`** (`REQ-04`) with **`0.63°–0.68°` RMS error** (`REQ-02`). In `NIGHT`, `WIND_PROTECTION`, and `MANUAL`, the motor stops centered within **`±0.15°`**.
* **Backlash & Direction-Reversal Guard:**
  * Because the inclinometer sits on the torque tube **downstream of the worm gearbox**, closed-loop position feedback naturally drives through the `0.40°` backlash until the actual panel reaches the stop threshold.
  * A `1.0 s` (simulated) reversal pause prevents abrupt gear-tooth hammering if target error flips sign immediately after stopping.
* **Soft-Start / Soft-Stop Ramp:**
  * Normal starts/stops ramp `plc_motor_cmd_pm` by `±(100 × eff_accel)` permille/scan (`0.50 s` invariant physical ramp), eliminating direct-on-line inrush spikes and mechanical shock.
  * Safety stops (`FAULT` or hard limit switch) bypass the ramp and cut `plc_motor_cmd_pm := 0` in a single `50 ms` scan (`REQ-10`, `REQ-12`).

---

## 3. Wall-Clock vs. Simulated-Clock Timers (E3.4 & E5.1)

| Timer Category | Time Base | Examples |
|---|---|---|
| **Communication watchdogs & startup check** | **Wall clock** (`50 ms / scan`, independent of `sim_accel_x`) | Plant HB loss (`3.0 s`), SCADA HB warning (`5.0 s`), startup settle (`2.0 s`), OOR sensor debounce (`0.3–0.5 s`) |
| **Physical & meteorological timers** | **Simulated clock** (`50 ms × sim_accel_x`, `sim_accel_x ∈ [1, 120]`) | Wind entry (`3.0 s`), wind exit dwell (`600 s`), motor overcurrent (`2.0 s`), frozen inclinometer (`5.0 s`), reversal pause (`1.0 s`) |

This separation ensures that accelerating a 24-hour day to `60×` in Phase E5 keeps wind-dwell and fault-detection physics accurate while never causing false Modbus communication watchdogs.

---

## 4. Power-Cut / Restart Behavior & SCADA Independence

* **Power Cut / Container Restart (`REQ-14`):** OpenPLC always boots into `START` with `plc_motor_cmd_pm = 0`, requiring `2.0 s` of valid plant heartbeat, valid inclinometer range, and inactive hard limits before releasing into automatic operation.
* **SCADA Off / Disconnected (`REQ-13b`):** If FUXA is closed or `scada_heartbeat` freezes for `≥ 5.0 s` wall time, the PLC sets bit 8 (`SCADA Comm Loss` warning) and **continues autonomous solar tracking, wind stow, and all fault protections without interruption**.
