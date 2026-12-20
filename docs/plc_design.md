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

    FAULT --> FAULT : LIMIT_ESCAPE (slow move off a pressed switch)
    FAULT --> START : All critical faults cleared & SCADA FAULT_RESET
```

### Strict Priority Hierarchy
When multiple triggers occur in the same `50 ms` scan:
1. **`FAULT`** (Critical safety: overcurrent/stall, inclinometer OOR/frozen, hard limits `±60°`, plant comm loss) — immediate `plc_motor_cmd_pm := 0`.
2. **`WIND_PROTECTION`** (Structural safety: sustained wind `≥ 14 m/s` `3 s`, gust `≥ 18 m/s`, wind sensor fail-safe, or operator wind-stow order) — overrides `TRACKING`, `NIGHT`, and `MANUAL`.
3. **`START`** (Boot/restart self-check: `2.0 s` healthy sensors, inactive hard limits, active plant heartbeat before enabling motion).
4. **`MANUAL`** (Operator setpoint clamped strictly to `[-55.0°, +55.0°]`).
5. **`TRACKING` / `NIGHT`** (Autonomous solar schedule from E1.4 lookup table).

### Why a fault has priority over wind

In `FAULT` the motor stays off, even in a storm. This is a deliberate choice: each critical fault removes something the PLC needs to move the row safely.

| Critical fault | Why the PLC does not stow |
|---|---|
| Overcurrent / jam | Driving a blocked row overheats the motor and can break the gearbox, and the row would not move anyway. |
| Inclinometer out of range or frozen | The PLC does not know the angle, so it cannot know when it has reached stow or whether it is driving towards the end stop. |
| Limit switch pressed | The position is already outside the normal range. Only the slow, supervised escape below is allowed. |
| Plant communication lost | Wind speed arrives over the same link, so the PLC knows neither the wind nor the angle. |

The worm gear is self-locking, so a stopped row keeps its angle. In the model, a row stopped at 55° moves about 0.5° in reversing wind of 20.83 m/s (`tests/test_plant_parity.py`).

**Remaining risk.** Holding the angle is not the same as being safe. At 55° that wind produces about 7,190 N·m on the row, against 1,140 N·m at 0°. The project does not check the structure for that load. The PLC raises a critical alarm, but somebody has to act on it.

**On a real tracker** this should be reduced with a second position signal (a redundant inclinometer, or a pulse counter on the motor), so that losing one inclinometer raises an alarm and still allows a slow stow. That is not implemented here.

### Leaving a limit switch (`LIMIT_ESCAPE`, command 9)

A pressed switch keeps the fault active, so `FAULT_RESET` is rejected. The escape command is the way out:

1. The operator acknowledges the alarm (command 8). The PLC requires this; it is the confirmation step.
2. The operator sends `LIMIT_ESCAPE` (command 9). The PLC drives away from the switch at 30% (about 0.15°/s). The state stays `FAULT`.
3. The motor stops by itself 2° after the switch releases.
4. The operator sends `FAULT_RESET`, and the PLC goes through `START` as usual.

The command is rejected (code 7) unless the PLC is in `FAULT`, exactly one limit switch is the only active critical fault, the alarm is acknowledged, and the inclinometer reads at least 50° on the same side as the switch. The last condition stops the PLC from moving on a switch that is stuck or miswired at mid-travel.

The escape also stops after 40 s, on `MANUAL_STOP`, on any other critical fault (overcurrent, frozen inclinometer, the opposite switch, loss of the plant), or if the SCADA heartbeat is lost. It is allowed in high wind, because it moves the row towards stow.

`FT-09` tests both sides, the rejections, and the stops on overcurrent, a blocked row, the opposite switch and SCADA loss. `MANUAL_STOP` is tested in `tests/test_plc_live.py`. The 40 s limit is a backstop and has no test of its own, because the frozen-inclinometer check always acts first.

---

## 2. Motor Control & Backlash Strategy (Task E3.3)

* **Input Filtering:** Exponential moving average with `eff_accel`-scaled coefficient (`α = dt_sim / (150 ms + dt_sim)`, giving `α = 0.25` at `1×` and constant `τ = 150 ms` across accelerated SiL pacing) suppresses `0.05°` MEMS noise before computing `err = target - incl_filt`.
* **Industrial Lead-Step Deadband (REQ-02 & REQ-04, upgraded in E5.2):**
  * **Engage threshold:** `|err| >= cfg_deadband_cdeg` (`1.20°` default — strictly greater than `0.40°` backlash + `0.10°` bias + `0.05°` noise).
  * **Release threshold:** In `TRACKING`, the motor drives **`0.75°` ahead of the moving solar target** (`+ ~0.12°` physical soft-stop coast ≈ `0.87°` lead, clamped to `±55°`), advancing `~2.07°` per burst so daily starts remain **`89–97 ≤ 120`** (`REQ-04`) with **`0.61°–0.76°` RMS error** and a maximum of `1.39°–1.53°` (`REQ-02`, see `tests/normal_tests.md`). In `NIGHT`, `WIND_PROTECTION`, and `MANUAL`, the motor stops centered within **`±0.15°`**.
* **Backlash & Direction-Reversal Guard:**
  * Because the inclinometer sits on the torque tube **downstream of the worm gearbox**, closed-loop position feedback naturally drives through the `0.40°` backlash until the actual panel reaches the stop threshold.
  * A `1.0 s` (simulated) reversal pause prevents abrupt gear-tooth hammering if target error flips sign immediately after stopping.
* **Soft-Start / Soft-Stop Ramp:**
  * Normal starts/stops ramp `plc_motor_cmd_pm` by `±(100 × eff_accel)` permille/scan (`0.50 s` invariant physical ramp), eliminating direct-on-line inrush spikes and mechanical shock.
  * Safety stops (`FAULT` or hard limit switch, except during `LIMIT_ESCAPE`) bypass the ramp and cut `plc_motor_cmd_pm := 0` in a single `50 ms` scan (`REQ-10`, `REQ-12`).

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
