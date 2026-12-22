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
1. **`FAULT`** (Critical safety: overcurrent/stall, row not moving, inclinometer out of range, hard limits `±60°`, plant comm loss) — immediate `plc_motor_cmd_pm := 0`.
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

`FT-09` tests both sides, the rejections, and the stops on overcurrent, a blocked row, the opposite switch and SCADA loss. `MANUAL_STOP` is tested in `tests/test_plc_live.py`. The 40 s limit is a backstop: with the row blocked, the no-movement check stops the escape at 5 s, also with a noisy inclinometer (5 of 5 trials).

---

## 2. Motor Control & Backlash Strategy (Task E3.3)

### Why the row moves in steps and not continuously

The target moves all the time, about `0.25°` per minute around midday. The row does not follow it continuously: it waits until the sun is about `1°` ahead, moves past the target and waits again. In the 24-hour runs each step is about `1.8°`, takes about 4 s and comes every 6.5 to 8.3 minutes around midday. The motor works about 7 minutes per day.

* **Fewer starts.** Each start loads the motor and the gearbox. `REQ-04` allows 120 per day, and the first version, with shorter steps, made more than 300.
* **The mechanism is not that fine.** The gearbox has `0.40°` of backlash and the inclinometer has noise. Corrections of that size would make the motor hunt.
* **The motor has one useful speed.** It turns the row at `0.5°/s`, about 120 times faster than the sun. Following it without stopping would need a motor drive and a gearbox able to work at very low speed.
* **Almost nothing is lost.** Between 09:00 and 15:00 the distance to the target costs `0.005%` of the direct light. The price is paid in the first hours, when a row slightly ahead of its target shades the next one a little ([details](../tests/normal_tests.md#shade-on-the-row-as-it-really-moves)).

The size of the step comes from two limits: longer steps would exceed the tracking error of `REQ-02`, and shorter ones the starts of `REQ-04`. The values are explained below.

### How it works

* **Input Filtering:** Exponential moving average with `eff_accel`-scaled coefficient (`α = dt_sim / (150 ms + dt_sim)`, giving `α = 0.25` at `1×` and constant `τ = 150 ms` across accelerated SiL pacing) suppresses `0.05°` MEMS noise before computing `err = target - incl_filt`.
* **Industrial Lead-Step Deadband (REQ-02 & REQ-04, upgraded in E5.2):**
  * **Start:** in `TRACKING` the motor starts at `1.05°` of error by default. The operator can set `1.03°` to `1.10°`. Below that the motor can pass 120 starts per day (`REQ-04`), and above it an inclinometer error of `0.3°` takes the row more than `1.5°` from the target (`REQ-02`). In the other states it starts at `0.80°`, so the night and wind positions stay within `±1.0°` (`REQ-06`, `REQ-07`).
  * **Stop:** in `TRACKING` the motor stops ahead of the target by 10/21 of the start threshold (`0.50°` at `1.05°`). Sensor lag, filter and ramp add about `0.25°`. In the other states it stops within `±0.15°`.
  * **Wait instead of reversing:** if the row is ahead of a target that is still coming towards it, the PLC waits, up to `1.30°` ahead. It reverses as soon as the target turns back.
  * **Why this rule exists:** between about `-12°` and `-3°` gravity changes side, and the stopped row slides `0.40°` forward across the backlash. It ends up to `1.15°` ahead of the target, beyond the start threshold. Without the rule the motor drove it back, it slid again, and the motor started about 50 times between 11:00 and 12:00 (140 to 162 starts per day, over the limit). The earlier tests kept the row still while the motor was off and did not show it.
  * **Why the lead is proportional:** it used to be fixed at `0.75°`. With a start threshold below about `0.9°`, each stop was already past the next start, and the motor hunted (about 200 starts in 20 minutes).
  * **Why `1.05°` and `0.50°`:** the start threshold is an error *measured* by the inclinometer. The real error adds the sensor error (up to `0.3°`), its noise and, ahead of the target, the slide across the backlash. With the earlier `1.20°` and `0.65°`, a sensor `0.3°` off gave `1.6°` to `1.8°` in an offline copy of the model and this control. The values were chosen with that copy and confirmed with the PLC (`NT-07`).
  * **Seconds of the clock:** `%MW4` moves in steps of 6 s, which is `0.29°` when the target moves at 2.9°/min. `%MW9` adds the seconds, so the target moves without jumps.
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
| **Physical & meteorological timers** | **Simulated clock** (`50 ms × sim_accel_x`, `sim_accel_x ∈ [1, 120]`) | Wind entry (`3.0 s`), wind exit wait (`600 s`), motor overcurrent (`2.0 s`), row not moving (`5.0 s`), frozen anemometer (`600 s`), reversal pause (`1.0 s`) |

With this separation the simulation can run faster without tripping the communication watchdogs. It does **not** make every acceleration valid by itself: the PLC keeps scanning while it waits for data, and each late message was multiplied by the speed.

**Synchronised mode (`%MW40` = 1, simulation only).** The simulated clock advances once per new `plant_heartbeat`, by `50 ms × sim_accel_x`, and a scan without new data advances nothing. `%MW38` returns the last heartbeat processed, so the model knows when to read. The communication watchdog keeps counting real time and stops the motor after `3.0 s` as always. A real tracker leaves `%MW40` at 0. Simulink uses this mode (`NT-04`).

 The 24-hour tests move the motor in real time, other Python tests at 5× or slower, and use higher speeds (20× to 120×) only while the row is stopped or a wait is running.

---

## 4. Fault and wind diagnostics: what they see and what they miss

**Row not moving (bit 2).** With the motor on, the filtered angle must advance `0.25°` in the commanded direction every `5.0 s`. This covers a frozen inclinometer and a blocked row that draws no overcurrent. The earlier check compared raw readings, and the normal sensor noise (`0.05°`) looked like movement, so the fault never came.

**Overcurrent (bit 0).** It only exists while the motor is on. After a jam the motor is off, the current is zero, and the PLC cannot know whether the row is still blocked. `FAULT_RESET` is therefore accepted, and the motor tries again for about 2 s before the next fault (`FT-02`). The operator must check the row before resetting. There is no limit on the number of attempts.

**Anemometer (bit 6).** A reading out of range for `0.5 s`, or exactly the same value above `0.5 m/s` for `600 s` while new data keeps arriving, sends the row to wind protection. When the sensor recovers, the row still waits for `600 s` below the exit threshold.

**Remaining risk:** a sensor stuck near zero looks like calm air, and a sensor that reads low by a constant factor looks normal. In both cases the row would keep tracking in a storm. A real installation needs a second anemometer, or a comparison with the weather station of the plant.

**Settings.** The operator can only make the wind protection stricter: entry `8–14 m/s`, gust up to `18 m/s`, exit `5–11 m/s` and always `3 m/s` below the entry, wait `600–1800 s`. A value outside these ranges is ignored, the default is used, and `plc_cfg_status` (`%MW37`) says which one.

**Cause of the fault (`%MW29`).** The first critical fault is kept until the reset. Rejected commands and less important alarms no longer replace it. If several appear in the same scan, the most critical one is kept.

---

## 5. Restart and SCADA loss

**Restart (`REQ-14`).** The PLC starts in `START` with the motor off. It needs `2.0 s` of tracker heartbeat, a valid inclinometer reading and both limit switches free. `SET_AUTO` does not shorten this check.

**What a restart forgets.** Nothing is stored in permanent memory:

| Lost at a restart | What happens instead |
|---|---|
| Operator wind stow (`WIND_STOW_ON`) | **The row goes back to automatic operation.** Do not use this order to protect people working on the row; cut the power and lock it |
| Latched faults | A fault that is still present is detected again. One that has cleared is forgotten, together with its cause |
| Wind wait in progress | If the wind is at or above the exit threshold, the row starts stowed and waits the full `600 s`. If it is below, it starts tracking at once |
| Settings | Defaults are used until the SCADA writes them again |
| Motor starts of the day, unacknowledged alarms | Start from zero |

`FT-07` checks the restart with healthy sensors, with the inclinometer out of range and in 13 m/s wind.

**SCADA lost (`REQ-13b`).** After `5.0 s` without its heartbeat the PLC raises a warning and keeps tracking and protecting the row.

**SCADA lost in `MANUAL`.** The PLC stays in `MANUAL`: it finishes the move in progress, at most to ±55°, and then waits. Wind and fault protection keep working, but the row does not track the sun again until somebody sends `SET_AUTO`. Going back to automatic by itself could move a row that an operator had stopped on purpose.
