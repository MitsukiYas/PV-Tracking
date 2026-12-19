# Fault & Safety Validation Report (Task E5.3)

- **System Under Test:** Live 3-tier closed-loop SiL stack (`tracker_params.m` RK4 plant ↔ live OpenPLC Runtime v4 Docker container on `127.0.0.1:502` ↔ live FUXA SCADA Docker container on `http://127.0.0.1:8081`).
- **Automated Test Runner:** [run_e5_fault_sil.py](file:///c:/Users/Pedro/Documents/fv-tracking/tests/run_e5_fault_sil.py) → [e5_fault_results.json](file:///c:/Users/Pedro/Documents/fv-tracking/tests/e5_fault_results.json)
- **Visual Evidence:** [e5_fault_tests.png](file:///c:/Users/Pedro/Documents/fv-tracking/tests/figures/e5_fault_tests.png)
- **SCADA Historical Exports (REQ-16):** [scada_trends.csv](file:///c:/Users/Pedro/Documents/fv-tracking/scada/exports/scada_trends.csv) & [scada_alarms_history.csv](file:///c:/Users/Pedro/Documents/fv-tracking/scada/exports/scada_alarms_history.csv) (captured live by [export_scada_csv.py](file:///c:/Users/Pedro/Documents/fv-tracking/scada/export_scada_csv.py))

---

## Summary Scorecard (`8 / 8 PASSED`)

| Test ID | Fault / Safety Scenario | Requirements | Detection / Action Metrics | Verdict |
|---|---|---|---|---|
| **FT-01** | `19 m/s` opposing wind gust + `12–15 m/s` anti-chattering + `600 s` clear dwell | `REQ-03, REQ-07, REQ-08` | Instant detect (`0.0 s`), opposing stow **`100.0 s`** (`≤ 130 s`), `0` chattering cycles, full dwell exit at **`601.6 s`** | **PASS** |
| **FT-02** | Blocked motor / mechanical jam (`16.0 A` stall) + reset interlock | `REQ-10, REQ-15` | Tripped `FAULT (5)` in **`2.09 s`** (bit 0 = `1`), motor cut to `0.0`, reset rejected while active (`code 5`), recovered cleanly to `TRACKING (2)` | **PASS** |
| **FT-03** | Sensor faults: (a) inclinometer frozen, (b) inclinometer OOR, (c) wind sensor OOR | `REQ-11` | Frozen tripped **`5.23 s`** (bit 2); Incl OOR tripped **`0.27 s`** (EMA preserved `1.53°`); Wind OOR fail-safe stow in **`0.49 s`** (bit 6 = `64` only) | **PASS** |
| **FT-04** | Hard limit switch West (`+60°`) | `REQ-12` | Immediate motor cut (`u_cmd = 0.0`) & latched `FAULT (5)` (bit 4 = `16`) in **`66.9 ms`** (`≤ 200 ms`) | **PASS** |
| **FT-05** | (a) Plant HB loss + (b) real `docker stop fv-fuxa-scada` during wind gust | `REQ-13` | Plant HB → `FAULT` in **`3.05 s`**; FUXA stopped → warning bit 8 in **`6.89 s`** while staying in `TRACKING (2)` + **autonomous `19 m/s` wind stow** without SCADA + auto-cleared on FUXA restart | **PASS** |
| **FT-06** | Invalid operator orders from FUXA (`GOTO +70°` & `MANUAL` during wind stow) | `REQ-15` | `GOTO +70°` rejected (`code 1`, bit 9 active, target unchanged); `SET_MANUAL` during wind rejected (`code 2`, stayed in `WIND_PROTECTION (3)`) | **PASS** |
| **FT-07** | Mid-day PLC restart (`docker restart fv-openplc-runtime`) | `REQ-14` | Booted in `START (0)` with `u_cmd = 0.0`, ran `2.0 s` safe self-check, resumed `TRACKING (2)` cleanly at **`2.00 s`** | **PASS** |
| **FT-08** | Simultaneous dual fault: `19 m/s` Wind Gust + `16.0 A` Motor Jam | Safety Priority | Entered `WIND_PROTECTION (3)`, then Priority-1 **`FAULT (5)`** overrode wind stow in **`2.33 s`** (`alarms = 129` = bits `0 + 7`, `u_cmd = 0.0`) | **PASS** |

---

## Detailed Test Cases

### FT-01: Strong Wind Gust Stow, Hysteresis Anti-Chattering & `600 s` Clear Dwell
- **Objective:** Verify gust protection (`REQ-07`), worst-case opposing wind stow time (`REQ-03 ≤ 130 s`), anti-chattering hysteresis (`REQ-08`), and `600 s` clear-wind dwell before resuming tracking.
- **Conditions:** Tracker tracking at `+45.0°` (`15:00`, Mar 20, `+10°` slope); opposing `19.0 m/s` wind (`wind_dir = +1.0` pushing West while stowing East toward `0°`).
- **Steps:** (1) Step wind `2 → 19 m/s` and time full closed-loop stow to `0° ± 0.5°`; (2) oscillate wind `12 ↔ 15 m/s` for `20` steps; (3) drop wind to `6.0 m/s` (`< 11.0 m/s`) at `accel_x = 60` and monitor `plc_wind_dwell_rem_s` until exit.
- **Expected Result:** Immediate `WIND_PROTECTION (3)` entry, stow time `≤ 130 s`, zero premature exit during `12–15 m/s` oscillation, clean return to `TRACKING (2)` after `~600 s` simulated dwell.
- **Obtained Result:** Instant gust detection (`0.0 s`), full opposing-wind stow completed in **`100.0 s`** (`30 s` margin under `REQ-03`), `100%` of oscillating steps remained locked in `WIND_PROTECTION (3)`, dwell timer counted down from `594 s → 0 s` and returned cleanly to `TRACKING (2)` at **`601.6 s`** simulated time.
- **Verdict:** **PASS**

### FT-02: Blocked Motor / Mechanical Jam (Overcurrent Protection & Reset Interlock)
- **Objective:** Verify overcurrent/stall detection (`> 12.75 A` for `2.0 s`), immediate motor cutoff, latched `FAULT` protection, and rejection of premature reset (`REQ-10`, `REQ-15`).
- **Conditions:** Plant starts idle at solar noon target (`+1.53°`), clock advances to `15:00` to engage motor, then `motor_jam = True` locks rotor (`16.0 A` clamped).
- **Steps:** Engage jam, time `FAULT` trip, attempt `FAULT_RESET` while `16.0 A` fault is still active, clear current to `0.02 A`, send `FAULT_RESET`, and verify recovery through `START (0) → TRACKING (2)`.
- **Expected Result:** Trips `FAULT (5)` at `~2.0 s` (`≤ 3.0 s`), `u_cmd = 0`, `alarms = 1` (bit 0), reset rejected with `code 5` (`FAULT_STILL_ACTIVE`) while active, recovers cleanly after clear.
- **Obtained Result:** Tripped `FAULT (5)` in **`2.09 s`** with `alarms = 1` and immediate `u_cmd = 0.0`; `FAULT_RESET` while active returned `plc_cmd_reject_code = 5`; after clearing current and resetting, PLC passed `START` and returned to `TRACKING (2)`.
- **Verdict:** **PASS**

### FT-03: Sensor Fault Suite (Inclinometer Frozen, Inclinometer OOR, Anemometer OOR)
- **Objective:** Verify all three sensor diagnostics (`REQ-11`), EMA filter protection against OOR spikes, and fail-safe wind stow when anemometer fails.
- **Steps:**
  - *(a) Frozen inclinometer:* Hold measured angle constant while motor is actively commanded (`target = +46°`).
  - *(b) Inclinometer OOR:* Inject `+99.99°` (`> ±65°`) and verify trip time and EMA filter preservation.
  - *(c) Wind sensor OOR:* Inject `99.9 m/s` (`> 60 m/s`) and verify fail-safe `WIND_PROTECTION (3)` with bit 6 (`64`) ONLY (not false high-wind gust bit 7).
- **Obtained Result:**
  - *(a)* Tripped `FAULT (5)` with `alarms = 4` (bit 2) at **`5.23 s`** (target `5.0 s`).
  - *(b)* Tripped `FAULT (5)` with bit 1 at **`0.27 s`**; PLC EMA filter remained frozen at **`1.53°`** (zero spike poisoning!).
  - *(c)* Entered fail-safe `WIND_PROTECTION (3)` at **`0.49 s`** with `alarms = 64` (bit 6 only; gust gating verified!).
- **Verdict:** **PASS**

### FT-04: Mechanical Hard Limit Switch West (`+60°`)
- **Objective:** Verify instantaneous hardware end-of-travel safety cutoff (`REQ-12`, `≤ 200 ms`).
- **Steps:** Assert `plant_limits_bits = 2` (West hard limit) during active tracking and measure wall-clock response.
- **Obtained Result:** Motor command cut to **`0.0`** (bypassing soft-stop ramp) and `FAULT (5)` latched (`alarms = 16`, bit 4) in **`66.9 ms`** (1 PLC scan + Modbus RTT).
- **Verdict:** **PASS**

### FT-05: Communication Loss (Plant Watchdog & Real FUXA Container Shutdown)
- **Objective:** Verify that losing the plant stops the motor safely (`REQ-13a`), whereas losing SCADA raises a warning only and **never** interrupts autonomous PLC safety protections (`REQ-13b`).
- **Steps:**
  - *(a)* Freeze `plant_heartbeat` (`%MW7`) and time `FAULT (5)` transition.
  - *(b)* Recover to `TRACKING (2)`, execute live **`docker stop fv-fuxa-scada`** while continuing Plant HB, verify `ALM_09_SCADA_COMM` (bit 8 = `256`) raises while PLC remains in `TRACKING (2)`, then inject a `19.0 m/s` wind gust **while FUXA is completely stopped** and verify PLC autonomously enters `WIND_PROTECTION (3)` and commands stow (`u_cmd < 0`). Finally execute `docker start fv-fuxa-scada` and verify `ALM_09` clears automatically.
- **Obtained Result:**
  - *(a)* Plant HB loss tripped `FAULT (5)` (bit 5 = `32`) in **`3.05 s`** (target `3.0 s`).
  - *(b)* FUXA container shutdown raised warning bit 8 in **`6.89 s`** (incl. Docker stop time) while PLC stayed autonomously in `TRACKING (2)`; during SCADA outage, the `19 m/s` gust triggered `WIND_PROTECTION (3)` with `target = 0.0°` and active stow command (`u_cmd < 0`); restarting FUXA automatically restored `scada_heartbeat_tick` and cleared bit 8.
- **Verdict:** **PASS**

### FT-06: Invalid Operator Commands via FUXA SCADA
- **Objective:** Prove the PLC validates every SCADA command and enforces safety interlocks (`REQ-15`).
- **Steps:** From FUXA `/api/setTagValue`, enter `MANUAL` and send `MANUAL_GOTO +70.0°` (`> +55°`). Then inject `19 m/s` wind to enter `WIND_PROTECTION (3)` and attempt `SET_MANUAL` from FUXA.
- **Obtained Result:** `GOTO +70°` was rejected (`plc_cmd_reject_code = 1`, bit 9 = `512`, target remained `1.53°`); `SET_MANUAL` during wind stow was rejected (`plc_cmd_reject_code = 2`, PLC stayed safely in `WIND_PROTECTION (3)`).
- **Verdict:** **PASS**

### FT-07: Mid-Day PLC Container Restart (`docker restart fv-openplc-runtime`)
- **Objective:** Verify safe boot-up sequence after an unexpected mid-day power cycle (`REQ-14`).
- **Steps:** During active daytime tracking (`10:00`, `-20°`), execute `docker restart fv-openplc-runtime`, immediately reconnect Modbus TCP and stream healthy sensors/HB, and observe boot state and transition timing.
- **Obtained Result:** OpenPLC automatically reloaded `solar_tracker_plc`, booted into **`START (0)`** with `max(|u_cmd|) = 0.0`, completed the `2.0 s` self-check, and resumed **`TRACKING (2)`** cleanly at **`2.00 s`** wall time.
- **Verdict:** **PASS**

### FT-08: Simultaneous Dual Fault (`19 m/s` High Wind + `16 A` Motor Jam)
- **Objective:** Verify strict state-machine safety priority: Priority-1 `FAULT` must override Priority-2 `WIND_PROTECTION` if the actuator stalls during an emergency wind stow.
- **Steps:** Inject `19 m/s` gust at `t = 0.4 s` (entering `WIND_PROTECTION (3)` and driving East toward `0°`), then engage `motor_jam = True` (`16.0 A`) at `t = 1.2 s`.
- **Obtained Result:** PLC entered `WIND_PROTECTION (3)` on the gust, ramped motor to `-1.0`, then **Priority-1 `FAULT (5)` overrode `WIND_PROTECTION`** at **`2.33 s`** after jam onset, cutting `u_cmd = 0.0` immediately with `plc_active_alarms = 129` (both bit 0 Overcurrent AND bit 7 High Wind active simultaneously).
- **Verdict:** **PASS**

---

## Visual Evidence & SCADA Historical Chronicle

![E5.3 Closed-Loop Fault and Safety Validation](file:///c:/Users/Pedro/Documents/fv-tracking/tests/figures/e5_fault_tests.png)

FUXA SCADA continuously archived live tags and alarm transitions during the E5.3 run into [scada_trends.csv](file:///c:/Users/Pedro/Documents/fv-tracking/scada/exports/scada_trends.csv) and [scada_alarms_history.csv](file:///c:/Users/Pedro/Documents/fv-tracking/scada/exports/scada_alarms_history.csv) (`27` timestamped alarm records spanning `ALM_08_HIGH_WIND`, `ALM_06_PLANT_COMM`, `ALM_07_WIND_OOR`, and `ALM_10_CMD_REJECTED`), confirming `REQ-16` end-to-end.
