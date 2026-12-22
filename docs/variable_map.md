# Modbus TCP Variable Map — Simulink ↔ OpenPLC v4 ↔ FUXA (Task E3.1)

> **Contract rule:** in normal operation every register has **one writer** (the tracker model, FUXA or OpenPLC). Two exceptions, both outside normal operation: the automated tests write commands and settings directly (`%MW10..%MW19`), and the Simulink bridge can send one `FAULT_RESET` when a simulation starts.  
> **Transport:** Modbus TCP (`127.0.0.1:502` on Windows host; `openplc:502` inside Docker network), Unit ID `1`, Big-Endian signed 16-bit two's-complement integers (`INT` / `Int16`).  
> **Buffer Layout (`plc/solar_tracker_plc/devices/servers/modbus_tcp.json`):** `qwCount = 0`, `mwCount = 64` → `%MW0..%MW63` map cleanly to **0-based `0..63`** (`pymodbus`) and **1-based `1..64`** (MATLAB `modbus` & FUXA `memaddress = "400000"`).

---

## 1. Plant → PLC (`Simulink` writes ONLY: `%MW0..%MW9`)

| Name | IEC Addr | Modbus (0-based / 1-based) | Type | Unit & Scale | Valid Range | Readers | Description |
|---|---|---|---|---|---|---|---|
| `plant_incl_cdeg` | `%MW0` | `0` / `1` (`40001`) | `INT` | `0.01°` (`×100`) | `-6500..+6500` (`±9999` fault) | OpenPLC, FUXA | Measured inclinometer angle (`< 0` East, `> 0` West) |
| `plant_wind_dms` | `%MW1` | `1` / `2` (`40002`) | `INT` | `0.1 m/s` (`×10`) | `0..600` (`999` fault) | OpenPLC, FUXA | Measured wind speed |
| `plant_curr_ca` | `%MW2` | `2` / `3` (`40003`) | `INT` | `0.01 A` (`×100`) | `0..2500` | OpenPLC, FUXA | Measured motor current magnitude |
| `plant_limits_bits` | `%MW3` | `3` / `4` (`40004`) | `INT` | Bitmask | `0..3` | OpenPLC, FUXA | `bit0`: East hard limit (`-60°`), `bit1`: West hard limit (`+60°`) |
| `plant_sim_time_dmin` | `%MW4` | `4` / `5` (`40005`) | `INT` | `0.1 min` (`×10`) | `0..14399` | OpenPLC, FUXA | Simulated local clock time of day (`00:00.0..23:59.9`) |
| `plant_sim_day_sel` | `%MW5` | `5` / `6` (`40006`) | `INT` | Enum | `0..3` | OpenPLC, FUXA | Seasonal day table: `0=Mar20, 1=Jun21, 2=Sep22, 3=Dec21` |
| `plant_sim_accel_x` | `%MW6` | `6` / `7` (`40007`) | `INT` | Factor (`×`) | `1..120` (default `1`) | OpenPLC, FUXA | Simulation acceleration factor for simulated-clock timers |
| `plant_heartbeat` | `%MW7` | `7` / `8` (`40008`) | `INT` | Counter | `0..30000` | OpenPLC, FUXA | Incremented every Simulink step (wall-clock `3.0 s` watchdog) |
| `plant_slope_mode` | `%MW8` | `8` / `9` (`40009`) | `INT` | Enum | `0=Flat, 1=Sloped +10°` | OpenPLC, FUXA | Selects flat (`0°`) vs. slope-aware (`+10°`) lookup table |
| `plant_sim_time_ds` | `%MW9` | `9` / `10` (`40010`) | `INT` | `0.1 s` (`×10`) | `0..59` | OpenPLC | Seconds inside the 0.1 min of `%MW4`, so the target moves without 6 s jumps (outside the range the PLC ignores it) |

---

## 2. SCADA → PLC (`FUXA` writes ONLY: `%MW10..%MW19`)

| Name | IEC Addr | Modbus (0-based / 1-based) | Type | Unit & Scale | Valid Range | Readers | Description |
|---|---|---|---|---|---|---|---|
| `scada_cmd_code` | `%MW10` | `10` / `11` (`40011`) | `INT` | Enum | `0..9` | OpenPLC | Operator command (`1=AUTO, 2=MANUAL, 3=MANUAL_GOTO, 4=MANUAL_STOP, 5=WIND_STOW_ON, 6=WIND_STOW_OFF, 7=FAULT_RESET, 8=ALARM_ACK, 9=LIMIT_ESCAPE`) |
| `scada_cmd_seq` | `%MW11` | `11` / `12` (`40012`) | `INT` | Counter | `0..30000` | OpenPLC | Sequence counter incremented by SCADA on each button click (prevents stuck orders!) |
| `scada_manual_sp_cdeg` | `%MW12` | `12` / `13` (`40013`) | `INT` | `0.01°` (`×100`) | `-5500..+5500` | OpenPLC | Requested manual angle setpoint (PLC rejects values outside `±5500`) |
| `scada_heartbeat` | `%MW13` | `13` / `14` (`40014`) | `INT` | Counter | `0..30000` | OpenPLC | Incremented periodically by SCADA (`5.0 s` wall-clock warning watchdog) |
| `cfg_stow_angle_cdeg` | `%MW14` | `14` / `15` (`40015`) | `INT` | `0.01°` (`×100`) | `-3000..+3000` (def `0`) | OpenPLC | Configurable wind/night stow angle (`0` = `0.00°` flat) |
| `cfg_deadband_cdeg` | `%MW15` | `15` / `16` (`40016`) | `INT` | `0.01°` (`×100`) | `103..110` (def `105` = `1.05°`) | OpenPLC | Motor start deadband half-width (outside the range the PLC uses `105`; the stop lead is 10/21 of this value) |
| `cfg_wind_enter_dms` | `%MW16` | `16` / `17` (`40017`) | `INT` | `0.1 m/s` (`×10`) | `80..140` (def `140` = `14.0 m/s`) | OpenPLC | Sustained wind stow entry threshold (`0` → default `140`) |
| `cfg_wind_exit_dms` | `%MW17` | `17` / `18` (`40018`) | `INT` | `0.1 m/s` (`×10`) | `50..110` (def `110` = `11.0 m/s`) | OpenPLC | Wind stow exit threshold (`0` → default `110`) |
| `cfg_wind_gust_dms` | `%MW18` | `18` / `19` (`40019`) | `INT` | `0.1 m/s` (`×10`) | up to `180` (def `180` = `18.0 m/s`) | OpenPLC | Instantaneous gust wind stow threshold (`0` → default `180`) |
| `cfg_wind_dwell_s` | `%MW19` | `19` / `20` (`40020`) | `INT` | `s` (`×1`) | `600..1800` (def `600`) | OpenPLC | Wind-clear dwell timer before exiting `WIND_PROTECTION` (`0` → default `600 s`) |

---

## 3. PLC → Plant & SCADA (`OpenPLC` writes ONLY: `%MW20..%MW38`)

| Name | IEC Addr | Modbus (0-based / 1-based) | Type | Unit & Scale | Values / Range | Readers | Description |
|---|---|---|---|---|---|---|---|
| `plc_state` | `%MW20` | `20` / `21` (`40021`) | `INT` | Enum | `0=START, 1=NIGHT, 2=TRACKING, 3=WIND_PROT, 4=MANUAL, 5=FAULT` | Simulink, FUXA | Active PLC state machine state |
| `plc_motor_cmd_pm` | `%MW21` | `21` / `22` (`40022`) | `INT` | `0.1%` (`×1000`) | `-1000..+1000` | Simulink, FUXA | Normalized motor drive command (`u_cmd = value / 1000.0`) |
| `plc_target_cdeg` | `%MW22` | `22` / `23` (`40023`) | `INT` | `0.01°` (`×100`) | `-5500..+5500` | Simulink, FUXA | Active controller angle setpoint |
| `plc_incl_filt_cdeg` | `%MW23` | `23` / `24` (`40024`) | `INT` | `0.01°` (`×100`) | `-6500..+6500` | FUXA | PLC EMA-filtered inclinometer angle |
| `plc_error_cdeg` | `%MW24` | `24` / `25` (`40025`) | `INT` | `0.01°` (`×100`) | `-12000..+12000` | FUXA | Tracking error (`plc_target_cdeg - plc_incl_filt_cdeg`) |
| `plc_motor_starts` | `%MW25` | `25` / `26` (`40026`) | `INT` | Count | `0..30000` | FUXA | Daily motor start cycles (resets at midnight) |
| `plc_active_alarms` | `%MW26` | `26` / `27` (`40027`) | `INT` | Bitmask | Bits `0..9` | FUXA | Currently active alarm/fault conditions |
| `plc_latched_faults` | `%MW27` | `27` / `28` (`40028`) | `INT` | Bitmask | Bits `0..5` | FUXA | Latched critical faults requiring `FAULT_RESET` |
| `plc_unack_alarms` | `%MW28` | `28` / `29` (`40029`) | `INT` | Bitmask | Bits `0..9` | FUXA | Unacknowledged alarms (cleared by `ALARM_ACK`) |
| `plc_last_fault_code` | `%MW29` | `29` / `30` (`40030`) | `INT` | Enum | `0=None, 1..10` | FUXA | Cause code of most recent fault/alarm event |
| `plc_last_fault_dmin` | `%MW30` | `30` / `31` (`40031`) | `INT` | `0.1 min` (`×10`) | `0..14399` | FUXA | Simulated time-of-day when last fault occurred |
| `plc_cmd_ack_seq` | `%MW31` | `31` / `32` (`40032`) | `INT` | Counter | `0..30000` | FUXA | Echoes `scada_cmd_seq` after command processing |
| `plc_cmd_reject_code` | `%MW32` | `32` / `33` (`40033`) | `INT` | Enum | `0=OK, 1..7` | FUXA | Rejection reason (`1=OutOfLimits, 2=BlockedByWind, 3=BlockedByFault, 4=NotInManual, 5=FaultStillActive, 6=UnknownCmd, 7=EscapeNotAllowed`) |
| `plc_wind_dwell_rem_s` | `%MW33` | `33` / `34` (`40034`) | `INT` | `s` | `0..1800` | FUXA | Remaining wind-clear countdown before exiting `WIND_PROTECTION` |
| `plc_mode_flags` | `%MW34` | `34` / `35` (`40035`) | `INT` | Bitmask | Bits `0..7` | FUXA | `b0`: is_day, `b1`: motor_running, `b2`: dir_pause, `b3`: manual_stow_latched, `b4`: plant_comm_ok, `b5`: scada_comm_ok, `b6`: startup_ok, `b7`: limit_escape_active |
| `plc_heartbeat` | `%MW35` | `35` / `36` (`40036`) | `INT` | Counter | `0..30000` | Simulink, FUXA | Incremented every `50 ms` PLC scan |
| `plc_table_target_cdeg` | `%MW36` | `36` / `37` (`40037`) | `INT` | `0.01°` (`×100`) | `-5500..+5500` | FUXA | Raw solar lookup-table target (even when overridden by Wind/Manual) |
| `plc_cfg_status` | `%MW37` | `37` / `38` (`40038`) | `INT` | Enum | `0..6` | FUXA | Settings check: `0` = all in use; `1..6` = first one out of range (`%MW14..%MW19`), replaced by its default |
| `plc_plant_hb_echo` | `%MW38` | `38` / `39` (`40039`) | `INT` | Counter | `0..30000` | Simulink | Last `plant_heartbeat` processed by the PLC |

**Simulation only (the plant model writes it):** `plant_sim_sync`, `%MW40`, `40` / `41` (`40041`), `INT`. `1` = the simulated clock advances once per new `plant_heartbeat`; `0` (default) = it advances every scan.

---

## 4. Alarm & Fault Bitmask Reference (`%MW26` – `%MW29`)

| Bit | Mask (`dec`) | Fault Code (`%MW29`) | Name | Priority | Latching / Recovery |
|---:|---:|---:|---|---|---|
| 0 | `1` | `1` | Motor Overcurrent / Stall (`> 12.75 A` for `2.0 s`) | Critical | Latched → `FAULT`; operator `FAULT_RESET` after clear |
| 1 | `2` | `2` | Inclinometer Out-of-Range / Disconnected (`> ±65°` for `0.3 s`) | Critical | Latched → `FAULT`; operator `FAULT_RESET` after clear |
| 2 | `4` | `3` | Row not moving or inclinometer frozen (motor on, less than `0.25°` in the commanded direction in `5.0 s`) |Δθ| < 0.05°` for `5.0 s` while moving) | Critical | Latched → `FAULT`; operator `FAULT_RESET` after clear |
| 3 | `8` | `4` | East Hard Limit Switch (`-60°`) | Critical | Latched → `FAULT`; `ALARM_ACK` + `LIMIT_ESCAPE` to leave the switch, then `FAULT_RESET` |
| 4 | `16` | `5` | West Hard Limit Switch (`+60°`) | Critical | Latched → `FAULT`; `ALARM_ACK` + `LIMIT_ESCAPE` to leave the switch, then `FAULT_RESET` |
| 5 | `32` | `6` | Plant (Simulink) Communication Loss (`HB` frozen `≥ 3.0 s` wall) | Critical | Latched → `FAULT`; operator `FAULT_RESET` after HB resumes |
| 6 | `64` | `7` | Anemometer fault: out of range for `0.5 s`, or the same reading above `0.5 m/s` for `600 s` | High | Fail-safe → `WIND_PROTECTION`; ends after `600 s` of valid wind below the exit threshold |
| 7 | `128` | `8` | High Wind Protection Active (`≥ 14 m/s` 3 s or `≥ 18 m/s` gust) | High | Forces `WIND_PROTECTION`; auto-clears after `< 11 m/s` for `600 s` |
| 8 | `256` | `9` | SCADA Communication Loss (`HB` frozen `≥ 5.0 s` wall) | Medium | Warning only; **PLC keeps running & protecting autonomously** |
| 9 | `512` | `10` | Operator Command Rejected | Low | Diagnostic; cleared on next valid operator command |
