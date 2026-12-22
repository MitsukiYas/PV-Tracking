"""Generate plc/solar_tracker_plc OpenPLC v4 config & IEC 61131-3 Structured Text (Phase E3).

Reads exact 1-minute flat & +10 deg sloped backtracking lookup tables directly from
tracking/plc_angle_table.csv (generated in Phase E1.4) so Python and PLC never drift.
"""

from __future__ import annotations

import json
from pathlib import Path
import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
PLC_DIR = ROOT / "plc" / "solar_tracker_plc"
TABLE_CSV = ROOT / "tracking" / "plc_angle_table.csv"

DAY_KEYS = ["mar_equinox", "jun_solstice", "sep_equinox", "dec_solstice"]


def _format_int_array(name: str, values: np.ndarray, per_line: int = 16) -> str:
    n = len(values)
    lines = [f"    {name} : ARRAY[0..{n-1}] OF INT := ["]
    for i in range(0, n, per_line):
        chunk = ", ".join(f"{int(v):5d}" for v in values[i : i + per_line])
        sep = "," if i + per_line < n else ""
        lines.append(f"      {chunk}{sep}")
    lines.append("    ];")
    return "\n".join(lines)


def write_openplc_configs() -> None:
    cfg = {
        "deviceBoard": "OpenPLC Runtime v4",
        "communicationPort": "",
        "runtimeIpAddress": "127.0.0.1:8443",
        "vendorScreenData": {},
        "vendorScreenDataByBoard": {},
        "persistentStorage": {"enabled": False, "path": "", "flushSeconds": 5},
        "persistentStorageByBoard": {},
        "selectedPlatformOptions": {},
        "vppPackagePinsByBoard": {},
        "targetDevice": {"orchestratorId": "", "deviceId": "", "deviceName": ""},
    }
    (PLC_DIR / "devices").mkdir(parents=True, exist_ok=True)
    (PLC_DIR / "devices" / "configuration.json").write_text(
        json.dumps(cfg, indent=2), encoding="utf-8"
    )

    # qwCount = 0, mwCount = 64 -> %MW0..%MW63 map directly to Modbus Holding Registers 0..63 (1-based 1..64)
    srv = {
        "name": "modbus_tcp",
        "protocol": "modbus-tcp",
        "modbusSlaveConfig": {
            "enabled": True,
            "networkInterface": "0.0.0.0",
            "port": 502,
            "bufferMapping": {
                "holdingRegisters": {
                    "qwCount": 0,
                    "mwCount": 64,
                    "mdCount": 0,
                    "mlCount": 0,
                },
                "coils": {"qxBits": 16, "mxBits": 0},
                "discreteInputs": {"ixBits": 16},
                "inputRegisters": {"iwCount": 16},
            },
        },
    }
    srv_dir = PLC_DIR / "devices" / "servers"
    srv_dir.mkdir(parents=True, exist_ok=True)
    (srv_dir / "modbus_tcp.json").write_text(json.dumps(srv, indent=2), encoding="utf-8")


def generate_main_st() -> Path:
    df = pd.read_csv(TABLE_CSV)
    assert len(df) == 1440, f"Expected 1440 1-min rows in {TABLE_CSV}, got {len(df)}"

    # Extract sunrise/sunset in 0.1 min (dmin) where is_day == 1 (apparent_elevation >= 2.0 deg)
    sunrise_dmin = []
    sunset_dmin = []
    table_blocks = []
    for idx, key in enumerate(DAY_KEYS):
        day_mins = df.loc[df[f"{key}_is_day"] == 1, "minute_of_day"].to_numpy()
        sunrise_dmin.append(int(day_mins[0]) * 10)
        sunset_dmin.append(int(day_mins[-1]) * 10)

        flat_cdeg = np.rint(df[f"{key}_flat_deg"].to_numpy() * 100.0).astype(int)
        slp_cdeg = np.rint(df[f"{key}_sloped_deg"].to_numpy() * 100.0).astype(int)
        table_blocks.append(_format_int_array(f"tbl_flat_{idx}", flat_cdeg))
        table_blocks.append(_format_int_array(f"tbl_sloped_{idx}", slp_cdeg))

    tables_st = "\n".join(table_blocks)
    sunrise_st = ", ".join(str(v) for v in sunrise_dmin)
    sunset_st = ", ".join(str(v) for v in sunset_dmin)

    st_code = f"""PROGRAM main
  (* ======================================================================== *)
  (* Project E: Single-Axis Solar Tracker PLC for Sloped Ground               *)
  (* Platform : OpenPLC Runtime v4 (IEC 61131-3 Structured Text, T#50ms)      *)
  (* Contract : docs/variable_map.md (%MW0..%MW63 -> Modbus HR 0..63 0-based) *)
  (* Design   : docs/plc_design.md (6-state machine, deadband/backlash,       *)
  (*            wind hysteresis, full industrial fault diagnostics)           *)
  (* ======================================================================== *)

  VAR
    (* --- Block 1: Plant -> PLC (Simulink writes ONLY) --- *)
    plant_incl_cdeg     AT %MW0  : INT; (* 0.01 deg, -6500..+6500, +-9999 fault *)
    plant_wind_dms      AT %MW1  : INT; (* 0.1 m/s, 0..600, 999 fault           *)
    plant_curr_ca       AT %MW2  : INT; (* 0.01 A, magnitude                    *)
    plant_limits_bits   AT %MW3  : INT; (* bit0=East(-60), bit1=West(+60)       *)
    plant_sim_time_dmin AT %MW4  : INT; (* 0.1 min, 0..14399                    *)
    plant_sim_day_sel   AT %MW5  : INT; (* 0=Mar20, 1=Jun21, 2=Sep22, 3=Dec21   *)
    plant_sim_accel_x   AT %MW6  : INT; (* 1..120 simulation acceleration       *)
    plant_heartbeat     AT %MW7  : INT; (* Simulink alive counter               *)
    plant_slope_mode    AT %MW8  : INT; (* 0=Flat(0 deg), 1=Sloped(+10 deg)     *)
    plant_sim_time_ds   AT %MW9  : INT; (* 0.1 s inside the 0.1 min of %MW4, 0..59 *)

    (* --- Block 2: SCADA -> PLC (FUXA writes ONLY) --- *)
    scada_cmd_code       AT %MW10 : INT; (* 1=AUTO,2=MAN,3=GOTO,4=STOP,5=W_ON,6=W_OFF,7=RST,8=ACK,9=LIM_ESC *)
    scada_cmd_seq        AT %MW11 : INT; (* Increment on each new command        *)
    scada_manual_sp_cdeg AT %MW12 : INT; (* 0.01 deg, validated +-5500           *)
    scada_heartbeat      AT %MW13 : INT; (* SCADA alive counter                  *)
    cfg_stow_angle_cdeg  AT %MW14 : INT; (* 0.01 deg, default 0                  *)
    cfg_deadband_cdeg    AT %MW15 : INT; (* 0.01 deg, 103..110, default 105      *)
    cfg_wind_enter_dms   AT %MW16 : INT; (* 0.1 m/s, default 140 (14.0 m/s)      *)
    cfg_wind_exit_dms    AT %MW17 : INT; (* 0.1 m/s, default 110 (11.0 m/s)      *)
    cfg_wind_gust_dms    AT %MW18 : INT; (* 0.1 m/s, default 180 (18.0 m/s)      *)
    cfg_wind_dwell_s     AT %MW19 : INT; (* s, default 600 s                     *)

    (* --- Block 3: PLC -> Plant & SCADA (OpenPLC writes ONLY) --- *)
    plc_state             AT %MW20 : INT; (* 0=START,1=NIGHT,2=TRACK,3=WIND,4=MAN,5=FAULT *)
    plc_motor_cmd_pm      AT %MW21 : INT; (* -1000..+1000 permille                *)
    plc_target_cdeg       AT %MW22 : INT; (* 0.01 deg active setpoint             *)
    plc_incl_filt_cdeg    AT %MW23 : INT; (* 0.01 deg EMA-filtered inclination    *)
    plc_error_cdeg        AT %MW24 : INT; (* 0.01 deg target - filt               *)
    plc_motor_starts      AT %MW25 : INT; (* Daily motor start count              *)
    plc_active_alarms     AT %MW26 : INT; (* Active alarm bitmask (bits 0..9)     *)
    plc_latched_faults    AT %MW27 : INT; (* Latched critical fault mask (0..5)   *)
    plc_unack_alarms      AT %MW28 : INT; (* Unacknowledged alarms                *)
    plc_last_fault_code   AT %MW29 : INT; (* 0=None, 1..10                        *)
    plc_last_fault_dmin   AT %MW30 : INT; (* 0.1 min simulated timestamp          *)
    plc_cmd_ack_seq       AT %MW31 : INT; (* Echo of scada_cmd_seq                *)
    plc_cmd_reject_code   AT %MW32 : INT; (* 0=OK, 1..7                           *)
    plc_wind_dwell_rem_s  AT %MW33 : INT; (* Remaining wind-clear dwell [s]       *)
    plc_mode_flags        AT %MW34 : INT; (* Status flags bitmask                 *)
    plc_heartbeat         AT %MW35 : INT; (* Free-running 50 ms scan counter      *)
    plc_table_target_cdeg AT %MW36 : INT; (* Raw E1.4 lookup table target         *)
    plc_cfg_status        AT %MW37 : INT; (* 0=OK, 1..6 = setting out of range    *)
    plc_plant_hb_echo     AT %MW38 : INT; (* Last plant_heartbeat processed       *)

    (* --- Block 4: simulation only, written by the plant model. A real tracker leaves it at 0 --- *)
    plant_sim_sync        AT %MW40 : INT; (* 1 = one time step per new plant_heartbeat *)

    (* --- Internal State & Working Variables --- *)
    first_scan          : BOOL := TRUE;
    cur_state           : INT := 0;    (* START *)
    hb_counter          : INT := 0;

    (* Effective validated config parameters *)
    eff_stow_cdeg       : INT := 0;
    eff_db_enter_cdeg   : INT := 105;
    eff_lead_cdeg       : INT := 50;   (* TRACKING stop, ahead of the target *)
    tgt_ref_cdeg        : INT := 0;    (* Furthest target since the last stop, in the last direction *)
    row_is_ahead        : BOOL := FALSE;
    db_enter_now_cdeg   : INT := 105;
    cfg_status          : INT := 0;    (* 0 = settings in use, 1..6 = first setting out of range *)
    eff_db_exit_cdeg    : INT := 15;
    eff_wind_enter_dms  : INT := 140;
    eff_wind_exit_dms   : INT := 110;
    eff_wind_gust_dms   : INT := 180;
    eff_wind_dwell_ms   : DINT := 600000;
    eff_accel           : DINT := 1;
    dt_wall_ms          : DINT := 50;
    dt_sim_ms           : DINT := 50;

    (* Timers [ms] *)
    startup_ok_ms       : DINT := 0;
    wind_high_ms        : DINT := 0;
    wind_clear_ms       : DINT := 0;
    overcurr_ms         : DINT := 0;
    incl_oor_ms         : DINT := 0;
    wind_oor_ms         : DINT := 0;
    wind_same_ms        : DINT := 0;
    prev_wind_dms       : INT := -1;
    frozen_ms           : DINT := 0;
    plant_hb_stale_ms   : DINT := 0;
    scada_hb_stale_ms   : DINT := 0;
    rev_pause_ms        : DINT := 0;

    (* Watchdogs & edges *)
    prev_plant_hb       : INT := -1;
    prev_scada_hb       : INT := -1;
    plant_hb_seen       : BOOL := FALSE;
    scada_hb_seen       : BOOL := FALSE;
    plant_comm_ok       : BOOL := FALSE;
    scada_comm_ok       : BOOL := FALSE;
    last_cmd_seq        : INT := 0;
    prev_sim_dmin       : INT := 0;

    (* Filtering, motor control & backlash guard *)
    incl_filt_real      : REAL := 0.0;
    filt_alpha          : REAL := 0.25;
    incl_at_freeze_ref  : INT := 0;
    motor_active        : BOOL := FALSE;
    prev_motor_active   : BOOL := FALSE;
    motor_dir           : INT := 0;    (* -1 East, 0 Stop, +1 West *)
    last_move_dir       : INT := 0;
    motor_cmd_pm_cur    : INT := 0;
    motor_cmd_pm_des    : INT := 0;
    ramp_step_pm        : INT := 100;
    manual_sp_cdeg      : INT := 0;
    manual_move_en      : BOOL := FALSE;
    manual_stow_latched : BOOL := FALSE;

    (* Limit-switch escape (cmd 9): slow, bounded move away from a pressed switch *)
    esc_active          : BOOL := FALSE;
    esc_dir             : INT := 0;    (* +1 West (East switch), -1 East (West switch) *)
    esc_mask            : INT := 0;    (* Only critical bit tolerated: 8 or 16 *)
    esc_ms              : DINT := 0;
    esc_ref_cdeg        : INT := 0;    (* Angle where the switch released *)
    daily_starts        : INT := 0;

    (* Fault / alarm tracking *)
    limit_east          : BOOL := FALSE;
    limit_west          : BOOL := FALSE;
    f_overcurr          : BOOL := FALSE;
    f_incl_oor          : BOOL := FALSE;
    f_incl_frozen       : BOOL := FALSE;
    f_lim_east          : BOOL := FALSE;
    f_lim_west          : BOOL := FALSE;
    f_plant_comm        : BOOL := FALSE;
    wind_valid          : BOOL := TRUE;
    a_wind_oor          : BOOL := FALSE; (* anemometer out of range or frozen *)
    wind_hold           : BOOL := FALSE; (* keeps the stow until the 600 s of calm wind are complete *)
    a_wind_high         : BOOL := FALSE;
    a_scada_comm        : BOOL := FALSE;
    a_cmd_rej           : BOOL := FALSE;
    any_crit_active     : BOOL := FALSE;
    crit_mask           : INT := 0;
    active_mask         : INT := 0;
    prev_active_mask    : INT := 0;
    latched_mask        : INT := 0;
    latched_before      : INT := 0;
    unack_mask          : INT := 0;
    last_fault_code     : INT := 0;
    last_fault_dmin     : INT := 0;
    cmd_reject_code     : INT := 0;
    new_bits            : INT := 0;

    (* Lookup table indexing *)
    day_idx             : INT := 0;
    dmin_clamped        : INT := 0;
    min_idx0            : INT := 0;
    min_idx1            : INT := 0;
    frac_ds             : INT := 0;
    v0                  : INT := 0;
    v1                  : INT := 0;
    table_target_cdeg   : INT := 0;
    is_day              : BOOL := FALSE;
    err_cdeg            : INT := 0;
    abs_err_cdeg        : INT := 0;
    mode_flags_tmp      : INT := 0;
    dwell_rem_tmp       : DINT := 0;

    (* Sunrise / sunset thresholds in 0.1 min (apparent_elevation >= 2.0 deg) *)
    sunrise_dmin : ARRAY[0..3] OF INT := [{sunrise_st}];
    sunset_dmin  : ARRAY[0..3] OF INT := [{sunset_st}];

    (* E1.4 1-minute lookup tables (0.01 deg INT, 1440 pts/day, Mar/Jun/Sep/Dec) *)
{tables_st}
  END_VAR

  (* ======================================================================== *)
  (* 0. FIRST-SCAN INITIALIZATION & TIME SCALING                              *)
  (* ======================================================================== *)
  IF first_scan THEN
    first_scan := FALSE;
    cur_state := 0; (* START *)
    incl_filt_real := INT_TO_REAL(plant_incl_cdeg);
    incl_at_freeze_ref := plant_incl_cdeg;
    prev_plant_hb := plant_heartbeat;
    prev_scada_hb := scada_heartbeat;
    last_cmd_seq := scada_cmd_seq;
    prev_sim_dmin := plant_sim_time_dmin;
    manual_sp_cdeg := 0;
    motor_cmd_pm_cur := 0;
  END_IF;

  (* Clamp simulation acceleration factor [1..120] *)
  IF plant_sim_accel_x < 1 THEN
    eff_accel := 1;
  ELSIF plant_sim_accel_x > 120 THEN
    eff_accel := 120;
  ELSE
    eff_accel := INT_TO_DINT(plant_sim_accel_x);
  END_IF;
  dt_wall_ms := 50;
  (* Synchronised simulation: the simulated time advances once per new message of the model, by 50 ms * accel.
     A scan without new data advances nothing (filter, timers and ramp stay). The communication watchdog keeps
     counting real time, and after its 3 s this mode has no effect. *)
  IF (plant_sim_sync = 1) AND (plant_heartbeat = prev_plant_hb) AND (plant_hb_stale_ms < 3000) THEN
    eff_accel := 0;
  END_IF;
  dt_sim_ms  := dt_wall_ms * eff_accel;

  (* Validate configurable parameters (use safe defaults when register is 0) *)
  IF cfg_stow_angle_cdeg < -3000 THEN
    eff_stow_cdeg := -3000;
  ELSIF cfg_stow_angle_cdeg > 3000 THEN
    eff_stow_cdeg := 3000;
  ELSE
    eff_stow_cdeg := cfg_stow_angle_cdeg;
  END_IF;

  (* Start threshold in TRACKING: 1.03..1.10 deg. Below it the motor can pass 120 starts/day (REQ-04). Above it,
     an inclinometer error of 0.3 deg takes the row more than 1.5 deg from the target (REQ-02).
     The stop lead scales with the threshold (0.50 deg at 1.05 deg). *)
  cfg_status := 0;
  IF (cfg_deadband_cdeg >= 103) AND (cfg_deadband_cdeg <= 110) THEN
    eff_db_enter_cdeg := cfg_deadband_cdeg;
  ELSE
    eff_db_enter_cdeg := 105;
    IF cfg_deadband_cdeg <> 0 THEN cfg_status := 2; END_IF;
  END_IF;
  eff_lead_cdeg := (eff_db_enter_cdeg * 10) / 21;
  eff_db_exit_cdeg := 15; (* 0.15 deg centered stop for MANUAL / NIGHT / WIND_PROTECTION *)

  (* Wind settings can only make the protection stricter than REQ-07 / REQ-08, never weaker *)
  IF (cfg_wind_enter_dms >= 80) AND (cfg_wind_enter_dms <= 140) THEN
    eff_wind_enter_dms := cfg_wind_enter_dms;
  ELSE
    eff_wind_enter_dms := 140; (* 14.0 m/s *)
    IF (cfg_wind_enter_dms <> 0) AND (cfg_status = 0) THEN cfg_status := 3; END_IF;
  END_IF;

  IF (cfg_wind_exit_dms >= 50) AND (cfg_wind_exit_dms <= 110) THEN
    eff_wind_exit_dms := cfg_wind_exit_dms;
  ELSE
    eff_wind_exit_dms := 110; (* 11.0 m/s *)
    IF (cfg_wind_exit_dms <> 0) AND (cfg_status = 0) THEN cfg_status := 4; END_IF;
  END_IF;
  IF eff_wind_exit_dms > eff_wind_enter_dms - 30 THEN
    eff_wind_exit_dms := eff_wind_enter_dms - 30; (* always 3.0 m/s of hysteresis *)
  END_IF;

  IF (cfg_wind_gust_dms >= eff_wind_enter_dms) AND (cfg_wind_gust_dms <= 180) THEN
    eff_wind_gust_dms := cfg_wind_gust_dms;
  ELSE
    eff_wind_gust_dms := 180; (* 18.0 m/s *)
    IF (cfg_wind_gust_dms <> 0) AND (cfg_status = 0) THEN cfg_status := 5; END_IF;
  END_IF;

  IF (cfg_wind_dwell_s >= 600) AND (cfg_wind_dwell_s <= 1800) THEN
    eff_wind_dwell_ms := INT_TO_DINT(cfg_wind_dwell_s) * 1000;
  ELSE
    eff_wind_dwell_ms := 600000; (* 600 s *)
    IF (cfg_wind_dwell_s <> 0) AND (cfg_status = 0) THEN cfg_status := 6; END_IF;
  END_IF;
  IF (cfg_stow_angle_cdeg < -3000) OR (cfg_stow_angle_cdeg > 3000) THEN cfg_status := 1; END_IF;

  (* ======================================================================== *)
  (* 1. WATCHDOGS (WALL-CLOCK TIME) & MIDNIGHT COUNTER RESET                  *)
  (* ======================================================================== *)
  IF plant_heartbeat <> prev_plant_hb THEN
    prev_plant_hb := plant_heartbeat;
    plant_hb_seen := TRUE;
    plant_hb_stale_ms := 0;
    plant_comm_ok := TRUE;
  ELSE
    IF plant_hb_stale_ms < 60000 THEN
      plant_hb_stale_ms := plant_hb_stale_ms + dt_wall_ms;
    END_IF;
    IF plant_hb_stale_ms >= 3000 THEN
      plant_comm_ok := FALSE;
    END_IF;
  END_IF;

  IF scada_heartbeat <> prev_scada_hb THEN
    prev_scada_hb := scada_heartbeat;
    scada_hb_seen := TRUE;
    scada_hb_stale_ms := 0;
    scada_comm_ok := TRUE;
  ELSE
    IF scada_hb_seen THEN
      IF scada_hb_stale_ms < 60000 THEN
        scada_hb_stale_ms := scada_hb_stale_ms + dt_wall_ms;
      END_IF;
      IF scada_hb_stale_ms >= 5000 THEN
        scada_comm_ok := FALSE;
      END_IF;
    END_IF;
  END_IF;

  (* Reset daily motor start counter when simulated clock wraps past midnight *)
  IF (plant_sim_time_dmin < prev_sim_dmin) AND ((prev_sim_dmin - plant_sim_time_dmin) > 6000) THEN
    daily_starts := 0;
  END_IF;
  prev_sim_dmin := plant_sim_time_dmin;

  (* ======================================================================== *)
  (* 2. SENSOR FILTERING & SOLAR LOOKUP TABLE INTERPOLATION (E1.4 -> E3.3)    *)
  (* ======================================================================== *)
  (* Only update EMA filter while inclinometer reading is within valid range.
     Scale filter alpha with dt_sim_ms so physical time constant stays tau = 150 ms
     at 1x (alpha = 0.25) and under accelerated SiL pacing (5x -> alpha = 0.625). *)
  filt_alpha := DINT_TO_REAL(dt_sim_ms) / (150.0 + DINT_TO_REAL(dt_sim_ms));
  IF filt_alpha > 0.95 THEN
    filt_alpha := 0.95;
  END_IF;
  IF (plant_incl_cdeg >= -6500) AND (plant_incl_cdeg <= 6500) THEN
    incl_filt_real := (1.0 - filt_alpha) * incl_filt_real + filt_alpha * INT_TO_REAL(plant_incl_cdeg);
  END_IF;
  plc_incl_filt_cdeg := REAL_TO_INT(incl_filt_real);

  (* Decode hard limit switch bitmask *)
  limit_east := ((plant_limits_bits MOD 2) = 1);
  limit_west := (((plant_limits_bits / 2) MOD 2) = 1);

  (* Clamp day index [0..3] and time-of-day [0..14399] *)
  IF plant_sim_day_sel < 0 THEN
    day_idx := 0;
  ELSIF plant_sim_day_sel > 3 THEN
    day_idx := 3;
  ELSE
    day_idx := plant_sim_day_sel;
  END_IF;

  IF plant_sim_time_dmin < 0 THEN
    dmin_clamped := 0;
  ELSIF plant_sim_time_dmin > 14399 THEN
    dmin_clamped := 14399;
  ELSE
    dmin_clamped := plant_sim_time_dmin;
  END_IF;

  is_day := (dmin_clamped >= sunrise_dmin[day_idx]) AND (dmin_clamped <= sunset_dmin[day_idx]);

  min_idx0   := dmin_clamped / 10;
  frac_ds    := (dmin_clamped MOD 10) * 60;
  (* Seconds: without them the target of a fast morning moves in jumps of 0.29 deg, one every 6 s *)
  IF (plant_sim_time_ds >= 0) AND (plant_sim_time_ds <= 59) THEN
    frac_ds := frac_ds + plant_sim_time_ds;
  END_IF;
  min_idx1   := min_idx0 + 1;
  IF min_idx1 >= 1440 THEN
    min_idx1 := 1439;
  END_IF;

  (* Select table (slope_mode = 0 -> Flat 0 deg, else Sloped +10 deg) *)
  IF plant_slope_mode = 0 THEN
    CASE day_idx OF
      0: v0 := tbl_flat_0[min_idx0]; v1 := tbl_flat_0[min_idx1];
      1: v0 := tbl_flat_1[min_idx0]; v1 := tbl_flat_1[min_idx1];
      2: v0 := tbl_flat_2[min_idx0]; v1 := tbl_flat_2[min_idx1];
      3: v0 := tbl_flat_3[min_idx0]; v1 := tbl_flat_3[min_idx1];
    END_CASE;
  ELSE
    CASE day_idx OF
      0: v0 := tbl_sloped_0[min_idx0]; v1 := tbl_sloped_0[min_idx1];
      1: v0 := tbl_sloped_1[min_idx0]; v1 := tbl_sloped_1[min_idx1];
      2: v0 := tbl_sloped_2[min_idx0]; v1 := tbl_sloped_2[min_idx1];
      3: v0 := tbl_sloped_3[min_idx0]; v1 := tbl_sloped_3[min_idx1];
    END_CASE;
  END_IF;

  table_target_cdeg := v0 + DINT_TO_INT((INT_TO_DINT(v1 - v0) * INT_TO_DINT(frac_ds)) / 600);
  IF table_target_cdeg < -5500 THEN table_target_cdeg := -5500; END_IF;
  IF table_target_cdeg >  5500 THEN table_target_cdeg :=  5500; END_IF;
  plc_table_target_cdeg := table_target_cdeg;

  (* ======================================================================== *)
  (* 3. FAULT & WIND DIAGNOSTICS (E3.4)                                       *)
  (* ======================================================================== *)
  (* 3.1 Motor overcurrent / stall: > 12.75 A (1275 cA) for >= 2.0 s sim *)
  IF plant_curr_ca > 1275 THEN
    IF overcurr_ms < 60000 THEN overcurr_ms := overcurr_ms + dt_sim_ms; END_IF;
  ELSE
    overcurr_ms := 0;
  END_IF;
  f_overcurr := (overcurr_ms >= 2000);

  (* 3.2 Inclinometer OOR / disconnected: |incl| > 65.00 deg for >= 0.3 s wall *)
  IF (plant_incl_cdeg < -6500) OR (plant_incl_cdeg > 6500) THEN
    IF incl_oor_ms < 60000 THEN incl_oor_ms := incl_oor_ms + dt_wall_ms; END_IF;
  ELSE
    incl_oor_ms := 0;
  END_IF;
  f_incl_oor := (incl_oor_ms >= 300);

  (* 3.3 No movement: motor energized, but the filtered angle does not advance 0.25 deg in the commanded
         direction in 5.0 s sim. Covers a frozen inclinometer and a blocked row. Comparing raw readings
         does not work: sensor noise (0.05 deg) looks like movement. *)
  IF ((ABS(motor_cmd_pm_cur) >= 500) OR (esc_active AND (ABS(motor_cmd_pm_cur) >= 250))) AND (NOT f_incl_oor) THEN
    IF ((motor_cmd_pm_cur > 0) AND (plc_incl_filt_cdeg - incl_at_freeze_ref >= 25))
       OR ((motor_cmd_pm_cur < 0) AND (incl_at_freeze_ref - plc_incl_filt_cdeg >= 25)) THEN
      incl_at_freeze_ref := plc_incl_filt_cdeg;
      frozen_ms := 0;
    ELSE
      IF frozen_ms < 60000 THEN frozen_ms := frozen_ms + dt_sim_ms; END_IF;
    END_IF;
  ELSE
    incl_at_freeze_ref := plc_incl_filt_cdeg;
    frozen_ms := 0;
  END_IF;
  f_incl_frozen := (frozen_ms >= 5000);

  (* 3.4 Hard end-of-travel limit switches (+/-60 deg): immediate *)
  f_lim_east := limit_east;
  f_lim_west := limit_west;

  (* 3.5 Plant communication loss: HB frozen >= 3.0 s wall (once HB seen, or after 3 s in START) *)
  f_plant_comm := (NOT plant_comm_ok) AND (plant_hb_stale_ms >= 3000);

  (* 3.6 Wind sensor OOR / fault: < 0 or > 60.0 m/s for >= 0.5 s wall -> fail-safe WIND_PROTECTION *)
  wind_valid := (plant_wind_dms >= 0) AND (plant_wind_dms <= 600);
  IF NOT wind_valid THEN
    IF wind_oor_ms < 60000 THEN wind_oor_ms := wind_oor_ms + dt_wall_ms; END_IF;
  ELSE
    wind_oor_ms := 0;
  END_IF;
  (* Frozen anemometer: exactly the same reading for 600 s sim, above 0.5 m/s. A reading stuck near zero
     cannot be told apart from calm air: see docs/plc_design.md. *)
  IF wind_valid AND (plant_wind_dms = prev_wind_dms) AND (plant_wind_dms > 5) THEN
    (* Only while new data arrives: with the tracker disconnected the register keeps its last value *)
    IF (plant_hb_stale_ms < 500) AND (wind_same_ms < 3600000) THEN wind_same_ms := wind_same_ms + dt_sim_ms; END_IF;
  ELSE
    wind_same_ms := 0;
  END_IF;
  prev_wind_dms := plant_wind_dms;
  a_wind_oor := (wind_oor_ms >= 500) OR (wind_same_ms >= 600000);

  (* 3.7 High wind detection (strictly gated on wind_valid so OOR never false-triggers gust!) *)
  IF wind_valid AND (plant_wind_dms >= eff_wind_gust_dms) THEN
    a_wind_high := TRUE;
    wind_clear_ms := 0;
  ELSIF wind_valid AND (plant_wind_dms >= eff_wind_enter_dms) THEN
    IF wind_high_ms < 60000 THEN wind_high_ms := wind_high_ms + dt_sim_ms; END_IF;
    wind_clear_ms := 0;
    IF wind_high_ms >= 3000 THEN
      a_wind_high := TRUE;
    END_IF;
  ELSE
    wind_high_ms := 0;
    IF a_wind_high OR wind_hold THEN
      IF wind_valid AND (plant_wind_dms < eff_wind_exit_dms) THEN
        IF wind_clear_ms < eff_wind_dwell_ms THEN
          wind_clear_ms := wind_clear_ms + dt_sim_ms;
        END_IF;
        IF wind_clear_ms >= eff_wind_dwell_ms THEN
          a_wind_high := FALSE;
          wind_hold := FALSE;
          wind_clear_ms := 0;
        END_IF;
      ELSE
        wind_clear_ms := 0;
      END_IF;
    END_IF;
  END_IF;

  (* After an anemometer fault the stow is also held until 600 s of valid, calm wind *)
  IF a_wind_oor THEN
    wind_hold := TRUE;
    wind_clear_ms := 0;
  END_IF;

  (* 3.8 SCADA comm warning (non-critical: PLC stays autonomous!) *)
  a_scada_comm := scada_hb_seen AND (NOT scada_comm_ok);

  (* Assemble critical fault bitmask (bits 0..5) *)
  crit_mask := 0;
  IF f_overcurr    THEN crit_mask := crit_mask + 1;  END_IF;
  IF f_incl_oor    THEN crit_mask := crit_mask + 2;  END_IF;
  IF f_incl_frozen THEN crit_mask := crit_mask + 4;  END_IF;
  IF f_lim_east    THEN crit_mask := crit_mask + 8;  END_IF;
  IF f_lim_west    THEN crit_mask := crit_mask + 16; END_IF;
  IF f_plant_comm  THEN crit_mask := crit_mask + 32; END_IF;
  any_crit_active := (crit_mask <> 0);

  latched_before := latched_mask;

  (* Latch critical faults (OR via bit checks) *)
  IF f_overcurr    AND ((latched_mask MOD 2) = 0)        THEN latched_mask := latched_mask + 1;  END_IF;
  IF f_incl_oor    AND (((latched_mask / 2) MOD 2) = 0)  THEN latched_mask := latched_mask + 2;  END_IF;
  IF f_incl_frozen AND (((latched_mask / 4) MOD 2) = 0)  THEN latched_mask := latched_mask + 4;  END_IF;
  IF f_lim_east    AND (((latched_mask / 8) MOD 2) = 0)  THEN latched_mask := latched_mask + 8;  END_IF;
  IF f_lim_west    AND (((latched_mask / 16) MOD 2) = 0) THEN latched_mask := latched_mask + 16; END_IF;
  IF f_plant_comm  AND (((latched_mask / 32) MOD 2) = 0) THEN latched_mask := latched_mask + 32; END_IF;

  (* ======================================================================== *)
  (* 4. SCADA OPERATOR COMMAND PROCESSING (EDGE-TRIGGERED BY SEQUENCE #)      *)
  (* ======================================================================== *)
  IF scada_cmd_seq <> last_cmd_seq THEN
    last_cmd_seq := scada_cmd_seq;
    cmd_reject_code := 0;
    a_cmd_rej := FALSE;

    CASE scada_cmd_code OF
      0: (* NONE *)
        cmd_reject_code := 0;

      1: (* SET_AUTO *)
        IF cur_state = 5 THEN
          cmd_reject_code := 3; (* BlockedByFault *)
        ELSIF cur_state = 3 THEN
          cmd_reject_code := 2; (* BlockedByWind *)
        ELSIF cur_state <> 0 THEN (* START ends by itself in automatic mode, after its 2 s check *)
          manual_move_en := FALSE;
          IF is_day THEN cur_state := 2; ELSE cur_state := 1; END_IF;
        END_IF;

      2: (* SET_MANUAL *)
        IF cur_state = 5 THEN
          cmd_reject_code := 3; (* BlockedByFault *)
        ELSIF (cur_state = 3) OR a_wind_high OR a_wind_oor OR wind_hold OR manual_stow_latched THEN
          cmd_reject_code := 2; (* BlockedByWind *)
        ELSIF cur_state = 0 THEN
          cmd_reject_code := 3; (* Still in START *)
        ELSE
          cur_state := 4; (* MANUAL *)
          manual_sp_cdeg := plc_incl_filt_cdeg;
          IF manual_sp_cdeg < -5500 THEN manual_sp_cdeg := -5500; END_IF;
          IF manual_sp_cdeg >  5500 THEN manual_sp_cdeg :=  5500; END_IF;
          manual_move_en := FALSE;
        END_IF;

      3: (* MANUAL_GOTO *)
        IF cur_state = 5 THEN
          cmd_reject_code := 3; (* BlockedByFault *)
        ELSIF cur_state = 3 THEN
          cmd_reject_code := 2; (* BlockedByWind *)
        ELSIF cur_state <> 4 THEN
          cmd_reject_code := 4; (* NotInManual *)
        ELSIF (scada_manual_sp_cdeg < -5500) OR (scada_manual_sp_cdeg > 5500) THEN
          cmd_reject_code := 1; (* OutOfLimits *)
        ELSE
          manual_sp_cdeg := scada_manual_sp_cdeg;
          manual_move_en := TRUE;
        END_IF;

      4: (* MANUAL_STOP *)
        IF esc_active THEN
          esc_active := FALSE;
        ELSIF cur_state = 4 THEN
          manual_move_en := FALSE;
          motor_active := FALSE;
        ELSE
          cmd_reject_code := 4; (* NotInManual *)
        END_IF;

      5: (* MANUAL_WIND_STOW_ON *)
        IF cur_state = 5 THEN
          cmd_reject_code := 3; (* BlockedByFault *)
        ELSE
          manual_stow_latched := TRUE;
        END_IF;

      6: (* MANUAL_WIND_STOW_OFF *)
        manual_stow_latched := FALSE;

      7: (* FAULT_RESET *)
        IF any_crit_active THEN
          cmd_reject_code := 5; (* FaultStillActive *)
        ELSE
          latched_mask := 0;
          esc_active := FALSE;
          frozen_ms := 0;
          overcurr_ms := 0;
          incl_oor_ms := 0;
          IF cur_state = 5 THEN
            cur_state := 0; (* Re-verify safely via START *)
            startup_ok_ms := 0;
          END_IF;
        END_IF;

      8: (* ALARM_ACK *)
        unack_mask := 0;

      9: (* LIMIT_ESCAPE: only in FAULT, with exactly one limit switch as the active critical
            fault, the inclinometer agreeing that the row is on that side (>= 50 deg), and the
            limit alarm already acknowledged (cmd 8). The ACK is the operator confirmation. *)
        IF NOT esc_active THEN
          IF (cur_state = 5) AND (crit_mask = 16) AND (plant_incl_cdeg >= 5000)
             AND (((unack_mask / 16) MOD 2) = 0) THEN
            esc_dir := -1;
            esc_mask := 16;
            esc_active := TRUE;
          ELSIF (cur_state = 5) AND (crit_mask = 8) AND (plant_incl_cdeg <= -5000)
             AND (((unack_mask / 8) MOD 2) = 0) THEN
            esc_dir := 1;
            esc_mask := 8;
            esc_active := TRUE;
          ELSE
            cmd_reject_code := 7; (* EscapeNotAllowed *)
          END_IF;
          esc_ms := 0;
          esc_ref_cdeg := plc_incl_filt_cdeg;
        END_IF;

      ELSE
        cmd_reject_code := 6; (* UnknownCmd *)
    END_CASE;

    IF cmd_reject_code <> 0 THEN
      a_cmd_rej := TRUE;
    END_IF;
    plc_cmd_ack_seq := scada_cmd_seq;
  END_IF;

  (* ======================================================================== *)
  (* 5. STATE MACHINE TRANSITIONS (STRICT SAFETY PRIORITY)                    *)
  (* ======================================================================== *)
  IF any_crit_active OR (latched_mask <> 0) THEN
    (* Priority 1: FAULT *)
    cur_state := 5;
    startup_ok_ms := 0;
    manual_move_en := FALSE;

  ELSIF cur_state = 0 THEN
    (* Priority 3: START self-check (2.0 s wall-clock with healthy sensors & plant HB) *)
    IF plant_comm_ok AND (plant_incl_cdeg >= -6500) AND (plant_incl_cdeg <= 6500) AND (NOT f_lim_east) AND (NOT f_lim_west) THEN
      IF startup_ok_ms < 2000 THEN
        startup_ok_ms := startup_ok_ms + dt_wall_ms;
      END_IF;
      IF startup_ok_ms >= 2000 THEN
        (* A restart forgets any running wind wait, so start stowed unless the wind is already calm *)
        IF wind_valid AND (plant_wind_dms >= eff_wind_exit_dms) THEN wind_hold := TRUE; END_IF;
        IF a_wind_high OR a_wind_oor OR wind_hold OR manual_stow_latched THEN
          cur_state := 3; (* WIND_PROTECTION *)
        ELSIF is_day THEN
          cur_state := 2; (* TRACKING *)
        ELSE
          cur_state := 1; (* NIGHT *)
        END_IF;
      END_IF;
    ELSE
      startup_ok_ms := 0;
    END_IF;

  ELSIF a_wind_high OR a_wind_oor OR wind_hold OR manual_stow_latched THEN
    (* Priority 2: WIND_PROTECTION overrides NIGHT, TRACKING, and MANUAL *)
    cur_state := 3;
    manual_move_en := FALSE;

  ELSE
    (* Normal operational states: NIGHT (1), TRACKING (2), WIND_PROT exit (3), MANUAL (4) *)
    CASE cur_state OF
      1: (* NIGHT *)
        IF is_day THEN
          cur_state := 2;
        END_IF;

      2: (* TRACKING *)
        IF NOT is_day THEN
          cur_state := 1;
        END_IF;

      3: (* WIND_PROTECTION exit: wind clear, sensor OK, manual stow OFF *)
        IF is_day THEN
          cur_state := 2;
        ELSE
          cur_state := 1;
        END_IF;

      4: (* MANUAL: stays until SET_AUTO, WIND_PROTECTION, or FAULT *)
        ;

      ELSE
        cur_state := 0;
    END_CASE;
  END_IF;

  (* 5.1 Limit-escape supervision. State stays FAULT. Stops when the row is 2.00 deg clear of the
         release point, after 40 s, on any other critical fault, or if the SCADA goes silent. *)
  IF esc_active THEN
    esc_ms := esc_ms + dt_sim_ms;
    IF crit_mask = esc_mask THEN
      esc_ref_cdeg := plc_incl_filt_cdeg; (* Switch still pressed *)
    END_IF;
    IF (cur_state <> 5) OR a_scada_comm OR (esc_ms >= 40000)
       OR ((crit_mask <> 0) AND (crit_mask <> esc_mask))
       OR ((crit_mask = 0) AND (ABS(plc_incl_filt_cdeg - esc_ref_cdeg) >= 200)) THEN
      esc_active := FALSE;
    END_IF;
  END_IF;

  (* ======================================================================== *)
  (* 6. TARGET SELECTION & DEADBAND / BACKLASH / SOFT-START MOTOR CONTROL     *)
  (* ======================================================================== *)
  CASE cur_state OF
    0: (* START *)
      plc_target_cdeg := plc_incl_filt_cdeg;
    1: (* NIGHT *)
      plc_target_cdeg := eff_stow_cdeg;
    2: (* TRACKING *)
      plc_target_cdeg := table_target_cdeg;
    3: (* WIND_PROTECTION *)
      plc_target_cdeg := eff_stow_cdeg;
    4: (* MANUAL *)
      plc_target_cdeg := manual_sp_cdeg;
    5: (* FAULT *)
      plc_target_cdeg := plc_incl_filt_cdeg;
    ELSE
      plc_target_cdeg := eff_stow_cdeg;
  END_CASE;

  (* Final safety clamp on target angle (REQ-01: +-55.00 deg) *)
  IF plc_target_cdeg < -5500 THEN plc_target_cdeg := -5500; END_IF;
  IF plc_target_cdeg >  5500 THEN plc_target_cdeg :=  5500; END_IF;

  err_cdeg := plc_target_cdeg - plc_incl_filt_cdeg;
  abs_err_cdeg := ABS(err_cdeg);

  (* Direction-reversal pause timer (1.0 s simulated) *)
  IF rev_pause_ms > 0 THEN
    IF rev_pause_ms > dt_sim_ms THEN
      rev_pause_ms := rev_pause_ms - dt_sim_ms;
    ELSE
      rev_pause_ms := 0;
    END_IF;
  END_IF;

  IF esc_active THEN
    (* Limit escape: 30 % drive, fixed direction away from the pressed switch *)
    motor_active := TRUE;
    motor_dir := esc_dir;
    last_move_dir := esc_dir;
    motor_cmd_pm_des := esc_dir * 300;
  ELSIF (cur_state = 0) OR (cur_state = 5) OR ((cur_state = 4) AND (NOT manual_move_en)) THEN
    (* Motor inhibited in START, FAULT, or MANUAL idle *)
    motor_active := FALSE;
    motor_dir := 0;
    motor_cmd_pm_des := 0;
  ELSE
    (* Hysteresis deadband: engage at >= db_enter_now_cdeg, release at <= eff_db_exit_cdeg *)
    (* 0.80 deg outside TRACKING, so night and wind stow stay within +-1.0 deg (REQ-06, REQ-07) *)
    IF cur_state = 2 THEN db_enter_now_cdeg := eff_db_enter_cdeg; ELSE db_enter_now_cdeg := 80; END_IF;

    (* TRACKING: the row stops about 0.75 deg ahead of the target. Near horizontal, gravity changes side and
       the stopped row slides up to 0.40 deg more across the backlash: 1.15 deg ahead, beyond the start threshold.
       Reversing would start a cycle, so wait while the target keeps coming (up to 1.30 deg ahead). *)
    IF ((last_move_dir = 1) AND (plc_target_cdeg > tgt_ref_cdeg)) OR ((last_move_dir = -1) AND (plc_target_cdeg < tgt_ref_cdeg)) THEN
      tgt_ref_cdeg := plc_target_cdeg;
    END_IF;
    row_is_ahead := (cur_state = 2) AND (abs_err_cdeg < 130) AND (plc_target_cdeg = tgt_ref_cdeg)
                    AND (((last_move_dir = 1) AND (err_cdeg < 0)) OR ((last_move_dir = -1) AND (err_cdeg > 0)));
    IF NOT motor_active THEN
      IF (NOT row_is_ahead) AND (abs_err_cdeg >= db_enter_now_cdeg) AND (rev_pause_ms = 0) THEN
        IF err_cdeg > 0 THEN
          IF (last_move_dir = -1) AND (rev_pause_ms = 0) THEN
            (* Brief backlash-settling pause on direction reversal *)
            last_move_dir := 1;
            rev_pause_ms := 1000;
          ELSE
            motor_active := TRUE;
            motor_dir := 1;
            last_move_dir := 1;
          END_IF;
        ELSE
          IF (last_move_dir = 1) AND (rev_pause_ms = 0) THEN
            last_move_dir := -1;
            rev_pause_ms := 1000;
          ELSE
            motor_active := TRUE;
            motor_dir := -1;
            last_move_dir := -1;
          END_IF;
        END_IF;
      END_IF;
    ELSE
      (* In TRACKING, stop ahead of the target: 0.50 deg plus about 0.25 deg of sensor lag, filter and ramp.
         Each move covers about 1.8 deg. In NIGHT / WIND_PROTECTION / MANUAL, stop within +-0.15 deg. *)
      IF cur_state = 2 THEN
        IF (motor_dir = 1) AND ((plc_incl_filt_cdeg >= plc_target_cdeg + eff_lead_cdeg) OR (plc_incl_filt_cdeg >= 5485)) THEN
          motor_active := FALSE;
          motor_dir := 0;
        ELSIF (motor_dir = -1) AND ((plc_incl_filt_cdeg <= plc_target_cdeg - eff_lead_cdeg) OR (plc_incl_filt_cdeg <= -5485)) THEN
          motor_active := FALSE;
          motor_dir := 0;
        END_IF;
      ELSE
        IF (abs_err_cdeg <= eff_db_exit_cdeg)
           OR ((motor_dir = 1) AND (err_cdeg < -eff_db_exit_cdeg))
           OR ((motor_dir = -1) AND (err_cdeg > eff_db_exit_cdeg)) THEN
          motor_active := FALSE;
          motor_dir := 0;
        END_IF;
      END_IF;
    END_IF;

    (* Software travel-limit interlock on motor direction *)
    IF (motor_dir = -1) AND (plc_incl_filt_cdeg <= -5500) THEN
      motor_active := FALSE;
      motor_dir := 0;
    END_IF;
    IF (motor_dir = 1) AND (plc_incl_filt_cdeg >= 5500) THEN
      motor_active := FALSE;
      motor_dir := 0;
    END_IF;

    motor_cmd_pm_des := motor_dir * 1000;
  END_IF;

  (* Count daily motor starts (rising edge of motor_active) *)
  IF motor_active AND (NOT prev_motor_active) THEN
    IF daily_starts < 30000 THEN
      daily_starts := daily_starts + 1;
    END_IF;
  END_IF;
  IF prev_motor_active AND (NOT motor_active) THEN tgt_ref_cdeg := plc_target_cdeg; END_IF;
  prev_motor_active := motor_active;

  (* Soft-start / soft-stop ramp (0.5 s physical time = 100 * eff_accel pm/scan),
     IMMEDIATE zero cut on FAULT or hard limit *)
  IF eff_accel >= 10 THEN
    ramp_step_pm := 1000;
  ELSE
    ramp_step_pm := DINT_TO_INT(100 * eff_accel);
  END_IF;
  IF (NOT esc_active) AND ((cur_state = 5) OR f_lim_east OR f_lim_west) THEN
    motor_cmd_pm_cur := 0;
  ELSE
    IF motor_cmd_pm_cur < motor_cmd_pm_des THEN
      motor_cmd_pm_cur := motor_cmd_pm_cur + ramp_step_pm;
      IF motor_cmd_pm_cur > motor_cmd_pm_des THEN motor_cmd_pm_cur := motor_cmd_pm_des; END_IF;
    ELSIF motor_cmd_pm_cur > motor_cmd_pm_des THEN
      motor_cmd_pm_cur := motor_cmd_pm_cur - ramp_step_pm;
      IF motor_cmd_pm_cur < motor_cmd_pm_des THEN motor_cmd_pm_cur := motor_cmd_pm_des; END_IF;
    END_IF;
  END_IF;

  (* ======================================================================== *)
  (* 7. ALARM BOOKKEEPING, TIMESTAMPS & OUTPUT REGISTERS                      *)
  (* ======================================================================== *)
  active_mask := crit_mask;
  IF a_wind_oor   THEN active_mask := active_mask + 64;  END_IF;
  IF a_wind_high  THEN active_mask := active_mask + 128; END_IF;
  IF a_scada_comm THEN active_mask := active_mask + 256; END_IF;
  IF a_cmd_rej    THEN active_mask := active_mask + 512; END_IF;

  (* Cause of the last event. Written from low to high priority, so the most critical one stays. While a
     critical fault is latched the cause is kept until the reset (first fault wins). *)
  IF active_mask <> prev_active_mask THEN
    IF latched_before = 0 THEN
      IF a_cmd_rej AND (((prev_active_mask / 512) MOD 2) = 0) THEN last_fault_code := 10; last_fault_dmin := dmin_clamped; END_IF;
      IF a_scada_comm AND (((prev_active_mask / 256) MOD 2) = 0) THEN last_fault_code := 9; last_fault_dmin := dmin_clamped; END_IF;
      IF a_wind_high AND (((prev_active_mask / 128) MOD 2) = 0) THEN last_fault_code := 8; last_fault_dmin := dmin_clamped; END_IF;
      IF a_wind_oor AND (((prev_active_mask / 64) MOD 2) = 0) THEN last_fault_code := 7; last_fault_dmin := dmin_clamped; END_IF;
      IF f_plant_comm AND (((prev_active_mask / 32) MOD 2) = 0) THEN last_fault_code := 6; last_fault_dmin := dmin_clamped; END_IF;
      IF f_lim_west AND (((prev_active_mask / 16) MOD 2) = 0) THEN last_fault_code := 5; last_fault_dmin := dmin_clamped; END_IF;
      IF f_lim_east AND (((prev_active_mask / 8) MOD 2) = 0) THEN last_fault_code := 4; last_fault_dmin := dmin_clamped; END_IF;
      IF f_incl_frozen AND (((prev_active_mask / 4) MOD 2) = 0) THEN last_fault_code := 3; last_fault_dmin := dmin_clamped; END_IF;
      IF f_incl_oor AND (((prev_active_mask / 2) MOD 2) = 0) THEN last_fault_code := 2; last_fault_dmin := dmin_clamped; END_IF;
      IF f_overcurr AND ((prev_active_mask MOD 2) = 0) THEN last_fault_code := 1; last_fault_dmin := dmin_clamped; END_IF;
    END_IF;
    (* Mark only newly raised bits as unacknowledged, so an ACK is not undone by another alarm *)
    IF f_overcurr    AND ((prev_active_mask MOD 2) = 0) AND ((unack_mask MOD 2) = 0)         THEN unack_mask := unack_mask + 1;   END_IF;
    IF f_incl_oor    AND (((prev_active_mask / 2) MOD 2) = 0) AND (((unack_mask / 2) MOD 2) = 0)   THEN unack_mask := unack_mask + 2;   END_IF;
    IF f_incl_frozen AND (((prev_active_mask / 4) MOD 2) = 0) AND (((unack_mask / 4) MOD 2) = 0)   THEN unack_mask := unack_mask + 4;   END_IF;
    IF f_lim_east    AND (((prev_active_mask / 8) MOD 2) = 0) AND (((unack_mask / 8) MOD 2) = 0)   THEN unack_mask := unack_mask + 8;   END_IF;
    IF f_lim_west    AND (((prev_active_mask / 16) MOD 2) = 0) AND (((unack_mask / 16) MOD 2) = 0)  THEN unack_mask := unack_mask + 16;  END_IF;
    IF f_plant_comm  AND (((prev_active_mask / 32) MOD 2) = 0) AND (((unack_mask / 32) MOD 2) = 0)  THEN unack_mask := unack_mask + 32;  END_IF;
    IF a_wind_oor    AND (((prev_active_mask / 64) MOD 2) = 0) AND (((unack_mask / 64) MOD 2) = 0)  THEN unack_mask := unack_mask + 64;  END_IF;
    IF a_wind_high   AND (((prev_active_mask / 128) MOD 2) = 0) AND (((unack_mask / 128) MOD 2) = 0) THEN unack_mask := unack_mask + 128; END_IF;
    IF a_scada_comm  AND (((prev_active_mask / 256) MOD 2) = 0) AND (((unack_mask / 256) MOD 2) = 0) THEN unack_mask := unack_mask + 256; END_IF;
  END_IF;
  prev_active_mask := active_mask;

  (* Remaining wind-clear dwell seconds *)
  IF a_wind_high OR wind_hold THEN
    dwell_rem_tmp := (eff_wind_dwell_ms - wind_clear_ms) / 1000;
    IF dwell_rem_tmp < 0 THEN dwell_rem_tmp := 0; END_IF;
    plc_wind_dwell_rem_s := DINT_TO_INT(dwell_rem_tmp);
  ELSE
    plc_wind_dwell_rem_s := 0;
  END_IF;

  (* Mode flags bitmask *)
  mode_flags_tmp := 0;
  IF is_day              THEN mode_flags_tmp := mode_flags_tmp + 1;  END_IF;
  IF motor_active        THEN mode_flags_tmp := mode_flags_tmp + 2;  END_IF;
  IF rev_pause_ms > 0    THEN mode_flags_tmp := mode_flags_tmp + 4;  END_IF;
  IF manual_stow_latched THEN mode_flags_tmp := mode_flags_tmp + 8;  END_IF;
  IF plant_comm_ok       THEN mode_flags_tmp := mode_flags_tmp + 16; END_IF;
  IF scada_comm_ok       THEN mode_flags_tmp := mode_flags_tmp + 32; END_IF;
  IF startup_ok_ms >= 2000 THEN mode_flags_tmp := mode_flags_tmp + 64; END_IF;
  IF esc_active          THEN mode_flags_tmp := mode_flags_tmp + 128; END_IF;

  (* Heartbeat counter *)
  hb_counter := hb_counter + 1;
  IF hb_counter >= 30000 THEN hb_counter := 0; END_IF;

  (* Write outputs *)
  plc_state           := cur_state;
  plc_motor_cmd_pm    := motor_cmd_pm_cur;
  plc_error_cdeg      := err_cdeg;
  plc_motor_starts    := daily_starts;
  plc_active_alarms   := active_mask;
  plc_latched_faults  := latched_mask;
  plc_unack_alarms    := unack_mask;
  plc_last_fault_code := last_fault_code;
  plc_last_fault_dmin := last_fault_dmin;
  plc_cmd_reject_code := cmd_reject_code;
  plc_mode_flags      := mode_flags_tmp;
  plc_heartbeat       := hb_counter;
  plc_cfg_status      := cfg_status;
  plc_plant_hb_echo   := prev_plant_hb;
END_PROGRAM
"""

    st_path = PLC_DIR / "pous" / "programs" / "main.st"
    st_path.parent.mkdir(parents=True, exist_ok=True)
    st_path.write_text(st_code, encoding="utf-8")
    return st_path


def main() -> None:
    write_openplc_configs()
    st_path = generate_main_st()
    print(f"Generated OpenPLC v4 config and {st_path} ({st_path.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
