PROGRAM main
  VAR
    (* E0.2 minimal button -> light test *)
    btn_in AT %QX0.0 : BOOL;
    light_out AT %QX0.1 : BOOL;

    (* E0.3 Simulink <-> PLC <-> SCADA communication test *)
    sim_in AT %MW0 : INT;
    plc_out AT %MW1 : INT;
    scada_cmd AT %MW2 : INT;
    cmd_to_sim AT %MW3 : INT;
    plc_heartbeat AT %MW4 : INT;
    scan_divider : INT := 0;
  END_VAR

  (* E0.2: button turns on light *)
  light_out := btn_in;

  (* E0.3: modify value from Simulink, echo SCADA order back to Simulink *)
  plc_out := sim_in + 100 + scada_cmd;
  cmd_to_sim := scada_cmd;

  (* Heartbeat counter: increments every 50 ms scan, wraps at 30000 *)
  scan_divider := scan_divider + 1;
  IF scan_divider >= 30000 THEN
    scan_divider := 0;
  END_IF;
  plc_heartbeat := scan_divider;
END_PROGRAM
