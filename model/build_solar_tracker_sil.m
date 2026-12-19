% build_solar_tracker_sil.m
% Builds the integrated closed-loop Software-in-the-Loop Simulink model:
%   model/solar_tracker_sil.slx
% Connects tracker_plant.slx (Model Reference) <-> OpenPLC Runtime v4 (Modbus TCP) <-> FUXA SCADA.

mdl = 'solar_tracker_sil';
modelDir = fileparts(mfilename('fullpath'));
addpath(modelDir);

% Ensure tracker_plant.slx and p exist
p = tracker_params();
assignin('base', 'p', p);
if ~evalin('base', 'exist(''theta_init_deg'', ''var'')')
    assignin('base', 'theta_init_deg', 0.0);
end
if ~exist(fullfile(modelDir, 'tracker_plant.slx'), 'file')
    run(fullfile(modelDir, 'build_tracker_plant.m'));
end

% Default workspace SiL scenario controls (overridable before sim())
if ~evalin('base', 'exist(''sil_start_min'', ''var'')'),  assignin('base', 'sil_start_min', 435.0); end
if ~evalin('base', 'exist(''sil_day_sel'', ''var'')'),    assignin('base', 'sil_day_sel', 0); end
if ~evalin('base', 'exist(''sil_slope_mode'', ''var'')'), assignin('base', 'sil_slope_mode', 1); end
if ~evalin('base', 'exist(''sil_accel_x'', ''var'')'),    assignin('base', 'sil_accel_x', 1); end
if ~evalin('base', 'exist(''sil_comm_dt'', ''var'')'),    assignin('base', 'sil_comm_dt', 0.25); end

if bdIsLoaded(mdl), close_system(mdl, 0); end
mdlPath = fullfile(modelDir, [mdl '.slx']);
if exist(mdlPath, 'file'), delete(mdlPath); end

new_system(mdl);
load_system(mdl);

set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', 'p.sim.dt', ...
    'StopTime', '60.0', ...
    'EnablePacing', 'on', ...
    'PacingRate', '1');

% External disturbance & fault injection Inports (or defaults via Constant if unconnected)
inNames = {'wind_speed', 'wind_dir', 'motor_jam', 'incl_fault_mode', 'wind_fault_mode', 'limit_fault_mode', 'hb_enable'};
inDefs  = {'2.0', '1.0', '0.0', '0.0', '0.0', '0.0', '1.0'};
for k = 1:numel(inNames)
    y = 70 + (k-1)*55;
    add_block('simulink/Sources/In1', [mdl '/' inNames{k}], 'Position', [30, y, 60, y+18]);
end

% Plant Model Reference (tracker_plant.slx)
add_block('simulink/Ports & Subsystems/Model', [mdl '/Tracker_Plant'], ...
    'ModelName', 'tracker_plant', ...
    'Position', [240, 60, 440, 390]);

% Rate Transition blocks to sample plant sensors at discrete Modbus comm rate sil_comm_dt
rtNames = {'RT_incl', 'RT_wind', 'RT_curr', 'RT_limE', 'RT_limW', 'RT_hb'};
for k = 1:numel(rtNames)
    y = 80 + (k-1)*45;
    add_block('simulink/Signal Attributes/Rate Transition', [mdl '/' rtNames{k}], ...
        'OutPortSampleTime', 'sil_comm_dt', ...
        'Position', [520, y, 560, y+26]);
end

% OpenPLC Modbus TCP Bridge (MATLAB System block; Interpreted execution enforced by getSimulateUsingImpl)
add_block('simulink/User-Defined Functions/MATLAB System', [mdl '/OpenPLC_Bridge'], ...
    'System', 'OpenPLCPlantBridge', ...
    'DaySel', 'sil_day_sel', ...
    'AccelX', 'sil_accel_x', ...
    'SlopeMode', 'sil_slope_mode', ...
    'StartMin', 'sil_start_min', ...
    'CommStepSec', 'sil_comm_dt', ...
    'Position', [640, 80, 840, 340]);

% Zero-order hold + 1-step Unit Delay on u_cmd to break any algebraic loop cleanly
add_block('simulink/Discrete/Unit Delay', [mdl '/Cmd_Delay'], ...
    'InitialCondition', '0', ...
    'SampleTime', 'sil_comm_dt', ...
    'Position', [690, 420, 730, 455]);
add_block('simulink/Signal Attributes/Rate Transition', [mdl '/RT_ucmd'], ...
    'OutPortSampleTime', 'p.sim.dt', ...
    'Position', [150, 420, 190, 455]);

% Outports for logging & Scope inspection
outNames = {'theta_real_deg', 'incl_meas_deg', 'plc_target_deg', 'plc_state', ...
            'u_cmd', 'I_real_A', 'P_elec_W', 'plc_alarms', 'plc_starts'};
for k = 1:numel(outNames)
    y = 40 + (k-1)*46;
    add_block('simulink/Sinks/Out1', [mdl '/' outNames{k}], 'Position', [960, y, 990, y+18]);
end

% Wire disturbances & fault switches -> Tracker_Plant (ports 2..7)
add_line(mdl, 'wind_speed/1',       'Tracker_Plant/2');
add_line(mdl, 'wind_dir/1',         'Tracker_Plant/3');
add_line(mdl, 'motor_jam/1',        'Tracker_Plant/4');
add_line(mdl, 'incl_fault_mode/1',  'Tracker_Plant/5');
add_line(mdl, 'wind_fault_mode/1',  'Tracker_Plant/6');
add_line(mdl, 'limit_fault_mode/1', 'Tracker_Plant/7');

% Wire Tracker_Plant sensors (ports 2..6) -> Rate Transitions -> OpenPLC_Bridge
add_line(mdl, 'Tracker_Plant/2', 'RT_incl/1');  % incl_meas_deg
add_line(mdl, 'Tracker_Plant/3', 'RT_wind/1');  % wind_meas_ms
add_line(mdl, 'Tracker_Plant/4', 'RT_curr/1');  % curr_meas_a
add_line(mdl, 'Tracker_Plant/5', 'RT_limE/1');  % limit_east
add_line(mdl, 'Tracker_Plant/6', 'RT_limW/1');  % limit_west
add_line(mdl, 'hb_enable/1',     'RT_hb/1');

add_line(mdl, 'RT_incl/1', 'OpenPLC_Bridge/1');
add_line(mdl, 'RT_wind/1', 'OpenPLC_Bridge/2');
add_line(mdl, 'RT_curr/1', 'OpenPLC_Bridge/3');
add_line(mdl, 'RT_limE/1', 'OpenPLC_Bridge/4');
add_line(mdl, 'RT_limW/1', 'OpenPLC_Bridge/5');
add_line(mdl, 'RT_hb/1',   'OpenPLC_Bridge/6');

% Feedback loop: OpenPLC u_cmd -> Unit Delay -> Rate Transition -> Tracker_Plant/1
add_line(mdl, 'OpenPLC_Bridge/1', 'Cmd_Delay/1');
add_line(mdl, 'Cmd_Delay/1',      'RT_ucmd/1');
add_line(mdl, 'RT_ucmd/1',        'Tracker_Plant/1');

% Logging Outports
add_line(mdl, 'Tracker_Plant/1',  'theta_real_deg/1');
add_line(mdl, 'Tracker_Plant/2',  'incl_meas_deg/1');
add_line(mdl, 'OpenPLC_Bridge/3', 'plc_target_deg/1');
add_line(mdl, 'OpenPLC_Bridge/2', 'plc_state/1');
add_line(mdl, 'Cmd_Delay/1',      'u_cmd/1');
add_line(mdl, 'Tracker_Plant/10', 'I_real_A/1');
add_line(mdl, 'Tracker_Plant/9',  'P_elec_W/1');
add_line(mdl, 'OpenPLC_Bridge/4', 'plc_alarms/1');
add_line(mdl, 'OpenPLC_Bridge/5', 'plc_starts/1');

save_system(mdl, mdlPath);
fprintf('Saved closed-loop SiL Simulink model: %s\n', mdlPath);
