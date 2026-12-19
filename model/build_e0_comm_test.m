% build_e0_comm_test.m
% Builds model/e0_comm_test.slx for Task E0.3 (Simulink <-> OpenPLC <-> FUXA)

mdl = 'e0_comm_test';
modelDir = fileparts(mfilename('fullpath'));
addpath(modelDir);

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
mdlPath = fullfile(modelDir, [mdl '.slx']);
if exist(mdlPath, 'file')
    delete(mdlPath);
end

new_system(mdl);
load_system(mdl);

% Discrete fixed-step solver, 0.2 s step, 5 s duration, paced at 1x real time
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '0.2', 'StopTime', '5.0', ...
    'EnablePacing', 'on', 'PacingRate', '1');

% Input ramp: sends changing integer from Simulink to PLC (%MW0)
add_block('simulink/Sources/Ramp', [mdl '/Sim_In_Ramp'], ...
    'Slope', '100', 'InitialOutput', '1000', ...
    'Position', [40 110 90 140]);

% MATLAB System block wrapping MATLAB Industrial Communication Toolbox modbus()
add_block('simulink/User-Defined Functions/MATLAB System', [mdl '/OpenPLC_Modbus'], ...
    'System', 'OpenPLCModbusTestBlock', ...
    'SimulateUsing', 'Interpreted execution', ...
    'Position', [170 85 330 165]);

% Outports to log plc_out, cmd_to_sim, plc_heartbeat
add_block('simulink/Sinks/Out1', [mdl '/plc_out'], 'Position', [420 85 450 105]);
add_block('simulink/Sinks/Out1', [mdl '/cmd_to_sim'], 'Position', [420 118 450 138]);
add_block('simulink/Sinks/Out1', [mdl '/plc_heartbeat'], 'Position', [420 150 450 170]);

add_line(mdl, 'Sim_In_Ramp/1', 'OpenPLC_Modbus/1');
add_line(mdl, 'OpenPLC_Modbus/1', 'plc_out/1');
add_line(mdl, 'OpenPLC_Modbus/2', 'cmd_to_sim/1');
add_line(mdl, 'OpenPLC_Modbus/3', 'plc_heartbeat/1');

save_system(mdl, mdlPath);
fprintf('Saved Simulink model: %s\n', mdlPath);
