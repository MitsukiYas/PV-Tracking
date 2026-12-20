% CHECK_PYTHON_SIMULINK_PARITY  Finding 4.1: Numerical equivalence test between
% Simulink (model/tracker_plant.slx) and the Python RK4 plant copy (tests/run_e5_normal_sil.py).
%
% Runs a 120 s deterministic zero-noise trajectory exercising all physics regimes:
%   0..30 s  : Calm wind (2 m/s), u_cmd = +1.0 (West slew through 0.40 deg backlash)
%  30..45 s  : Coast/hold (u_cmd = 0.0) under 20.83 m/s reversing wind (self-locking worm hold)
%  45..100 s : Opposing 18.0 m/s wind (wind_dir = +1), u_cmd = -1.0 (East emergency stow)
% 100..115 s : Mechanical motor jam (motor_jam = 1, u_cmd = +1.0 -> 16.0 A clamp)
% 115..120 s : Stop (u_cmd = 0.0)
%
% Exports tests/e5_simulink_parity_ref.csv for automated comparison against Python RK4.

clearvars;
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_root, 'model'));

p = tracker_params();
% Zero sensor noise for deterministic ODE parity check (keep exact biases/lags/physics)
p.sens.incl_noise_std = 0.0;
p.sens.wind_noise_std = 0.0;
p.sens.curr_noise_std = 0.0;
assignin('base', 'p', p);
assignin('base', 'theta_init_deg', 0.0);

mdl = 'tracker_plant';
if ~bdIsLoaded(mdl)
    load_system(fullfile(repo_root, 'model', [mdl '.slx']));
end

dt = p.sim.dt; % 0.005 s
t_end = 120.0;
t = (0:dt:t_end)';
N = numel(t);

u_cmd = zeros(N, 1);
wind_speed = 2.0 * ones(N, 1);
wind_dir = ones(N, 1);
motor_jam = zeros(N, 1);

u_cmd(t < 30.0) = 1.0;
wind_speed(t >= 30.0 & t < 45.0) = 20.83;
wind_dir(t >= 37.5 & t < 45.0) = -1.0;

u_cmd(t >= 45.0 & t < 100.0) = -1.0;
wind_speed(t >= 45.0 & t < 100.0) = 18.0;
wind_dir(t >= 45.0 & t < 100.0) = 1.0;

u_cmd(t >= 100.0 & t < 115.0) = 1.0;
motor_jam(t >= 100.0 & t < 115.0) = 1.0;
wind_speed(t >= 100.0) = 2.0;

% Inputs: [t, u_cmd, wind_speed, wind_dir, motor_jam, incl_fault, wind_fault, limit_fault]
u_parity = [t, u_cmd, wind_speed, wind_dir, motor_jam, zeros(N, 3)];
assignin('base', 'u_parity', u_parity);

set_param(mdl, 'StopTime', num2str(t_end), 'LoadExternalInput', 'on', 'ExternalInput', 'u_parity');
out = sim(mdl);

t_out = out.yout.getElement(1).Values.Time;
th_deg = out.yout.getElement(1).Values.Data;
incl_deg = out.yout.getElement(2).Values.Data;
p_elec = out.yout.getElement(9).Values.Data;
i_real = out.yout.getElement(10).Values.Data;

% Sample every 0.10 s (1201 points) for clean CSV comparison
idx = 1:20:numel(t_out);
T = table(t_out(idx), th_deg(idx), incl_deg(idx), i_real(idx), p_elec(idx), ...
    'VariableNames', {'t_s', 'theta_real_deg', 'incl_meas_deg', 'I_real_A', 'P_elec_W'});
csv_path = fullfile(repo_root, 'tests', 'e5_simulink_parity_ref.csv');
writetable(T, csv_path);
fprintf('Exported Simulink parity reference (%d rows) -> %s\n', height(T), csv_path);
fprintf('Simulink summary: max_th=%.3f deg, min_th=%.3f deg, peak_I=%.3f A\n', max(th_deg), min(th_deg), max(abs(i_real)));
