% RUN_E5_NT4_PACING  Task E5.2 NT-04: closed-loop pacing comparison at 1x, 5x and 10x.
%
% Runs model/solar_tracker_sil.slx against live OpenPLC Runtime v4 for 10 simulated minutes of
% TRACKING (from 10:00, Mar 20, +10 deg slope, starting at -35 deg, about 5 deg behind the target),
% and compares the 5x and 10x trajectories with the real-time one (REQ-17: RMS <= 0.50 deg).
% Saves tests/e5_nt4_pacing.json and tests/e5_nt4_pacing_traces.csv.

clearvars;
repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_root, 'model'));

p = tracker_params();
assignin('base', 'p', p);

mdl = 'solar_tracker_sil';
if ~bdIsLoaded(mdl)
    load_system(fullfile(repo_root, 'model', [mdl '.slx']));
end

th0_deg = -35.0;   % 10:00 AM (+10 deg slope, Mar 20) table target is ~-29.8 deg -> +5.2 deg active slew!
t0_min  = 600.0;
t_stop  = 600.0;

assignin('base', 'theta_init_deg', th0_deg);
assignin('base', 'sil_start_min',  t0_min);
assignin('base', 'sil_day_sel',    0);
assignin('base', 'sil_slope_mode', 1);

% External inputs: [t, wind_speed, wind_dir, motor_jam, incl_fault, wind_fault, limit_fault, hb_enable]
t_in = [0; t_stop];
u_in = [2.0 1.0 0 0 0 0 1; 2.0 1.0 0 0 0 0 1];
u_ds = [t_in, u_in];
assignin('base', 'u_ds', u_ds);

m = modbus('tcpip', '127.0.0.1', 502);
m.Timeout = 2;

speeds = [1 5 10];
t_grid = (0:0.5:t_stop)';
th = zeros(numel(t_grid), numel(speeds));
wall = zeros(1, numel(speeds));
state = zeros(1, numel(speeds));
moves = zeros(1, numel(speeds));
for k = 1:numel(speeds)
    x = speeds(k);
    fprintf('NT-04: %dx, %g s simulated...\n', x, t_stop);
    reset_plc_for_nt4(m, th0_deg, t0_min);
    assignin('base', 'sil_accel_x', x);
    assignin('base', 'sil_comm_dt', 0.05 * x);   % one exchange per 50 ms PLC scan
    set_param(mdl, 'StopTime', num2str(t_stop), 'EnablePacing', 'on', 'PacingRate', num2str(x), ...
        'LoadExternalInput', 'on', 'ExternalInput', 'u_ds');
    t_w = tic;
    out = sim(mdl);
    wall(k) = toc(t_w);
    y1 = out.yout.getElement(1).Values;
    th(:, k) = interp1(y1.Time, y1.Data, t_grid, 'linear', 'extrap');
    state(k) = round(median(out.yout.getElement(4).Values.Data));
    u = abs(squeeze(out.yout.getElement(5).Values.Data)) > 0.01;
    moves(k) = sum(diff([0; u(:)]) == 1);
    st = out.yout.getElement(4).Values.Data;
    fprintf('  states seen: %s\n', mat2str(unique(st)'));
    assert(state(k) == 2 && all(out.yout.getElement(4).Values.Data(end-10:end) == 2), 'The PLC left TRACKING: run not valid');
    fprintf('  wall %.1f s, %.2f -> %.2f deg, state %d\n', wall(k), th(1, k), th(end, k), state(k));
end
clear m;

rms5  = sqrt(mean((th(:, 2) - th(:, 1)).^2));  max5  = max(abs(th(:, 2) - th(:, 1)));
rms10 = sqrt(mean((th(:, 3) - th(:, 1)).^2));  max10 = max(abs(th(:, 3) - th(:, 1)));
res = struct( ...
    'sim_duration_s', t_stop, 'start_angle_deg', th0_deg, ...
    'end_angle_1x_deg', round(th(end, 1), 3), 'end_angle_5x_deg', round(th(end, 2), 3), 'end_angle_10x_deg', round(th(end, 3), 3), ...
    'plc_state_1x', state(1), 'plc_state_5x', state(2), 'plc_state_10x', state(3), ...
    'wall_1x_s', round(wall(1), 1), 'wall_5x_s', round(wall(2), 1), 'wall_10x_s', round(wall(3), 1), ...
    'starts_1x', moves(1), 'starts_5x', moves(2), 'starts_10x', moves(3), ...
    'rms_diff_5x_deg', round(rms5, 4), 'max_diff_5x_deg', round(max5, 4), 'end_diff_5x_deg', round(abs(th(end, 2) - th(end, 1)), 4), ...
    'rms_diff_10x_deg', round(rms10, 4), 'max_diff_10x_deg', round(max10, 4), 'end_diff_10x_deg', round(abs(th(end, 3) - th(end, 1)), 4), ...
    'passed_5x', rms5 <= 0.50 && all(state(1:2) == 2), 'passed_10x', rms10 <= 0.50 && all(state([1 3]) == 2));
fid = fopen(fullfile(repo_root, 'tests', 'e5_nt4_pacing.json'), 'w');
fprintf(fid, '%s\n', jsonencode(res, 'PrettyPrint', true));
fclose(fid);
writetable(array2table([t_grid round(th, 3)], 'VariableNames', {'t_s', 'theta_1x_deg', 'theta_5x_deg', 'theta_10x_deg'}), ...
    fullfile(repo_root, 'tests', 'e5_nt4_pacing_traces.csv'));
disp(res);

function reset_plc_for_nt4(m, th_deg, t_min)
    % Leave the PLC in TRACKING with default settings and no wind wait pending (addresses are 1-based)
    write(m, 'holdingregs', 15, [0, 105, 140, 110, 180, 600], 'int16');
    hb = 0;
    feed(0, 1); feed(0, 1);
    command(6);
    on_target = double(read(m, 'holdingregs', 37, 1, 'int16'));   % table target, so the motor stays off
    for k = 1:140                                                  % 600 s of calm wind at 120x
        feed(on_target, 120);
        if k > 5 && double(read(m, 'holdingregs', 34, 1, 'int16')) == 0, break; end
    end
    for k = 1:4, feed(on_target, 1); end
    command(7);
    t0 = tic;
    while toc(t0) < 6
        feed(on_target, 1);
        if double(read(m, 'holdingregs', 21, 1, 'int16')) == 2, break; end
    end
    assert(double(read(m, 'holdingregs', 21, 1, 'int16')) == 2, 'PLC is not in TRACKING');
    for k = 1:8, feed(round(th_deg * 100), 1); end

    function feed(incl_cdeg, accel)
        hb = mod(hb, 29000) + 1;
        write(m, 'holdingregs', 1, [incl_cdeg, 20 + mod(hb, 2), 2, 0, round(t_min * 10), 0, accel, hb, 1, 0], 'int16');
        pause(0.055);
    end

    function command(code)
        seq = mod(double(read(m, 'holdingregs', 12, 1, 'int16')) + 1, 29000) + 1;
        write(m, 'holdingregs', 11, [code, seq], 'int16');
        feed(0, 1); feed(0, 1);
    end
end
