% RUN_E5_NT4_PACING  Task E5.2 NT-04: Closed-loop 1x vs 5x SiL pacing verification.
%
% Runs model/solar_tracker_sil.slx in closed loop with live OpenPLC Runtime v4
% during active TRACKING (10:00 AM, Mar 20, +10 deg slope, starting from -35 deg
% toward -29.8 deg target so the tracker executes a real active slew + lead-step stop)
% at both 1x real time and 5x accelerated pacing.
% Saves tests/e5_nt4_pacing.json verifying REQ-17 (RMS difference <= 0.50 deg).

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
t_stop  = 20.0;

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

% --- Run 1x Real Time ---
fprintf('NT-04: Running solar_tracker_sil.slx at 1x real time (20 s sim)...\n');
reset_plc_for_nt4(m, th0_deg, t0_min);
assignin('base', 'sil_accel_x', 1);
assignin('base', 'sil_comm_dt', 0.05);
set_param(mdl, 'StopTime', num2str(t_stop), 'EnablePacing', 'on', 'PacingRate', '1', ...
    'LoadExternalInput', 'on', 'ExternalInput', 'u_ds');
t_w1 = tic;
out1 = sim(mdl);
wall_1x = toc(t_w1);
t1  = out1.yout.getElement(1).Values.Time;
th1 = out1.yout.getElement(1).Values.Data;
st1 = out1.yout.getElement(4).Values.Data;

% --- Run 5x Accelerated ---
fprintf('NT-04: Running solar_tracker_sil.slx at 5x accelerated (20 s sim)...\n');
reset_plc_for_nt4(m, th0_deg, t0_min);
assignin('base', 'sil_accel_x', 5);
assignin('base', 'sil_comm_dt', 0.25);
set_param(mdl, 'StopTime', num2str(t_stop), 'EnablePacing', 'on', 'PacingRate', '5', ...
    'LoadExternalInput', 'on', 'ExternalInput', 'u_ds');
t_w5 = tic;
out5 = sim(mdl);
wall_5x = toc(t_w5);
t5  = out5.yout.getElement(1).Values.Time;
th5 = out5.yout.getElement(1).Values.Data;
st5 = out5.yout.getElement(4).Values.Data;

clear m;

% Compare on common 0.05 s grid
t_grid = (0:0.05:t_stop)';
th1_g = interp1(t1, th1, t_grid, 'linear', 'extrap');
th5_g = interp1(t5, th5, t_grid, 'linear', 'extrap');
diff_deg = th1_g - th5_g;
rms_diff = sqrt(mean(diff_deg.^2));
max_diff = max(abs(diff_deg));

fprintf('NT-04 Result: 1x wall=%.2fs (%.2f -> %.2f deg, state=%d), 5x wall=%.2fs (%.2f -> %.2f deg, state=%d)\n', ...
    wall_1x, th1(1), th1(end), round(median(st1)), wall_5x, th5(1), th5(end), round(median(st5)));
fprintf('NT-04 Diff: RMS=%.4f deg (REQ-17 <= 0.50 deg), MAX=%.4f deg\n', rms_diff, max_diff);

res = struct( ...
    'sim_duration_s', t_stop, ...
    'start_angle_deg', th0_deg, ...
    'end_angle_1x_deg', round(th1(end), 3), ...
    'end_angle_5x_deg', round(th5(end), 3), ...
    'plc_state_1x', round(median(st1)), ...
    'plc_state_5x', round(median(st5)), ...
    'wall_1x_s', round(wall_1x, 2), ...
    'wall_5x_s', round(wall_5x, 2), ...
    'rms_diff_deg', round(rms_diff, 4), ...
    'max_diff_deg', round(max_diff, 4), ...
    'passed', (rms_diff <= 0.50) && (round(median(st1)) == 2) && (round(median(st5)) == 2) ...
);
fid = fopen(fullfile(repo_root, 'tests', 'e5_nt4_pacing.json'), 'w');
fprintf(fid, '%s\n', jsonencode(res, 'PrettyPrint', true));
fclose(fid);
fprintf('Saved tests/e5_nt4_pacing.json!\n');

function reset_plc_for_nt4(m, th_deg, t_min)
    write(m, 'holdingregs', 15, [0, 120, 140, 110, 180, 10], 'int16');
    for hb = 1:20
        write(m, 'holdingregs', 1, [round(th_deg*100), 20, 2, 0, round(t_min*10), 0, 60, hb, 1], 'int16');
        pause(0.055);
    end
    seq = mod(double(read(m, 'holdingregs', 12, 1, 'int16')) + 1, 29000) + 1;
    write(m, 'holdingregs', 11, [6, seq], 'int16'); pause(0.10);
    seq = seq + 1;
    write(m, 'holdingregs', 11, [7, seq], 'int16'); pause(0.10);
    seq = seq + 1;
    write(m, 'holdingregs', 11, [1, seq], 'int16'); pause(0.10);
    write(m, 'holdingregs', 15, [0, 120, 140, 110, 180, 600], 'int16');
    t0 = tic; hb = 25;
    while toc(t0) < 3.5
        hb = hb + 1;
        write(m, 'holdingregs', 1, [round(th_deg*100), 20, 2, 0, round(t_min*10), 0, 1, hb, 1], 'int16');
        st = double(read(m, 'holdingregs', 21, 1, 'int16'));
        if st == 2, break; end
        pause(0.07);
    end
    for k = 1:8
        hb = hb + 1;
        write(m, 'holdingregs', 1, [round(th_deg*100), 20, 2, 0, round(t_min*10), 0, 1, hb, 1], 'int16');
        pause(0.055);
    end
end
