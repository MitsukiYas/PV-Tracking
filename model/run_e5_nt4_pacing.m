function run_e5_nt4_pacing(window, speeds, host)
% RUN_E5_NT4_PACING  Task E5.2 NT-04: does Simulink with the PLC give the same result when it runs faster?
%
%   run_e5_nt4_pacing                       10 min from 10:00, 1x against up to 20x, 60x and 120x (twice), about 17 min
%   run_e5_nt4_pacing('morning')            20 min from 08:00, the fastest target of the day
%   run_e5_nt4_pacing('day')                a full day at up to 120x (there is no 1x reference: it would take a day)
%   run_e5_nt4_pacing('tracking', [1 60])   only these speeds; the first one is the reference
%
% The speed is the longest step while the motor is off, in PLC scans of 0.05 s. While it is on, model and PLC
% always exchange data every 0.05 s, and their clocks advance together (see OpenPLCPlantBridge.m). So the average
% speed is lower than the nominal one, and it is saved too. REQ-17: RMS difference <= 0.50 deg.
% Saves tests/e5_nt4_<window>.json and .csv.

if nargin < 1, window = 'tracking'; end
if nargin < 2, speeds = [1 20 60 120 120]; if strcmp(window, 'day'), speeds = 120; end, end
if nargin < 3, host = '127.0.0.1'; end
switch window
    case 'tracking', t0_min = 600.0; t_stop = 600.0;  th0_deg = -35.0;   % the target is about -29.8 deg
    case 'morning',  t0_min = 480.0; t_stop = 1200.0; th0_deg = -32.0;   % end of backtracking, up to 2.9 deg/min
    case 'day',      t0_min = 0.0;   t_stop = 86400.0; th0_deg = 0.0;
    otherwise, error('Unknown window %s', window);
end
day = 0; slope = 1;   % 20 March, +10 deg

repo_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(repo_root, 'model'));
assignin('base', 'p', tracker_params());
mdl = 'solar_tracker_sil';
load_system(fullfile(repo_root, 'model', [mdl '.slx']));
cleanup = onCleanup(@() close_system(mdl, 0));
set_param([mdl '/OpenPLC_Bridge'], 'Host', host);

assignin('base', 'theta_init_deg', th0_deg);
assignin('base', 'sil_start_min',  t0_min);
assignin('base', 'sil_day_sel',    day);
assignin('base', 'sil_slope_mode', slope);
assignin('base', 'sil_comm_dt',    0.05);
% External inputs: [t, wind_speed, wind_dir, motor_jam, incl_fault, wind_fault, limit_fault, hb_enable]
assignin('base', 'u_ds', [0 2.0 1.0 0 0 0 0 1; t_stop 2.0 1.0 0 0 0 0 1]);

m = modbus('tcpip', host, 502);
m.Timeout = 2;
is_day = strcmp(window, 'day');
t_grid = (0:0.5:t_stop)';
n = numel(speeds);
th = zeros(numel(t_grid), n);
runs = struct('speed', num2cell(speeds));
for k = 1:n
    fprintf('NT-04 %s: up to %dx, %g s simulated...\n', window, speeds(k), t_stop);
    reset_plc_for_nt4(m, t0_min, day, slope);
    assignin('base', 'sil_accel_x', speeds(k));
    set_param(mdl, 'StopTime', num2str(t_stop), 'EnablePacing', 'off', 'Decimation', num2str(10^double(is_day)), ...
        'LoadExternalInput', 'on', 'ExternalInput', 'u_ds');
    t_w = tic;
    out = sim(mdl);
    wall = toc(t_w);
    get = @(i) out.yout.getElement(i).Values;
    y = get(1); state = get(4).Data; u = abs(squeeze(get(5).Data)) > 0.01; tg = get(3);
    th(:, k) = interp1(y.Time, y.Data, t_grid, 'linear', 'extrap');
    target = interp1(tg.Time, squeeze(tg.Data), t_grid, 'previous', 'extrap');
    alarms = get(8).Data;
    bad = find(state(3:end) ~= 2 & ~(is_day & state(3:end) == 1), 1) + 2;
    assert(isempty(bad), 'The PLC left normal operation at %.2f s: state %d, alarms %d. Run not valid', get(4).Time(bad), state(bad), alarms(bad));
    d = th(:, k) - th(:, 1);
    late = t_grid > 60;
    if is_day                                    % after the first 3 min of tracking, as in the Python runs
        st = interp1(get(4).Time, double(squeeze(state)), t_grid, 'previous', 'extrap');
        first = t_grid(find(st == 2, 1));
        late = st == 2 & t_grid > first + 180;
    end
    runs(k).wall_s = round(wall, 1);
    runs(k).average_speed = round(t_stop / wall, 2);
    runs(k).starts = sum(diff([0; u(:)]) == 1);
    runs(k).end_angle_deg = round(th(end, k), 3);
    runs(k).max_error_to_target_deg = round(max(abs(th(late, k) - target(late))), 3);
    runs(k).rms_error_to_target_deg = round(sqrt(mean((th(late, k) - target(late)).^2)), 3);
    runs(k).rms_diff_deg = round(sqrt(mean(d.^2)), 4);
    runs(k).max_diff_deg = round(max(abs(d)), 4);
    runs(k).passed = runs(k).rms_diff_deg <= 0.50;
    disp(runs(k));
end
clear m;
if n == 1, runs = rmfield(runs, {'rms_diff_deg', 'max_diff_deg', 'passed'}); end   % nothing to compare with
res = struct('window', window, 'start_min', t0_min, 'sim_duration_s', t_stop, 'start_angle_deg', th0_deg, 'runs', runs);
base = fullfile(repo_root, 'tests', ['e5_nt4_' window]);
fid = fopen([base '.json'], 'w');
fprintf(fid, '%s\n', jsonencode(res, 'PrettyPrint', true));
fclose(fid);
names = [{'t_s'}, arrayfun(@(k) sprintf('theta_%dx_run%d_deg', speeds(k), sum(speeds(1:k) == speeds(k))), 1:n, 'UniformOutput', false)];
keep = 1:(1 + 19 * is_day):numel(t_grid);   % every 10 s for a full day
writetable(array2table([t_grid(keep) round(th(keep, :), 3)], 'VariableNames', names), [base '.csv']);
end

function reset_plc_for_nt4(m, t_min, day, slope)
    % Leave the PLC in TRACKING with default settings and no wind wait pending (addresses are 1-based)
    write(m, 'holdingregs', 15, [0, 105, 140, 110, 180, 600], 'int16');
    write(m, 'holdingregs', 41, 0, 'int16');   % free-running clock for the 600 s wait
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
        if any(double(read(m, 'holdingregs', 21, 1, 'int16')) == [1 2]), break; end
    end
    assert(any(double(read(m, 'holdingregs', 21, 1, 'int16')) == [1 2]), 'PLC is not in NIGHT or TRACKING');
    % The PLC remembers the direction of its last move (it pauses 1 s before reversing). Make it the same in every run
    for k = 1:30, feed(on_target - 200, 1); end
    for k = 1:14, feed(on_target + 70, 1); end
    for k = 1:8, feed(on_target, 1); end
    assert(double(read(m, 'holdingregs', 22, 1, 'int16')) == 0, 'The motor did not stop');
    write(m, 'holdingregs', 41, 1, 'int16');   % the clock stops here, with the motor off, while Simulink compiles

    function feed(incl_cdeg, accel)
        hb = mod(hb, 29000) + 1;
        write(m, 'holdingregs', 1, [incl_cdeg, 20 + mod(hb, 2), 2, 0, round(t_min * 10), day, accel, hb, slope, 0], 'int16');
        pause(0.055);
    end

    function command(code)
        seq = mod(double(read(m, 'holdingregs', 12, 1, 'int16')) + 1, 29000) + 1;
        write(m, 'holdingregs', 11, [code, seq], 'int16');
        feed(0, 1); feed(0, 1);
    end
end
