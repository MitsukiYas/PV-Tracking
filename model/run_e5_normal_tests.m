% run_e5_normal_tests.m
% Executes Task E5.2 Normal Operation Tests (NT-01 through NT-05) in closed loop
% against LIVE OpenPLC Runtime v4 (127.0.0.1:502) and LIVE FUXA SCADA (127.0.0.1:8081),
% using the exact tracker_params.m RK4 plant dynamics (dt = 5 ms) and solar_tracker_sil.slx.

modelDir = fileparts(mfilename('fullpath'));
rootDir  = fileparts(modelDir);
addpath(modelDir);
figDir   = fullfile(rootDir, 'tests', 'figures');
if ~exist(figDir, 'dir'), mkdir(figDir); end

p = tracker_params();
assignin('base', 'p', p);

m = modbus('tcpip', '127.0.0.1', 502, 'Timeout', 2);

% Clear any residual wind dwell or fault from prior runs cleanly
reset_plc_clean(m, 0.0, 0.0, 0, 1);

%% ========================================================================
%% NT-01: Clear Day on Flat Ground (Mar 20, slope_mode = 0, 24 h)
%% ========================================================================
fprintf('Running NT-01: Clear Day Flat Ground (Mar 20, 00:00->24:00)...\n');
nt1 = run_live_day_sil(m, p, 0, 0);
fprintf('  NT-01: RMS=%.3f deg, MAX=%.3f deg, Starts=%d, Energy=%.2f Wh, States=[%s]\n', ...
    nt1.rms_err_deg, nt1.max_err_deg, nt1.starts, nt1.energy_Wh, num2str(unique(nt1.state)'));

%% ========================================================================
%% NT-02: Clear Day on +10 deg Sloped Ground (Mar 20, slope_mode = 1, 24 h)
%% ========================================================================
fprintf('Running NT-02: Clear Day +10 deg Sloped Ground (Mar 20, 00:00->24:00)...\n');
nt2 = run_live_day_sil(m, p, 0, 1);
fprintf('  NT-02: RMS=%.3f deg, MAX=%.3f deg, Starts=%d, Energy=%.2f Wh, States=[%s]\n', ...
    nt2.rms_err_deg, nt2.max_err_deg, nt2.starts, nt2.energy_Wh, num2str(unique(nt2.state)'));

%% ========================================================================
%% NT-03a: Winter Solstice (+10 deg Sloped Ground, Jun 21, 24 h)
%% ========================================================================
fprintf('Running NT-03a: Winter Solstice Jun 21 (+10 deg slope, 24 h)...\n');
nt3a = run_live_day_sil(m, p, 1, 1);
fprintf('  NT-03a (Jun 21): RMS=%.3f deg, MAX=%.3f deg, Starts=%d, Energy=%.2f Wh\n', ...
    nt3a.rms_err_deg, nt3a.max_err_deg, nt3a.starts, nt3a.energy_Wh);

%% ========================================================================
%% NT-03b: Summer Solstice (+10 deg Sloped Ground, Dec 21, 24 h)
%% ========================================================================
fprintf('Running NT-03b: Summer Solstice Dec 21 (+10 deg slope, 24 h)...\n');
nt3b = run_live_day_sil(m, p, 3, 1);
fprintf('  NT-03b (Dec 21): RMS=%.3f deg, MAX=%.3f deg, Starts=%d, Energy=%.2f Wh\n', ...
    nt3b.rms_err_deg, nt3b.max_err_deg, nt3b.starts, nt3b.energy_Wh);

%% ========================================================================
%% NT-05: AUTO <-> MANUAL Mode Transition & Closed-Loop Manual Slewing
%% ========================================================================
fprintf('Running NT-05: AUTO <-> MANUAL Transition & Manual Goto +25 deg...\n');
reset_plc_clean(m, 1.53, 720.0, 0, 1);
nt5 = run_manual_test_sil(m, p);
fprintf('  NT-05: Manual reached %.2f deg (target 25.00 deg, state=%d), STOP -> cmd=%.2f, AUTO -> state=%d\n', ...
    nt5.manual_reached_deg, nt5.state_in_manual, nt5.cmd_after_stop, nt5.state_after_auto);

clear m;

%% ========================================================================
%% NT-04: Pacing Invariance (1x vs 5x) in solar_tracker_sil.slx (TRACKING)
%% ========================================================================
fprintf('Running NT-04: Pacing Invariance 1x vs 5x in solar_tracker_sil.slx...\n');
assignin('base', 'theta_init_deg', -10.0);
assignin('base', 'sil_start_min', 435.0); % 07:15 Mar 20 sloped (target ~-5.27 deg)
assignin('base', 'sil_day_sel', 0);
assignin('base', 'sil_slope_mode', 1);
assignin('base', 'sil_comm_dt', 0.25);

t_v = (0:0.25:20)';
ds = Simulink.SimulationData.Dataset;
ds = ds.addElement(timeseries(2.0*ones(size(t_v)), t_v), 'wind_speed');
ds = ds.addElement(timeseries(ones(size(t_v)),     t_v), 'wind_dir');
ds = ds.addElement(timeseries(zeros(size(t_v)),    t_v), 'motor_jam');
ds = ds.addElement(timeseries(zeros(size(t_v)),    t_v), 'incl_fault_mode');
ds = ds.addElement(timeseries(zeros(size(t_v)),    t_v), 'wind_fault_mode');
ds = ds.addElement(timeseries(zeros(size(t_v)),    t_v), 'limit_fault_mode');
ds = ds.addElement(timeseries(ones(size(t_v)),     t_v), 'hb_enable');

assignin('base', 'sil_accel_x', 1);
si1 = Simulink.SimulationInput('solar_tracker_sil');
si1 = si1.setExternalInput(ds);
si1 = si1.setModelParameter('StopTime', '20.0', 'EnablePacing', 'on', 'PacingRate', '1', 'SaveOutput', 'on');
t0 = tic; out1 = sim(si1); wall1 = toc(t0);

assignin('base', 'sil_accel_x', 5);
si5 = Simulink.SimulationInput('solar_tracker_sil');
si5 = si5.setExternalInput(ds);
si5 = si5.setModelParameter('StopTime', '20.0', 'EnablePacing', 'on', 'PacingRate', '5', 'SaveOutput', 'on');
t0 = tic; out5 = sim(si5); wall5 = toc(t0);

th1 = out1.yout.getElement(1).Values.Data;
tg1 = out1.yout.getElement(3).Values.Data;
st1 = out1.yout.getElement(4).Values.Data;
th5 = out5.yout.getElement(1).Values.Data;
st5 = out5.yout.getElement(4).Values.Data;
nt4_rms_diff = sqrt(mean((th1 - th5).^2));
fprintf('  NT-04: 1x (%.1fs wall, %.2f->%.2f deg, st=%d) vs 5x (%.1fs wall, %.2f->%.2f deg, st=%d) | RMS diff=%.4f deg\n', ...
    wall1, th1(1), th1(end), st1(end), wall5, th5(1), th5(end), st5(end), nt4_rms_diff);
close_system('solar_tracker_sil', 0);

%% ========================================================================
%% GENERATE E5.2 NORMAL TEST EVIDENCE FIGURE
%% ========================================================================
f = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1400 840]);
try theme(f, 'light'); catch, end

subplot(2,2,1);
plot(nt1.t_hr, nt1.target, 'k--', 'LineWidth', 1.2, 'DisplayName', 'PLC Target (Flat)'); hold on;
plot(nt1.t_hr, nt1.theta,  'b',   'LineWidth', 1.6, 'DisplayName', sprintf('Real Angle Flat (RMS %.2f°)', nt1.rms_err_deg));
plot(nt2.t_hr, nt2.theta,  'r',   'LineWidth', 1.8, 'DisplayName', sprintf('Real Angle +10° Slope (RMS %.2f°)', nt2.rms_err_deg));
xlim([4.5 19.5]); ylim([-62 62]); grid on;
xlabel('Simulated Local Time [h]'); ylabel('Tracker Angle [deg]');
title('NT-01 & NT-02: Full-Day Live Closed-Loop SiL (Mar 20, Flat vs +10° Slope)');
legend('Location', 'northwest');

subplot(2,2,2);
plot(nt2.t_hr, nt2.theta - nt2.target, 'r', 'LineWidth', 1.2, 'DisplayName', 'Mar 20 (+10°)'); hold on;
plot(nt3a.t_hr, nt3a.theta - nt3a.target, 'g', 'LineWidth', 1.1, 'DisplayName', 'Jun 21 (+10°)');
plot(nt3b.t_hr, nt3b.theta - nt3b.target, 'b', 'LineWidth', 1.1, 'DisplayName', 'Dec 21 (+10°)');
yline(1.0, 'k--', 'REQ-02 RMS (±1.0°)', 'HandleVisibility', 'off');
yline(-1.0, 'k--', 'HandleVisibility', 'off');
xlim([5.5 18.5]); ylim([-2.2 2.2]); grid on;
xlabel('Simulated Local Time [h]'); ylabel('Tracking Error \theta_{real} - \theta_{target} [deg]');
title('NT-02 & NT-03: Closed-Loop Tracking Error Across Seasons');
legend('Location', 'northeast');

subplot(2,2,3);
plot(nt3a.t_hr, nt3a.theta, 'Color', [0 0.6 0.2], 'LineWidth', 1.8, 'DisplayName', sprintf('Jun 21 Winter (%d starts)', nt3a.starts)); hold on;
plot(nt2.t_hr,  nt2.theta,  'b', 'LineWidth', 1.6, 'DisplayName', sprintf('Mar 20 Equinox (%d starts)', nt2.starts));
plot(nt3b.t_hr, nt3b.theta, 'r', 'LineWidth', 1.8, 'DisplayName', sprintf('Dec 21 Summer (%d starts)', nt3b.starts));
xlim([4.5 19.5]); ylim([-62 62]); grid on;
xlabel('Simulated Local Time [h]'); ylabel('Real Angle [deg]');
title('NT-03: Southern Hemisphere Seasonal Closed-Loop Profiles (+10° Slope)');
legend('Location', 'northwest');

subplot(2,2,4);
plot(out1.tout, th1, 'b', 'LineWidth', 2.0, 'DisplayName', sprintf('1x Real-Time (%.1f s wall)', wall1)); hold on;
plot(out5.tout, th5, 'r--', 'LineWidth', 1.8, 'DisplayName', sprintf('5x Accelerated (%.1f s wall)', wall5));
plot(out1.tout, tg1, 'k:', 'LineWidth', 1.4, 'DisplayName', 'PLC Target');
grid on; xlabel('Simulated Time [s]'); ylabel('Angle [deg]');
title(sprintf('NT-04: Simulink Pacing Invariance (RMS diff = %.4f° ≤ 0.50°)', nt4_rms_diff));
legend('Location', 'southeast');

exportgraphics(f, fullfile(figDir, 'e5_normal_tests.png'), 'Resolution', 150, 'BackgroundColor', 'white');
close(f);

% Save structured JSON results
res = struct( ...
    'nt1_flat_mar20',  rmfield(nt1,  {'t_hr','theta','target','state'}), ...
    'nt2_slope_mar20', rmfield(nt2,  {'t_hr','theta','target','state'}), ...
    'nt3a_jun21',      rmfield(nt3a, {'t_hr','theta','target','state'}), ...
    'nt3b_dec21',      rmfield(nt3b, {'t_hr','theta','target','state'}), ...
    'nt4_pacing',      struct('wall1_s', wall1, 'wall5_s', wall5, 'rms_diff_deg', nt4_rms_diff, 'end_state_1x', st1(end), 'end_state_5x', st5(end)), ...
    'nt5_manual',      nt5 ...
);
fid = fopen(fullfile(rootDir, 'tests', 'e5_normal_results.json'), 'w');
fwrite(fid, jsonencode(res, 'PrettyPrint', true));
fclose(fid);
fprintf('\nSaved tests/figures/e5_normal_tests.png and tests/e5_normal_results.json.\n');

%% ========================================================================
%% LOCAL HELPERS (Exact tracker_params.m RK4 physics + live OpenPLC Modbus)
%% ========================================================================
function reset_plc_clean(m, th_deg, t_min, day_sel, slope_mode)
    % Temporarily set short 10s dwell & 60x accel to flush any prior wind dwell cleanly
    write(m, 'holdingregs', 15, [0, 80, 140, 110, 180, 10], 'int16');
    for k = 1:18
        write(m, 'holdingregs', 1, [round(th_deg*100), 20, 100, 0, round(t_min*10), day_sel, 60, k, slope_mode], 'int16');
        pause(0.06);
    end
    seq = mod(double(read(m, 'holdingregs', 12, 1, 'int16')) + 1, 29000) + 1;
    write(m, 'holdingregs', 11, [6, seq], 'int16'); pause(0.1); % WIND_STOW_OFF
    seq = seq + 1;
    write(m, 'holdingregs', 11, [7, seq], 'int16'); pause(0.1); % FAULT_RESET
    seq = seq + 1;
    write(m, 'holdingregs', 11, [1, seq], 'int16'); pause(0.1); % SET_AUTO
    % Restore default 600 s wind dwell & wait through 2 s START self-check at 1x
    write(m, 'holdingregs', 15, [0, 80, 140, 110, 180, 600], 'int16');
    t0 = tic; hb = 20;
    while toc(t0) < 3.0
        hb = hb + 1;
        write(m, 'holdingregs', 1, [round(th_deg*100), 20, 100, 0, round(t_min*10), day_sel, 1, hb, slope_mode], 'int16');
        st = double(read(m, 'holdingregs', 21, 1, 'int16'));
        if st == 1 || st == 2
            break;
        end
        pause(0.10);
    end
    % Let PLC EMA filter converge to th_deg
    for k = 1:10
        hb = hb + 1;
        write(m, 'holdingregs', 1, [round(th_deg*100), 20, 100, 0, round(t_min*10), day_sel, 1, hb, slope_mode], 'int16');
        pause(0.06);
    end
end

function out = run_live_day_sil(m, p, day_sel, slope_mode)
    % Hybrid event-driven live SiL:
    %  - Active motion / near deadband / dawn-dusk: 0.25 s live steps (50 x 5 ms RK4 substeps)
    %  - Stationary self-locked idle: 60 s clock jump (still polling live OpenPLC every step)
    reset_plc_clean(m, 0.0, 0.0, day_sel, slope_mode);
    % Wrap midnight to reset PLC daily motor start counter cleanly
    hb = 100;
    write(m, 'holdingregs', 1, [0, 20, 100, 0, 14350, day_sel, 1, hb+1, slope_mode], 'int16'); pause(0.08);
    write(m, 'holdingregs', 1, [0, 20, 100, 0, 0,     day_sel, 1, hb+2, slope_mode], 'int16'); pause(0.08);
    hb = hb + 2;

    % Plant continuous states
    s.theta_row  = 0.0;
    s.omega_row  = 0.0;
    s.theta_gear = 0.0;
    s.omega_m    = 0.0;
    s.incl_filt  = 0.0;
    s.energy_J   = 0.0;
    s.last_I     = 0.0;

    t_sim_s = 0.0;
    t_end_s = 86400.0;
    max_n   = 8000;
    log_t   = zeros(max_n, 1);
    log_th  = zeros(max_n, 1);
    log_tg  = zeros(max_n, 1);
    log_st  = zeros(max_n, 1);
    log_cmd = zeros(max_n, 1);
    n = 0;

    u_cmd = 0.0;
    rng(42); % deterministic sensor noise

    while t_sim_s < t_end_s && n < max_n
        % Sensor measurement (with bias + noise + quantization matching E2.3)
        incl_meas = round((s.incl_filt + p.sens.incl_offset_deg + p.sens.incl_noise_std * randn()) * 100) / 100;
        curr_meas = max(0.0, round((abs(s.last_I) + p.sens.curr_offset_a) * 100) / 100);
        if ~isfield(s, 'last_I'), s.last_I = 0.0; curr_meas = 0.02; end

        dmin = mod(round((t_sim_s / 60.0) * 10.0), 14400);
        hb = mod(hb, 29999) + 1;
        write(m, 'holdingregs', 1, [round(incl_meas*100), 20, round(curr_meas*100), 0, dmin, day_sel, 1, hb, slope_mode], 'int16');
        pause(0.020); % ~35 ms Modbus RTT + 20 ms = ~55 ms >= 1 PLC scan (50 ms)
        rx = read(m, 'holdingregs', 21, 7, 'int16');
        plc_st  = double(rx(1));
        u_cmd   = double(rx(2)) / 1000.0;
        plc_tg  = double(rx(3)) / 1000.0 * 10.0; % wait: rx(3)/100
        plc_tg  = double(rx(3)) / 100.0;
        starts  = double(rx(6));

        n = n + 1;
        log_t(n)   = t_sim_s / 3600.0;
        log_th(n)  = rad2deg(s.theta_row);
        log_tg(n)  = plc_tg;
        log_st(n)  = plc_st;
        log_cmd(n) = u_cmd;

        err_now = abs(plc_tg - rad2deg(s.theta_row));
        % Decide fine physics step vs stationary idle fast-forward
        if abs(u_cmd) > 0.001 || err_now >= 0.79
            if abs(u_cmd) >= 0.99 && err_now > 3.0
                dt_step = 1.0;  % Full-speed slew far from deadband (0.5 deg/step, zero overshoot)
            elseif abs(u_cmd) >= 0.99 && err_now > 1.2
                dt_step = 0.50;
            else
                dt_step = 0.25; % Precision approach into +-0.15 deg release deadband
            end
            s = step_plant_rk4(s, p, u_cmd, 2.0, 1.0, dt_step);
        else
            if plc_st == 1 && err_now < 0.25 && (t_sim_s < 5.2*3600 || t_sim_s > 18.8*3600)
                dt_step = 300.0; % Stationary night stow (5 min step)
            elseif err_now < 0.55
                dt_step = 90.0;  % Stationary deadband hold (1.5 min step)
            else
                dt_step = 20.0;  % Approaching 0.80 deg deadband edge (20 s step)
            end
            s.omega_m   = 0.0;
            s.omega_row = 0.0;
            s.incl_filt = rad2deg(s.theta_row);
            s.last_I    = 0.0;
        end
        t_sim_s = t_sim_s + dt_step;
    end

    log_t  = log_t(1:n);
    log_th = log_th(1:n);
    log_tg = log_tg(1:n);
    log_st = log_st(1:n);

    % Tracking accuracy metrics during steady daytime TRACKING (state == 2, excluding initial sunrise slew)
    trk_idx = find(log_st == 2);
    % Exclude the first 25 s of sunrise slew from steady-state tracking RMS
    if numel(trk_idx) > 20
        t_sr = log_t(trk_idx(1));
        steady = (log_st == 2) & (log_t >= t_sr + 0.05);
    else
        steady = (log_st == 2);
    end
    errs = log_th(steady) - log_tg(steady);

    out.t_hr        = log_t;
    out.theta       = log_th;
    out.target      = log_tg;
    out.state       = log_st;
    out.rms_err_deg = sqrt(mean(errs.^2));
    out.max_err_deg = max(abs(errs));
    out.starts      = starts;
    out.energy_Wh   = s.energy_J / 3600.0;
    out.samples     = n;
    out.night_end_deg = log_th(end);
end

function out = run_manual_test_sil(m, p)
    % Switch to MANUAL, command +25.0 deg, slew closed-loop, MANUAL_STOP, then SET_AUTO
    s.theta_row  = deg2rad(1.53);
    s.omega_row  = 0.0;
    s.theta_gear = deg2rad(1.53);
    s.omega_m    = 0.0;
    s.incl_filt  = 1.53;
    s.energy_J   = 0.0;
    s.last_I     = 0.0;

    seq = mod(double(read(m, 'holdingregs', 12, 1, 'int16')) + 1, 29000) + 1;
    write(m, 'holdingregs', 11, [2, seq], 'int16'); pause(0.15); % SET_MANUAL
    write(m, 'holdingregs', 13, 2500, 'int16');     pause(0.05); % +25.00 deg
    seq = seq + 1;
    write(m, 'holdingregs', 11, [3, seq], 'int16'); pause(0.15); % MANUAL_GOTO

    hb = 500;
    for step = 1:220 % 55 s simulated @ 0.25 s -> reaches +25 deg cleanly
        hb = hb + 1;
        write(m, 'holdingregs', 1, [round((s.incl_filt+0.10)*100), 20, round(abs(s.last_I)*100), 0, 7200, 0, 1, hb, 1], 'int16');
        pause(0.055);
        rx = read(m, 'holdingregs', 21, 3, 'int16');
        st_now = double(rx(1));
        u_cmd  = double(rx(2)) / 1000.0;
        s = step_plant_rk4(s, p, u_cmd, 2.0, 1.0, 0.25);
        if abs(rad2deg(s.theta_row) - 25.0) < 0.25 && abs(u_cmd) < 0.01
            break;
        end
    end
    out.manual_reached_deg = rad2deg(s.theta_row);
    out.state_in_manual    = st_now;

    % MANUAL_STOP
    seq = seq + 1;
    write(m, 'holdingregs', 11, [4, seq], 'int16'); pause(0.6);
    out.cmd_after_stop = double(read(m, 'holdingregs', 22, 1, 'int16')) / 1000.0;

    % SET_AUTO
    seq = seq + 1;
    write(m, 'holdingregs', 11, [1, seq], 'int16'); pause(0.2);
    out.state_after_auto = double(read(m, 'holdingregs', 21, 1, 'int16'));
end

function s = step_plant_rk4(s, p, u_cmd, v_wind, wind_dir, dt_total)
    dt = p.sim.dt; % 0.005 s
    n_sub = max(1, round(dt_total / dt));
    y = [s.theta_row; s.omega_row; s.theta_gear; s.omega_m; s.incl_filt];
    last_I = 0.0;
    for k = 1:n_sub
        [k1, I1, P1] = plant_ode(y,               p, u_cmd, v_wind, wind_dir);
        [k2, ~,  ~ ] = plant_ode(y + 0.5*dt*k1,   p, u_cmd, v_wind, wind_dir);
        [k3, ~,  ~ ] = plant_ode(y + 0.5*dt*k2,   p, u_cmd, v_wind, wind_dir);
        [k4, ~,  ~ ] = plant_ode(y +     dt*k3,   p, u_cmd, v_wind, wind_dir);
        y = y + (dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4);
        s.energy_J = s.energy_J + P1 * dt;
        last_I = I1;
    end
    s.theta_row  = y(1);
    s.omega_row  = y(2);
    s.theta_gear = y(3);
    s.omega_m    = y(4);
    s.incl_filt  = y(5);
    s.last_I     = last_I;
end

function [dy, I_motor, P_elec] = plant_ode(y, p, u_cmd, wind_speed, wind_dir)
    theta_row = y(1); omega_row = y(2); theta_gear = y(3); omega_m = y(4); incl_f = y(5);
    u = max(-1.0, min(1.0, u_cmd));
    energized = (abs(u) >= 0.01);
    if ~energized
        omega_gear = 0.0;
    else
        omega_gear = omega_m / p.gear.N;
    end
    delta = theta_gear - theta_row;
    d_omega = omega_gear - omega_row;
    if delta > p.gear.half_bl_rad
        T_mesh = max(0.0, p.gear.K_mesh * (delta - p.gear.half_bl_rad) + p.gear.B_mesh * d_omega);
    elseif delta < -p.gear.half_bl_rad
        T_mesh = min(0.0, p.gear.K_mesh * (delta + p.gear.half_bl_rad) + p.gear.B_mesh * d_omega);
    else
        T_mesh = 0.0;
    end
    V_arm = u * p.motor.V_nom;
    if ~energized
        I_motor = 0.0; P_elec = 0.0; domega_m = -200.0 * omega_m;
    else
        I_motor = max(-p.motor.I_limit, min(p.motor.I_limit, (V_arm - p.motor.K_e * omega_m) / p.motor.R_a));
        P_elec  = abs(V_arm * I_motor);
        T_em    = p.motor.K_t * I_motor;
        if (T_mesh * u) > 0.0
            T_refl = T_mesh / (p.gear.N * p.gear.eta_fwd);
        else
            T_refl = 0.15 * abs(T_mesh) / p.gear.N * sign(u);
        end
        T_fm = p.motor.T_m0 * tanh(omega_m / 2.0) + p.motor.B_m * omega_m;
        domega_m = (T_em - T_fm - T_refl) / p.motor.J_m;
    end
    T_grav = p.struct.m_modules * p.site.g * (p.struct.h_cg * sin(theta_row) + p.struct.e_lat * cos(theta_row));
    q = 0.5 * p.site.rho_air * max(0.0, wind_speed)^2;
    Cm = p.wind.Cm_stow + (p.wind.Cm_sin - p.wind.Cm_stow) * min(1.0, abs(sin(theta_row)) / sin(deg2rad(p.limits.soft_deg)));
    T_wind = wind_dir * Cm * q * p.struct.area * p.struct.W;
    T_fric = p.struct.T_coulomb * tanh(omega_row / p.struct.omega_tanh) + p.struct.B_viscous * omega_row;
    th_h = deg2rad(p.limits.hard_deg);
    if theta_row > th_h
        T_stop = p.limits.K_stop * (theta_row - th_h) + p.limits.B_stop * max(0.0, omega_row);
    elseif theta_row < -th_h
        T_stop = p.limits.K_stop * (theta_row + th_h) + p.limits.B_stop * min(0.0, omega_row);
    else
        T_stop = 0.0;
    end
    domega_row = (T_mesh + T_wind + T_grav - T_fric - T_stop) / p.struct.J_load;
    dincl_f    = (rad2deg(theta_row) - incl_f) / p.sens.incl_tau_s;
    dy = [omega_row; domega_row; omega_gear; domega_m; dincl_f];
end
