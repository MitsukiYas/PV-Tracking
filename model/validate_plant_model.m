% validate_plant_model.m
% Standalone plant model validation (Task E2.4) without PLC.
% Runs 5 physical validation scenarios, compares against hand calculations,
% and saves figures in model/figures/ plus summary metrics in model/e2_validation_results.json.

modelDir = fileparts(mfilename('fullpath'));
addpath(modelDir);
figDir = fullfile(modelDir, 'figures');
if ~exist(figDir, 'dir'), mkdir(figDir); end

% Rebuild model to ensure it matches tracker_params.m
run(fullfile(modelDir, 'build_tracker_plant.m'));
p = tracker_params();
assignin('base', 'p', p);

mdl = 'tracker_plant';
load_system(mdl);

%% ========================================================================
%% TEST 1: Full Limit-to-Limit Sweep (-55 deg -> +55 deg), Calm Wind (2 m/s)
%% ========================================================================
t1 = (0:0.1:240)';
z1 = zeros(size(t1));
u1 = ones(size(t1));
r1 = run_case(mdl, t1, u1, 2.0*ones(size(t1)), ones(size(t1)), z1, z1, z1, z1, -55.0);

idx_reach55 = find(r1.theta_real >= 55.0, 1, 'first');
t_sweep_110 = r1.t(idx_reach55);
avg_speed_calm = 110.0 / t_sweep_110;
mid_mask = (r1.t >= 20) & (r1.t <= 200);
I_calm_mean = mean(abs(r1.I_real(mid_mask)));
E_sweep_Wh = trapz(r1.t(1:idx_reach55), r1.P_elec(1:idx_reach55)) / 3600.0;

% Hand calculation for calm speed at theta = 0 deg (T_load ~ 250 N*m)
T_m_calm_hand = p.motor.T_m0 + 250.0 / (p.gear.N * p.gear.eta_fwd);
I_calm_hand   = T_m_calm_hand / p.motor.K_t;
w_m_calm_hand = (p.motor.V_nom - I_calm_hand * p.motor.R_a) / p.motor.K_e;
spd_calm_hand = rad2deg(w_m_calm_hand / p.gear.N);

fprintf('=== TEST 1: Calm Sweep (-55 -> +55 deg, Vw=2 m/s) ===\n');
fprintf('  110 deg sweep time = %.2f s | avg speed = %.4f deg/s (hand: %.4f deg/s)\n', ...
    t_sweep_110, avg_speed_calm, spd_calm_hand);
fprintf('  Mean motor current = %.2f A (hand @ 0 deg: %.2f A) | Sweep energy = %.3f Wh\n', ...
    I_calm_mean, I_calm_hand, E_sweep_Wh);

%% ========================================================================
%% TEST 2: Emergency Stow (+55 -> 0 deg) with 18 m/s Opposing vs Aiding Wind
%% ========================================================================
t2 = (0:0.1:145)';
z2 = zeros(size(t2));
u2 = -ones(size(t2)); % Moving from +55 toward 0 deg (negative direction)
% Opposing wind pushes in + direction (wind_dir = +1); Aiding wind pushes in - direction (wind_dir = -1)
r2_opp = run_case(mdl, t2, u2, 18.0*ones(size(t2)),  ones(size(t2)), z2, z2, z2, z2, +55.0);
r2_aid = run_case(mdl, t2, u2, 18.0*ones(size(t2)), -ones(size(t2)), z2, z2, z2, z2, +55.0);

idx_opp0 = find(r2_opp.theta_real <= 0.0, 1, 'first');
idx_aid0 = find(r2_aid.theta_real <= 0.0, 1, 'first');
t_stow_opp = r2_opp.t(idx_opp0);
t_stow_aid = r2_aid.t(idx_aid0);

% Hand calculation at worst-case (+55 deg, 18 m/s opposing wind)
q_18 = 0.5 * p.site.rho_air * 18.0^2;
T_wind_18_hand = p.wind.Cm_sin * q_18 * p.struct.area * p.struct.W;
T_grav_55_hand = p.struct.m_modules * p.site.g * (p.struct.h_cg * sind(55) + p.struct.e_lat * cosd(55));
T_tot_55_hand  = T_wind_18_hand + T_grav_55_hand + p.struct.T_coulomb;
I_peak_hand    = (p.motor.T_m0 + T_tot_55_hand / (p.gear.N * p.gear.eta_fwd)) / p.motor.K_t;

T_wind_18_sim  = r2_opp.T_wind(1);
I_peak_opp_sim = max(abs(r2_opp.I_real(r2_opp.t >= 2.0 & r2_opp.t <= 15.0)));
I_mid_aid_sim  = mean(abs(r2_aid.I_real(r2_aid.t >= 10.0 & r2_aid.t <= 80.0)));

fprintf('\n=== TEST 2: Emergency Stow (+55 -> 0 deg, Vw=18 m/s) ===\n');
fprintf('  Peak wind torque @ +55 deg: sim=%.1f N*m | hand=%.1f N*m (diff=%.2f%%)\n', ...
    T_wind_18_sim, T_wind_18_hand, 100*abs(T_wind_18_sim-T_wind_18_hand)/T_wind_18_hand);
fprintf('  Peak opposing current: sim=%.2f A | hand=%.2f A\n', I_peak_opp_sim, I_peak_hand);
fprintf('  Stow time (opposing 18 m/s): %.2f s (REQ-03 <= 130 s) | (aiding 18 m/s): %.2f s (I_aid=%.2f A)\n', ...
    t_stow_opp, t_stow_aid, I_mid_aid_sim);

%% ========================================================================
%% TEST 3: Holding Test (Motor OFF) under Norma E.020 20.83 m/s Reversing Wind
%% ========================================================================
t3 = (0:0.05:30)';
z3 = zeros(size(t3));
wdir3 = ones(size(t3));
wdir3(t3 >= 15.0) = -1.0; % Reverse wind direction at t = 15 s to expose full backlash

% 3a: Nominal stow position (0 deg, NIGHT / WIND_PROTECTION per REQ-09)
r3_stow = run_case(mdl, t3, z3, p.wind.V_e020_ms*ones(size(t3)), wdir3, z3, z3, z3, z3, 0.0);
drift_stow_deg = max(abs(r3_stow.theta_real));

% 3b: Harsh mid-angle hold (30 deg)
r3 = run_case(mdl, t3, z3, p.wind.V_e020_ms*ones(size(t3)), wdir3, z3, z3, z3, z3, 30.0);
drift_max_deg = max(abs(r3.theta_real - 30.0));
peak_to_peak_deg = max(r3.theta_real) - min(r3.theta_real);
% Hand calc: half_backlash (0.20 deg) + elastic deflection T_wind / K_mesh
q_e020 = 0.5 * p.site.rho_air * p.wind.V_e020_ms^2;
Cm_30 = p.wind.Cm_stow + (p.wind.Cm_sin - p.wind.Cm_stow) * sind(30) / sind(55);
T_w30_hand = Cm_30 * q_e020 * p.struct.area * p.struct.W;
el_def_deg = rad2deg(T_w30_hand / p.gear.K_mesh);
drift_hand = 0.5 * p.gear.backlash_deg + el_def_deg;

fprintf('\n=== TEST 3: Self-Locking Hold (Motor OFF, Norma E.020 20.83 m/s) ===\n');
fprintf('  3a @ 0 deg stow (REQ-09): max drift = %.4f deg (<= 0.50 deg)\n', drift_stow_deg);
fprintf('  3b @ 30 deg harsh hold:   max drift = %.4f deg (hand ~ %.4f deg, p-p = %.4f deg)\n', ...
    drift_max_deg, drift_hand, peak_to_peak_deg);

%% ========================================================================
%% TEST 4: Blocked Rotor / Mechanical Jam (REQ-10)
%% ========================================================================
t4 = (0:0.05:15)';
z4 = zeros(size(t4));
u4 = ones(size(t4));
jam4 = double(t4 >= 5.0);
r4 = run_case(mdl, t4, u4, 3.0*ones(size(t4)), ones(size(t4)), jam4, z4, z4, z4, 0.0);

I_pre_jam  = mean(abs(r4.I_real(r4.t >= 2.0 & r4.t < 4.9)));
I_post_jam = mean(abs(r4.I_real(r4.t >= 5.5)));
dtheta_post_jam = abs(r4.theta_real(end) - r4.theta_real(find(r4.t >= 5.2, 1, 'first')));

fprintf('\n=== TEST 4: Blocked Rotor / Jam at t=5 s ===\n');
fprintf('  Current pre-jam = %.2f A -> post-jam = %.2f A (limit = %.1f A, > 1.5*I_nom = %.2f A)\n', ...
    I_pre_jam, I_post_jam, p.motor.I_limit, 1.5*p.motor.I_nom);
fprintf('  Post-jam motion = %.4f deg\n', dtheta_post_jam);

%% ========================================================================
%% TEST 5: Sensor Noise, Offset, Lag & Fault Injection (E2.3)
%% ========================================================================
t5 = (0:0.05:32)';
z5 = zeros(size(t5));
u5 = ones(size(t5));
f_incl5 = zeros(size(t5));
f_incl5(t5 >= 10 & t5 < 20) = 1; % Frozen
f_incl5(t5 >= 20)           = 2; % Disconnected (+99.99 deg)
f_wind5 = zeros(size(t5));
f_wind5(t5 >= 25)           = 2; % Wind sensor OOR (99.9 m/s)
f_lim5  = zeros(size(t5));
f_lim5(t5 >= 28)            = 2; % Forced West hard limit

r5 = run_case(mdl, t5, u5, 6.0*ones(size(t5)), ones(size(t5)), z5, f_incl5, f_wind5, f_lim5, 0.0);
norm_m = (r5.t >= 2.0) & (r5.t < 9.5);
incl_err_norm = r5.incl_meas(norm_m) - r5.theta_real(norm_m);
frozen_val_start = r5.incl_meas(find(r5.t >= 10.5, 1, 'first'));
frozen_val_end   = r5.incl_meas(find(r5.t <= 19.5, 1, 'last'));
oor_val          = r5.incl_meas(find(r5.t >= 21.0, 1, 'first'));
wind_oor_val     = r5.wind_meas(find(r5.t >= 26.0, 1, 'first'));

fprintf('\n=== TEST 5: Sensor Fidelity & Fault Injection ===\n');
fprintf('  Normal incl (meas - real): mean=%.3f deg, std=%.3f deg\n', mean(incl_err_norm), std(incl_err_norm));
fprintf('  Frozen fault [10..20 s]: start=%.2f deg, end=%.2f deg (real moved to %.2f deg)\n', ...
    frozen_val_start, frozen_val_end, r5.theta_real(find(r5.t <= 19.5, 1, 'last')));
fprintf('  OOR faults: incl=%.2f deg | wind=%.1f m/s | limit_west=%.0f\n', ...
    oor_val, wind_oor_val, r5.limit_west(end));

%% ========================================================================
%% GENERATE VALIDATION FIGURES (model/figures/)
%% ========================================================================
% Figure 1: Tests 1 & 2 (Calm sweep + 18 m/s Opposing/Aiding Wind Stow)
f1 = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1300 760]);
try theme(f1, 'light'); catch, end
subplot(2,2,1);
plot(r1.t, r1.theta_real, 'b', 'LineWidth', 1.8); hold on;
yline(55, 'k--', 'HandleVisibility', 'off'); yline(-55, 'k--', 'HandleVisibility', 'off');
yline(60, 'r:', 'Hard stop +60°', 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('Angle \theta [deg]'); grid on;
title(sprintf('Test 1: Calm Sweep (-55 to +55 deg in %.1f s, %.3f deg/s)', t_sweep_110, avg_speed_calm));

subplot(2,2,2);
plot(r1.t, abs(r1.I_real), 'r', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('Motor Current [A]'); grid on; ylim([0 17.5]);
title(sprintf('Test 1: Motor Current (mean %.2f A, E = %.2f Wh; hard stop @ 228 s)', I_calm_mean, E_sweep_Wh));

subplot(2,2,3);
plot(r2_opp.t, r2_opp.theta_real, 'r', 'LineWidth', 1.8, 'DisplayName', sprintf('Opposing 18 m/s (%.1f s)', t_stow_opp)); hold on;
plot(r2_aid.t, r2_aid.theta_real, 'b--', 'LineWidth', 1.8, 'DisplayName', sprintf('Aiding 18 m/s (%.1f s)', t_stow_aid));
yline(0, 'k:', 'HandleVisibility', 'off');
xline(130, 'Color', [0 0.55 0], 'LineStyle', '--', 'Label', 'REQ-03 (130 s)', 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('Angle \theta [deg]'); grid on; legend('Location', 'northeast');
title('Test 2: Emergency Wind Stow (+55 to 0 deg @ 18 m/s)');

subplot(2,2,4);
plot(r2_opp.t, abs(r2_opp.I_real), 'r', 'LineWidth', 1.8, 'DisplayName', 'Opposing wind'); hold on;
plot(r2_aid.t, abs(r2_aid.I_real), 'b--', 'LineWidth', 1.8, 'DisplayName', 'Aiding wind');
yline(p.motor.I_nom, 'k:', 'I_{nom} = 8.5 A', 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('Motor Current [A]'); grid on; legend('Location', 'northeast');
title(sprintf('Test 2: Current under 18 m/s Wind (Peak = %.2f A)', I_peak_opp_sim));

exportgraphics(f1, fullfile(figDir, 'e2_sweep_and_wind_stow.png'), 'Resolution', 150, 'BackgroundColor', 'white');
close(f1);

% Figure 2: Tests 3, 4 & 5 (Self-Locking Backlash Hold, Blocked Rotor Jam, Sensor Faults)
f2 = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1350 760]);
try theme(f2, 'light'); catch, end
subplot(2,2,1);
plot(r3.t, r3.theta_real - 30.0, 'b', 'LineWidth', 1.8); hold on;
yline(0.5, 'r--', 'REQ-09 (+0.5°)', 'HandleVisibility', 'off');
yline(-0.5, 'r--', 'REQ-09 (-0.5°)', 'HandleVisibility', 'off');
xline(15, 'k:', 'Wind reverses', 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('\Delta\theta from 30 deg [deg]'); grid on; ylim([-0.55 0.55]);
title(sprintf('Test 3: Self-Locking Hold @ 20.8 m/s (max drift = %.3f deg)', drift_max_deg));

subplot(2,2,2);
yyaxis left; plot(r4.t, abs(r4.I_real), 'r', 'LineWidth', 1.8); ylabel('Motor Current [A]'); ylim([0 18]);
hold on; yline(1.5*p.motor.I_nom, 'm--', '1.5x I_{nom} (12.75 A)', 'HandleVisibility', 'off');
yyaxis right; plot(r4.t, r4.theta_real, 'b--', 'LineWidth', 1.5); ylabel('Angle [deg]');
xline(5, 'k:', 'Jam injected', 'HandleVisibility', 'off');
xlabel('Time [s]'); grid on;
title(sprintf('Test 4: Blocked Rotor Jam (I clamps to %.1f A)', I_post_jam));

subplot(2,2,3);
plot(r5.t, r5.theta_real, 'b', 'LineWidth', 1.8, 'DisplayName', 'Real angle \theta'); hold on;
plot(r5.t, r5.incl_meas, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Measured inclinometer');
xline(10, 'k:', 'Frozen', 'HandleVisibility', 'off');
xline(20, 'm:', 'Disconnected', 'HandleVisibility', 'off');
ylim([-5 110]); xlabel('Time [s]'); ylabel('Angle [deg]'); grid on; legend('Location', 'northwest');
title('Test 5a: Inclinometer Noise + Frozen & Out-of-Range Faults');

subplot(2,2,4);
plot(r5.t, r5.wind_meas, 'b', 'LineWidth', 1.6, 'DisplayName', 'Measured wind [m/s]'); hold on;
plot(r5.t, r5.limit_west * 50, 'r--', 'LineWidth', 1.6, 'DisplayName', 'West hard limit (x50)');
xline(25, 'k:', 'Wind OOR', 'HandleVisibility', 'off');
xline(28, 'm:', 'Limit trip', 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('Signal'); grid on; legend('Location', 'northwest');
title('Test 5b: Wind Sensor Fault & Hard Limit Switch Injection');

exportgraphics(f2, fullfile(figDir, 'e2_hold_jam_and_sensors.png'), 'Resolution', 150, 'BackgroundColor', 'white');
close(f2);

% Save JSON summary for documentation & automated verification
summary = struct( ...
    't_sweep_110_s', t_sweep_110, ...
    'avg_speed_calm_dps', avg_speed_calm, ...
    'spd_calm_hand_dps', spd_calm_hand, ...
    'I_calm_mean_A', I_calm_mean, ...
    'E_sweep_Wh', E_sweep_Wh, ...
    'T_wind_18_sim_Nm', T_wind_18_sim, ...
    'T_wind_18_hand_Nm', T_wind_18_hand, ...
    'I_peak_opp_sim_A', I_peak_opp_sim, ...
    'I_peak_hand_A', I_peak_hand, ...
    't_stow_opp_s', t_stow_opp, ...
    't_stow_aid_s', t_stow_aid, ...
    'hold_stow_drift_deg', drift_stow_deg, ...
    'hold_max_drift_deg', drift_max_deg, ...
    'hold_p2p_deg', peak_to_peak_deg, ...
    'hold_hand_drift_deg', drift_hand, ...
    'I_pre_jam_A', I_pre_jam, ...
    'I_post_jam_A', I_post_jam, ...
    'incl_err_mean_deg', mean(incl_err_norm), ...
    'incl_err_std_deg', std(incl_err_norm) ...
);
fid = fopen(fullfile(modelDir, 'e2_validation_results.json'), 'w');
fwrite(fid, jsonencode(summary, 'PrettyPrint', true));
fclose(fid);

close_system(mdl, 0);
fprintf('\nSaved validation figures & e2_validation_results.json successfully.\n');

function res = run_case(mdl, t_vec, u_cmd, wind_spd, wind_dir, jam, f_incl, f_wind, f_lim, th0_deg)
    assignin('base', 'theta_init_deg', th0_deg);
    ds = Simulink.SimulationData.Dataset;
    ds = ds.addElement(timeseries(u_cmd(:),    t_vec(:)), 'u_cmd');
    ds = ds.addElement(timeseries(wind_spd(:), t_vec(:)), 'wind_speed');
    ds = ds.addElement(timeseries(wind_dir(:), t_vec(:)), 'wind_dir');
    ds = ds.addElement(timeseries(jam(:),      t_vec(:)), 'motor_jam');
    ds = ds.addElement(timeseries(f_incl(:),   t_vec(:)), 'incl_fault_mode');
    ds = ds.addElement(timeseries(f_wind(:),   t_vec(:)), 'wind_fault_mode');
    ds = ds.addElement(timeseries(f_lim(:),    t_vec(:)), 'limit_fault_mode');

    si = Simulink.SimulationInput(mdl);
    si = si.setExternalInput(ds);
    si = si.setModelParameter('StopTime', num2str(t_vec(end)), 'SaveOutput', 'on');
    out = sim(si);

    res.t          = out.tout;
    res.theta_real = out.yout.getElement(1).Values.Data;
    res.incl_meas  = out.yout.getElement(2).Values.Data;
    res.wind_meas  = out.yout.getElement(3).Values.Data;
    res.curr_meas  = out.yout.getElement(4).Values.Data;
    res.limit_east = out.yout.getElement(5).Values.Data;
    res.limit_west = out.yout.getElement(6).Values.Data;
    res.T_drive    = out.yout.getElement(7).Values.Data;
    res.T_wind     = out.yout.getElement(8).Values.Data;
    res.P_elec     = out.yout.getElement(9).Values.Data;
    res.I_real     = out.yout.getElement(10).Values.Data;
end
