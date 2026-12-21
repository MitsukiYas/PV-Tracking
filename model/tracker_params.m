function p = tracker_params()
% TRACKER_PARAMS  Single source of truth for Project E solar tracker plant model.
%
% Combines:
%   - Site climate & geometry from docs/requirements.md (Yura/Arequipa climate, 2530 m, 1P 28-mod row)
%   - 24 V DC motor of about 200 W input: ASSUMED values, not a catalogue motor (see docs/model_validation.md)
%   - Self-locking worm slew drive + planetary pre-stage (SE9-class, N = 27000:1)
%   - Backlash & closed-loop MEMS inclinometer parameters (linked to PUCP thesis Ch. 5-6)
%
% All SI units unless explicitly suffixed with _deg or _ms.

    %% 1. Site Climate & Atmospheric Properties (Hypothetical +10 deg Sloped Site, Yura/Arequipa Climate, 2530 m ASL)
    % Climate coordinates: 16°16'05" S, 71°41'11" W, 2530 m (slope & HSAT row are design assumptions)
    p.site.lat_deg      = -16.268;
    p.site.lon_deg      = -71.686;
    p.site.alt_m        = 2530.0;
    % ISA standard barometric pressure at 2530 m: 101325*(1 - 2.25577e-5*h)^5.25588
    p.site.pressure_pa  = 101325.0 * (1.0 - 2.25577e-5 * p.site.alt_m)^5.25588; % ~74565 Pa
    p.site.temp_k       = 288.15;         % 15 degC
    p.site.rho_air      = p.site.pressure_pa / (287.05 * p.site.temp_k); % ~0.9016 kg/m^3
    p.site.g            = 9.81;           % m/s^2
    p.site.slope_deg    = 10.0;           % Cross-axis West-down slope

    %% 2. Tracker Row Geometry & Structural Mechanics (1P, 28 modules)
    p.struct.n_modules  = 28;
    p.struct.W          = 2.28;           % m, module chord width
    p.struct.L_mod      = 1.15;           % m, module pitch along torque tube (incl. clamp gap)
    p.struct.L_row      = p.struct.n_modules * p.struct.L_mod; % 32.20 m
    p.struct.area       = p.struct.W * p.struct.L_row;         % 73.416 m^2
    p.struct.pitch      = 5.70;           % m, horizontal row pitch (GCR = 0.40)

    p.struct.m_mod_each = 32.0;           % kg per 550-600 Wp bifacial module
    p.struct.m_modules  = p.struct.n_modules * p.struct.m_mod_each; % 896 kg
    p.struct.m_tube     = 420.0;          % kg, torque tube + purlins + clamps
    p.struct.h_cg       = 0.08;           % m, module CG height above torque tube centerline
    p.struct.e_lat      = 0.015;          % m, small lateral CG imbalance tolerance

    % Moment of inertia about torque tube rotation axis [kg*m^2]
    I_mod = p.struct.m_modules * (p.struct.W^2 / 12.0 + p.struct.h_cg^2);
    I_tube = p.struct.m_tube * (0.25^2);
    p.struct.J_load     = I_mod + I_tube; % ~420.1 kg*m^2

    % Pivot bearing friction (Coulomb + viscous)
    p.struct.T_coulomb  = 120.0;          % N*m, bearing & seal friction
    p.struct.B_viscous  = 800.0;          % N*m*s/rad
    p.struct.omega_tanh = 1e-4;           % rad/s, smooth Coulomb regularization

    % Mechanical travel limits
    p.limits.soft_deg   = 55.0;           % deg (REQ-01 software limit)
    p.limits.hard_deg   = 60.0;           % deg (REQ-01/12 hard end-of-travel limit switch)
    p.limits.K_stop     = 5.0e5;          % N*m/rad, mechanical hard-stop stiffness
    p.limits.B_stop     = 2.0e4;          % N*m*s/rad, hard-stop damping

    %% 3. Aerodynamic Wind Torque Model (Simplified Quasi-Static Envelope)
    % ASSUMED coefficients, without a wind tunnel source for this geometry. Vortex shedding in tilted rows
    % (Strobel & Banks 2014) and torsional instability of trackers, more likely at low and medium tilt
    % (Zaracho 2025), are out of scope.
    %   T_wind(V_w, theta) = wind_dir * C_m(theta) * 0.5 * rho * V_w^2 * A * W
    % Peak |C_m| = 0.22 at +/-55 deg; residual buffeting |C_m(0)| = 0.035 at 0 deg stow.
    % Peru, Norma E.020, art. 12.3: minimum design wind speed up to 10 m, 75 km/h. Its map may give more for the site.
    p.wind.Cm_sin       = 0.22;           % Simplified peak quasi-static pitching moment coeff at +/-55 deg
    p.wind.Cm_stow      = 0.035;          % Simplified residual coeff at horizontal stow (0 deg)
    p.wind.V_e020_ms    = 75.0 / 3.6;     % 20.83 m/s (Peru Norma E.020 Art. 12 statutory minimum floor)
    p.wind.V_stow_ms    = 14.0;           % m/s sustained stow entry (REQ-07)
    p.wind.V_gust_ms    = 18.0;           % m/s instantaneous gust stow entry (REQ-07)

    %% 4. 24 V DC Brushed Motor (ASSUMED, no datasheet)
    % 8.5 A at 24 V = 204 W of electrical input, ~2295 RPM no-load. For comparison, the Dunkermotoren
    % GR 63x55 is rated 99 W continuous and 286 W peak, so it would be too small for continuous duty.
    p.motor.V_nom       = 24.0;           % V DC supply
    p.motor.R_a         = 0.45;           % Ohm, armature resistance
    p.motor.L_a         = 1.2e-3;         % H, armature inductance (tau_e = 2.67 ms)
    p.motor.K_t         = 0.098;          % N*m/A, torque constant
    p.motor.K_e         = 0.098;          % V*s/rad, back-EMF constant
    p.motor.J_m         = 1.8e-4;         % kg*m^2, rotor inertia
    p.motor.B_m         = 8.0e-5;         % N*m*s/rad, motor viscous friction
    p.motor.T_m0        = 0.098;          % N*m, motor no-load brush/bearing friction (I_0 = 1.0 A)
    p.motor.I_nom       = 8.5;            % A, continuous rated current
    p.motor.I_limit     = 16.0;           % A, H-bridge electronic current limit (> 1.5*I_nom = 12.75 A)
    p.motor.tau_i       = 0.01;           % s, fast inner current/voltage loop time constant

    %% 5. Self-Locking Worm Slew Drive + Planetary Pre-Stage (ASSUMED, no datasheet)
    % Worm slew ring (75:1) x planetary pre-stage (360:1) = 27,000:1
    % Self-locking worm (eta_rev < 0): external wind/gravity torque cannot back-drive motor.
    % Conservative/worn-gear backlash = 0.40 deg (new commercial slew drives are ~0.05-0.15 deg;
    % 0.40 deg stresses closed-loop inclinometer compensation, linked to PUCP thesis Ch. 5).
    p.gear.N            = 27000.0;        % Total gear ratio
    p.gear.eta_fwd      = 0.38;           % Forward efficiency (worm ~0.48 x planetary ~0.80)
    p.gear.backlash_deg = 0.40;           % Conservative total angular backlash at output [deg] (+/-0.20 deg)
    p.gear.backlash_rad = deg2rad(p.gear.backlash_deg);
    p.gear.half_bl_rad  = 0.5 * p.gear.backlash_rad;

    % Output torsional mesh stiffness & damping (slew ring + torque tube)
    % f_n = sqrt(K_mesh / J_load) / (2*pi) ~ 9.5 Hz -> fast & numerically stable
    p.gear.K_mesh       = 1.5e6;          % N*m/rad
    p.gear.B_mesh       = 3.5e4;          % N*m*s/rad (damping ratio zeta ~ 0.70)

    %% 6. Sensor Models (Noise, Offset, Resolution, Lag & Fault Values)
    % Inclinometer (MEMS IMU on torque tube, linked to thesis Ch. 6)
    p.sens.incl_noise_std   = 0.05;       % deg (1-sigma white noise)
    p.sens.incl_offset_deg  = 0.10;       % deg (mounting/calibration residual bias)
    p.sens.incl_quant_deg   = 0.01;       % deg (matches 0.01 deg PLC Modbus INT scaling)
    p.sens.incl_tau_s       = 0.15;       % s, first-order filter lag
    p.sens.incl_fault_oor   = 99.99;      % deg, disconnected / out-of-range fault output

    % Anemometer
    p.sens.wind_noise_std   = 0.15;       % m/s
    p.sens.wind_offset_ms   = 0.05;       % m/s
    p.sens.wind_quant_ms    = 0.10;       % m/s (matches 0.1 m/s PLC Modbus scaling)
    p.sens.wind_tau_s       = 0.50;       % s
    p.sens.wind_fault_oor   = 99.9;       % m/s, disconnected / out-of-range fault output

    % Current shunt
    p.sens.curr_noise_std   = 0.05;       % A
    p.sens.curr_offset_a    = 0.02;       % A
    p.sens.curr_quant_a     = 0.01;       % A (matches 0.01 A PLC Modbus scaling)
    p.sens.curr_tau_s       = 0.05;       % s

    % Fixed-step solver time step for standalone & SiL simulation
    p.sim.dt            = 0.005;          % s (200 Hz physics step -> rock-solid with 9.5 Hz mesh)
end
