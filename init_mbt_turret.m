%% init_mbt_turret.m
% Master Initialization Script: 2-Axis MBT Gun-Turret Stabilization
% Includes: Rough-terrain hull excitation, 2-axis electromechanical drives,
%           Stribeck bearing friction, 1st-mode flexible barrel whip,
%           main-gun recoil shock, and predictive coincidence firing gate.
% All units in strict SI (kg, m, s, rad, N, N*m, A, V).

clear; clc;

%% 1. Select Simulation Scenario
% 1: Smooth Road Target Slew & Hold (ISO Class B, 30 km/h, 15 deg step)
% 2: Rough Off-Road Terrain Hold (ISO Class D, 40 km/h, no firing)
% 3: Rough Terrain + Single Recoil Shock (ISO Class D, 40 km/h, fire at 4 s)
% 4: Severe Cross-Country + Double-Tap Recoil (ISO Class E, 45 km/h, fire at 3.5 s & 9.5 s)
scenario_id = 3;

%% 2. Simulation Timing & Constants
mbt.sim.dt      = 0.001;          % Fixed-step solver sample time [s] (1 kHz)
mbt.sim.t_end   = 15.0;           % Total simulation duration [s]
mbt.const.g     = 9.80665;        % Gravitational acceleration [m/s^2]
mbt.const.mrad  = 1e-3;           % 1 milliradian in radians [rad]

%% 3. Hull & Suspension Parameters (60-Tonne Class MBT)
mbt.hull.mass       = 60000;      % Total vehicle combat mass [kg]
mbt.hull.L_wheel    = 4.60;       % Track ground contact length [m]
mbt.hull.W_track    = 2.85;       % Track center-to-center width [m]
mbt.hull.wn_pitch   = 2*pi*1.35;  % Hull pitch natural frequency [rad/s] (~1.35 Hz)
mbt.hull.zeta_pitch = 0.35;       % Hull pitch damping ratio [-]
mbt.hull.wn_roll    = 2*pi*1.55;  % Hull roll natural frequency [rad/s] (~1.55 Hz)
mbt.hull.zeta_roll  = 0.38;       % Hull roll damping ratio [-]
mbt.hull.wn_heave   = 2*pi*1.45;  % Hull vertical bounce frequency [rad/s] (~1.45 Hz)
mbt.hull.zeta_heave = 0.35;       % Hull bounce damping ratio [-]

%% 4. Turret Azimuth Axis Parameters (Traverse)
mbt.az.mass         = 16500;      % Rotating turret + basket mass [kg]
mbt.az.J_load       = 42000;      % Turret yaw moment of inertia [kg*m^2]
mbt.az.N_gear       = 320;        % Gearbox reduction ratio [-]
mbt.az.eta_gear     = 0.88;       % Gearbox mechanical efficiency [-]
mbt.az.J_motor      = 0.018;      % Motor rotor inertia [kg*m^2]
mbt.az.J_eq         = mbt.az.J_load + (mbt.az.N_gear^2)*mbt.az.J_motor; % Reflected inertia [kg*m^2]
mbt.az.b_visc       = 850;        % Viscous damping at turret ring [N*m*s/rad]
mbt.az.T_coulomb    = 420;        % Coulomb seal/bearing friction [N*m]
mbt.az.T_stiction   = 650;        % Static breakaway friction [N*m]
mbt.az.v_stribeck   = 0.015;      % Stribeck transition velocity [rad/s]
mbt.az.backlash     = 0.18e-3;    % Total gear backlash at turret ring [rad] (0.18 mrad)
mbt.az.k_gear       = 2.8e7;      % Gear mesh torsional stiffness [N*m/rad]
mbt.az.c_gear       = 3.5e4;      % Gear mesh structural damping [N*m*s/rad]
mbt.az.slew_max     = deg2rad(40);% Max azimuth slew rate [rad/s]

%% 5. Gun Cradle & Elevation Axis Parameters (Pitch)
mbt.el.mass         = 2850;       % Elevating mass (breech + cradle + barrel) [kg]
mbt.el.J_load       = 2450;       % Rigid elevation inertia about trunnion [kg*m^2]
mbt.el.N_gear       = 280;        % Elevation drive reduction ratio [-]
mbt.el.eta_gear     = 0.89;       % Elevation gear efficiency [-]
mbt.el.J_motor      = 0.0085;     % Elevation motor rotor inertia [kg*m^2]
mbt.el.J_eq         = mbt.el.J_load + (mbt.el.N_gear^2)*mbt.el.J_motor; % Reflected inertia [kg*m^2]
mbt.el.b_visc       = 260;        % Trunnion viscous damping [N*m*s/rad]
mbt.el.T_coulomb    = 140;        % Trunnion & seal Coulomb friction [N*m]
mbt.el.T_stiction   = 220;        % Static breakaway friction [N*m]
mbt.el.v_stribeck   = 0.012;      % Stribeck transition velocity [rad/s]
mbt.el.backlash     = 0.15e-3;    % Total elevation gear backlash [rad] (0.15 mrad)
mbt.el.k_gear       = 1.2e7;      % Elevation sector stiffness [N*m/rad]
mbt.el.c_gear       = 1.6e4;      % Elevation sector damping [N*m*s/rad]
mbt.el.e_cg         = 0.042;      % Residual CG offset forward of trunnion [m]
mbt.el.min_angle    = deg2rad(-9);% Maximum gun depression [rad]
mbt.el.max_angle    = deg2rad(20);% Maximum gun elevation [rad]
mbt.el.slew_max     = deg2rad(25);% Max elevation slew rate [rad/s]

%% 6. 1st-Mode Flexible Gun Barrel Whip Dynamics (120 mm L/55 Class)
mbt.barrel.length   = 6.60;       % Total barrel length (55 calibers) [m]
mbt.barrel.mass     = 1350;       % Barrel tube mass [kg]
mbt.barrel.fn_1     = 11.5;       % 1st cantilever bending frequency [Hz]
mbt.barrel.wn_1     = 2*pi*mbt.barrel.fn_1; % Natural frequency [rad/s]
mbt.barrel.zeta_1   = 0.025;      % Light structural damping ratio [-]
mbt.barrel.k_acc    = -0.0028;    % Coupling: cradle angular accel -> whip [s^2]
mbt.barrel.k_heave  = -0.00018;   % Coupling: hull vertical accel -> whip [rad/(m/s^2)]
mbt.barrel.k_recoil = 2.4e-9;     % Coupling: asymmetric recoil bending -> whip [rad/N]

%% 7. Electromechanical Servo Motors (PMSM / Brushless DC Equivalent)
% Azimuth Motor
mbt.motor_az.Ra     = 0.45;       % Armature resistance [Ohm]
mbt.motor_az.La     = 0.0032;     % Armature inductance [H]
mbt.motor_az.Kt     = 1.45;       % Motor torque constant [N*m/A]
mbt.motor_az.Ke     = 1.45;       % Back-EMF constant [V*s/rad]
mbt.motor_az.I_max  = 95.0;       % Peak current limit [A]
mbt.motor_az.V_max  = 270.0;      % Bus voltage limit [V]

% Elevation Motor
mbt.motor_el.Ra     = 0.65;       % Armature resistance [Ohm]
mbt.motor_el.La     = 0.0025;     % Armature inductance [H]
mbt.motor_el.Kt     = 0.95;       % Motor torque constant [N*m/A]
mbt.motor_el.Ke     = 0.95;       % Back-EMF constant [V*s/rad]
mbt.motor_el.I_max  = 55.0;       % Peak current limit [A]
mbt.motor_el.V_max  = 270.0;      % Bus voltage limit [V]

%% 8. Main-Gun Recoil Impulse & Trunnion-Offset Torque (120 mm APFSDS)
mbt.recoil.F_peak       = 520e3;  % Peak breech recoil force after brake [N] (~520 kN)
mbt.recoil.duration     = 0.055;  % Recoil stroke impulse duration [s] (55 ms)
mbt.recoil.offset_z     = 0.035;  % Vertical offset of bore above trunnion [m]
mbt.recoil.offset_y     = 0.018;  % Lateral offset of bore from turret center [m]

%% 9. Sensors & Predictive Coincidence Firing Gate
mbt.sensor.gyro_bw      = 2*pi*120; % Fiber-Optic Gyro bandwidth [rad/s] (120 Hz)
mbt.sensor.gyro_noise   = 2.5e-5;   % Gyro rate noise std dev [rad/s] (~0.025 mrad/s)
mbt.sensor.enc_res      = 1.5e-5;   % Resolver/encoder quantization [rad]

mbt.fire.lead_delay     = 0.032;    % Ignition + in-barrel projectile travel time [s] (32 ms)
mbt.fire.err_gate       = 0.25e-3;  % Coincidence window position gate [rad] (0.25 mrad)
mbt.fire.rate_gate      = 1.50e-3;  % Coincidence window angular rate gate [rad/s] (1.5 mrad/s)
mbt.fire.reload_time    = 6.0;      % Autoloader / loader cycle time [s]

%% 10. Scenario-Specific Operating Conditions (Switch Block)
switch scenario_id
    case 1
        mbt.scen.name       = 'Scenario 1: Smooth Road Slew & Hold (ISO Class B)';
        mbt.scen.v_tank     = 30 / 3.6;           % Vehicle speed [m/s] (30 km/h)
        mbt.scen.Gd_n0      = 64e-6;              % ISO 8608 Class B roughness [m^3]
        mbt.scen.az_cmd_deg = 15.0;               % Target azimuth step at t = 2 s [deg]
        mbt.scen.el_cmd_deg = 4.0;                % Target elevation step at t = 2 s [deg]
        mbt.scen.step_time  = 2.0;                % Target command step time [s]
        mbt.scen.fire_times = [];                 % No main-gun firing

    case 2
        mbt.scen.name       = 'Scenario 2: Rough Off-Road Terrain Hold (ISO Class D)';
        mbt.scen.v_tank     = 40 / 3.6;           % Vehicle speed [m/s] (40 km/h)
        mbt.scen.Gd_n0      = 1024e-6;            % ISO 8608 Class D roughness [m^3]
        mbt.scen.az_cmd_deg = 0.0;                % Hold inertial sight line
        mbt.scen.el_cmd_deg = 2.0;                % Slight initial elevation
        mbt.scen.step_time  = 0.0;
        mbt.scen.fire_times = [];                 % No main-gun firing

    case 3
        mbt.scen.name       = 'Scenario 3: Rough Terrain + Main-Gun Recoil Shock (ISO Class D)';
        mbt.scen.v_tank     = 40 / 3.6;           % Vehicle speed [m/s] (40 km/h)
        mbt.scen.Gd_n0      = 1024e-6;            % ISO 8608 Class D roughness [m^3]
        mbt.scen.az_cmd_deg = 0.0;
        mbt.scen.el_cmd_deg = 2.0;
        mbt.scen.step_time  = 0.0;
        mbt.scen.fire_times = [4.0];              % Single 120 mm shot at t = 4.0 s

    case 4
        mbt.scen.name       = 'Scenario 4: Severe Cross-Country + Double-Tap Recoil (ISO Class E)';
        mbt.scen.v_tank     = 45 / 3.6;           % Vehicle speed [m/s] (45 km/h)
        mbt.scen.Gd_n0      = 4096e-6;            % ISO 8608 Class E severe terrain [m^3]
        mbt.scen.az_cmd_deg = 8.0;                % Mid-run target shift at t = 1.5 s
        mbt.scen.el_cmd_deg = 3.0;
        mbt.scen.step_time  = 1.5;
        mbt.scen.fire_times = [3.5, 9.5];         % Two rapid engagements (6 s reload)

    otherwise
        error('Invalid scenario_id. Choose 1, 2, 3, or 4.');
end

%% 11. Command Window Verification Summary
fprintf('==============================================================\n');
fprintf('  MBT 2-Axis Turret Stabilization Initialized\n');
fprintf('  Active : %s\n', mbt.scen.name);
fprintf('==============================================================\n');
fprintf('  Vehicle Speed          : %.2f m/s (%.1f km/h)\n', mbt.scen.v_tank, mbt.scen.v_tank*3.6);
fprintf('  Reflected Inertia (Az) : %.1f kg*m^2 (Gear Ratio %d:1)\n', mbt.az.J_eq, mbt.az.N_gear);
fprintf('  Reflected Inertia (El) : %.1f kg*m^2 (Gear Ratio %d:1)\n', mbt.el.J_eq, mbt.el.N_gear);
fprintf('  Barrel 1st Bending Mode: %.1f Hz (zeta = %.3f)\n', mbt.barrel.fn_1, mbt.barrel.zeta_1);
fprintf('  Peak Recoil Torque (El): %.2f kN*m | (Az): %.2f kN*m\n', ...
    (mbt.recoil.F_peak * mbt.recoil.offset_z)/1e3, ...
    (mbt.recoil.F_peak * mbt.recoil.offset_y)/1e3);
fprintf('  Coincidence Gate       : +/- %.2f mrad (Lead Time: %.0f ms)\n', ...
    mbt.fire.err_gate/mbt.const.mrad, mbt.fire.lead_delay*1e3);
fprintf('==============================================================\n');