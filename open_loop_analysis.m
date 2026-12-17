%% open_loop_analysis.m
% Step 2: Open-Loop State-Space Poles, Barrel-Whip Frequency Response,
%         and Unstabilized Rough-Terrain + Recoil Baseline Simulation.

if ~exist('mbt', 'var')
    init_mbt_turret;
end

%% 1. Linearized State-Space Models (Motor + Drive + Flexible Barrel)
% --- Azimuth Axis States: x_az = [psi_rel; psi_dot_rel; i_az] ---
A_az = [ 0,  1,  0;
         0, -mbt.az.b_visc / mbt.az.J_eq, (mbt.az.eta_gear * mbt.az.N_gear * mbt.motor_az.Kt) / mbt.az.J_eq;
         0, -(mbt.motor_az.Ke * mbt.az.N_gear) / mbt.motor_az.La, -mbt.motor_az.Ra / mbt.motor_az.La ];

B_az = [ 0;
         0;
         1 / mbt.motor_az.La ];

C_az = [ 1, 0, 0;   % Azimuth relative angle [rad]
         0, 1, 0 ]; % Azimuth relative rate [rad/s]
D_az = zeros(2,1);

sys_az = ss(A_az, B_az, C_az, D_az, ...
    'StateName', {'psi_rel','psi_dot','i_az'}, ...
    'InputName', {'V_az'}, ...
    'OutputName', {'psi_rel','psi_dot'});

% --- Elevation Axis States: x_el = [theta_rel; theta_dot_rel; i_el; theta_whip; theta_whip_dot] ---
wn1   = mbt.barrel.wn_1;
zeta1 = mbt.barrel.zeta_1;
k_acc = mbt.barrel.k_acc;

a22 = -mbt.el.b_visc / mbt.el.J_eq;
a23 = (mbt.el.eta_gear * mbt.el.N_gear * mbt.motor_el.Kt) / mbt.el.J_eq;
a32 = -(mbt.motor_el.Ke * mbt.el.N_gear) / mbt.motor_el.La;
a33 = -mbt.motor_el.Ra / mbt.motor_el.La;

A_el = [ 0,   1,                  0,                  0,              0;
         0,   a22,                a23,                0,              0;
         0,   a32,                a33,                0,              0;
         0,   0,                  0,                  0,              1;
         0,   (wn1^2)*k_acc*a22,  (wn1^2)*k_acc*a23, -wn1^2,         -2*zeta1*wn1 ];

B_el = [ 0; 0; 1/mbt.motor_el.La; 0; 0 ];

C_el = [ 1, 0, 0, 0, 0;    % Breech/cradle angle [rad]
         0, 1, 0, 0, 0;    % Breech gyro rate [rad/s]
         1, 0, 0, 1, 0;    % Muzzle-tip Line-of-Fire angle [rad]
         0, 1, 0, 0, 1 ];  % Muzzle-tip angular rate [rad/s]
D_el = zeros(4,1);

sys_el = ss(A_el, B_el, C_el, D_el, ...
    'StateName', {'theta_rel','theta_dot','i_el','theta_whip','whip_dot'}, ...
    'InputName', {'V_el'}, ...
    'OutputName', {'theta_breech','rate_breech','theta_muzzle','rate_muzzle'});

%% 2. Display Open-Loop Poles & Damping Characteristics
fprintf('\n--- OPEN-LOOP AZIMUTH POLES ---\n');
damp(sys_az);

fprintf('\n--- OPEN-LOOP ELEVATION + FLEXIBLE BARREL POLES ---\n');
damp(sys_el);

%% 3. Generate Repeatable ISO 8608 Terrain & Recoil Excitation
rng(42);
dt = mbt.sim.dt;
t  = (0:dt:mbt.sim.t_end)';
N  = length(t);
v  = mbt.scen.v_tank;

n0  = 0.1;
n00 = 0.01;
alpha_road = 2*pi*n00*v;
sigma_road = 2*pi*n0*sqrt(mbt.scen.Gd_n0 * v);

wL = randn(N,1) / sqrt(dt);
wR = 0.75*wL + sqrt(1 - 0.75^2)*(randn(N,1) / sqrt(dt));

zr_L = zeros(N,1);
zr_R = zeros(N,1);
for k = 1:N-1
    zr_L(k+1) = zr_L(k) + dt * (-alpha_road * zr_L(k) + sigma_road * wL(k));
    zr_R(k+1) = zr_R(k) + dt * (-alpha_road * zr_R(k) + sigma_road * wR(k));
end

delay_steps = max(1, round((mbt.hull.L_wheel / v) / dt));
zr_front = 0.5 * (zr_L + zr_R);
zr_rear  = [zeros(delay_steps,1); zr_front(1:end-delay_steps)];

theta_road = (zr_front - zr_rear) / mbt.hull.L_wheel;
phi_road   = (zr_L - zr_R) / mbt.hull.W_track;
z_road     = zr_front;

sys_pitch = tf(mbt.hull.wn_pitch^2, [1, 2*mbt.hull.zeta_pitch*mbt.hull.wn_pitch, mbt.hull.wn_pitch^2]);
sys_roll  = tf(mbt.hull.wn_roll^2,  [1, 2*mbt.hull.zeta_roll*mbt.hull.wn_roll,   mbt.hull.wn_roll^2]);
sys_heave = tf(mbt.hull.wn_heave^2, [1, 2*mbt.hull.zeta_heave*mbt.hull.wn_heave, mbt.hull.wn_heave^2]);

theta_hull = lsim(sys_pitch, theta_road, t);
phi_hull   = lsim(sys_roll,  phi_road,   t);
z_hull     = lsim(sys_heave, z_road,     t);

theta_hull_dot  = gradient(theta_hull, dt);
theta_hull_ddot = gradient(theta_hull_dot, dt);
phi_hull_dot    = gradient(phi_hull, dt);
z_hull_ddot     = gradient(gradient(z_hull, dt), dt);

F_recoil = zeros(N,1);
for idx_f = 1:length(mbt.scen.fire_times)
    tf_shot = mbt.scen.fire_times(idx_f);
    active = (t >= tf_shot) & (t <= tf_shot + mbt.recoil.duration);
    F_recoil(active) = mbt.recoil.F_peak * sin(pi * (t(active) - tf_shot) / mbt.recoil.duration);
end

%% 4. Unstabilized Open-Loop Nonlinear Simulation (Motor Voltage = 0 V)
psi_rel   = zeros(N,1); psi_dot   = zeros(N,1);
theta_rel = zeros(N,1); theta_dot = zeros(N,1);
whip      = zeros(N,1); whip_dot  = zeros(N,1);

theta_ref_0  = deg2rad(mbt.scen.el_cmd_deg);
theta_rel(1) = theta_ref_0;

for k = 1:N-1
    theta_inert = theta_hull(k) + theta_rel(k);

    T_fric_az = (mbt.az.T_coulomb + (mbt.az.T_stiction - mbt.az.T_coulomb) * ...
                exp(-(psi_dot(k)/mbt.az.v_stribeck)^2)) * tanh(psi_dot(k)/1e-4);
    T_fric_el = (mbt.el.T_coulomb + (mbt.el.T_stiction - mbt.el.T_coulomb) * ...
                exp(-(theta_dot(k)/mbt.el.v_stribeck)^2)) * tanh(theta_dot(k)/1e-4);

    T_recoil_az = F_recoil(k) * mbt.recoil.offset_y;
    T_recoil_el = F_recoil(k) * mbt.recoil.offset_z;

    T_unb_el   = -mbt.el.mass * mbt.el.e_cg * (z_hull_ddot(k) + mbt.const.g*(cos(theta_inert) - cos(theta_ref_0)));
    T_inert_el = -mbt.el.J_load * theta_hull_ddot(k);
    T_cross_az = -mbt.az.J_load * phi_hull_dot(k) * theta_hull_dot(k);

    psi_ddot   = (T_recoil_az + T_cross_az - mbt.az.b_visc*psi_dot(k) - T_fric_az) / mbt.az.J_eq;
    theta_ddot = (T_recoil_el + T_unb_el + T_inert_el - mbt.el.b_visc*theta_dot(k) - T_fric_el) / mbt.el.J_eq;

    theta_inertial_ddot = theta_hull_ddot(k) + theta_ddot;
    whip_ddot = -wn1^2 * whip(k) - 2*zeta1*wn1 * whip_dot(k) + ...
                (wn1^2) * (mbt.barrel.k_acc * theta_inertial_ddot + ...
                           mbt.barrel.k_heave * z_hull_ddot(k) + ...
                           mbt.barrel.k_recoil * F_recoil(k));

    psi_dot(k+1)   = psi_dot(k)   + dt * psi_ddot;
    psi_rel(k+1)   = psi_rel(k)   + dt * psi_dot(k+1);
    theta_dot(k+1) = theta_dot(k) + dt * theta_ddot;
    theta_rel(k+1) = max(mbt.el.min_angle, min(mbt.el.max_angle, theta_rel(k) + dt * theta_dot(k+1)));
    whip_dot(k+1)  = whip_dot(k)  + dt * whip_ddot;
    whip(k+1)      = whip(k)      + dt * whip_dot(k+1);
end

err_az_open     = psi_rel - phi_hull .* sin(theta_rel);
err_breech_open = (theta_hull + theta_rel) - theta_ref_0;
err_muzzle_open = err_breech_open + whip;

valid_gate_open = (abs(err_az_open) <= mbt.fire.err_gate) & ...
                  (abs(err_muzzle_open) <= mbt.fire.err_gate);

fprintf('\n==============================================================\n');
fprintf('  UNSTABILIZED OPEN-LOOP BASELINE (%s)\n', mbt.scen.name);
fprintf('==============================================================\n');
fprintf('  RMS Hull Pitch Disturbance   : %.2f mrad\n', rms(theta_hull)/1e-3);
fprintf('  RMS Azimuth LOF Error        : %.2f mrad\n', rms(err_az_open)/1e-3);
fprintf('  RMS Breech Elevation Error   : %.2f mrad\n', rms(err_breech_open)/1e-3);
fprintf('  RMS Muzzle-Tip Elevation Err : %.2f mrad\n', rms(err_muzzle_open)/1e-3);
fprintf('  Peak Barrel Whip Deflection  : %.2f mrad\n', max(abs(whip))/1e-3);
fprintf('  Valid Coincidence Gate Time  : %.2f %% of run\n', 100*mean(valid_gate_open));
fprintf('==============================================================\n');

%% 5. Diagnostic Plots (4-Panel Engineering Figure)
figure('Name', 'Open-Loop Turret & Barrel Dynamics', 'Color', 'w', 'Position', [100 80 1150 750]);

subplot(2,2,1);
w_vec = logspace(0, 2.6, 800);
[mag_breech, ~] = bode(sys_el(2,1), w_vec);
[mag_muzzle, ~] = bode(sys_el(4,1), w_vec);
semilogx(w_vec/(2*pi), 20*log10(squeeze(mag_breech)), 'b-', 'LineWidth', 1.6); hold on;
semilogx(w_vec/(2*pi), 20*log10(squeeze(mag_muzzle)), 'r--', 'LineWidth', 1.6);
xline(mbt.barrel.fn_1, 'k:', '11.5 Hz Bending Mode', 'LabelVerticalAlignment', 'bottom');
grid on;
xlabel('Frequency [Hz]'); ylabel('Magnitude [dB]');
title('Elevation Voltage \rightarrow Angular Rate Frequency Response');
legend('Breech Gyro Rate', 'Muzzle-Tip LOF Rate', 'Location', 'southwest');

subplot(2,2,2);
plot(t, theta_hull/1e-3, 'k-', 'LineWidth', 1.2); hold on;
plot(t, phi_hull/1e-3, 'Color', [0.2 0.5 0.8], 'LineWidth', 1.1);
grid on;
xlabel('Time [s]'); ylabel('Hull Angle [mrad]');
title('ISO Rough-Terrain Hull Disturbance');
legend('Hull Pitch (\theta_{hull})', 'Hull Roll (\phi_{hull})', 'Location', 'best');

subplot(2,2,3);
plot(t, err_muzzle_open/1e-3, 'r-', 'LineWidth', 1.3); hold on;
plot(t, err_az_open/1e-3, 'b-', 'LineWidth', 1.1);
yline(0.25, 'g--', 'LineWidth', 1.2); yline(-0.25, 'g--', 'LineWidth', 1.2);
grid on;
xlabel('Time [s]'); ylabel('Pointing Error [mrad]');
title('Unstabilized Muzzle Line-of-Fire Drift (Motors Off)');
legend('Muzzle Elevation Error', 'Azimuth Error', '\pm0.25 mrad Firing Gate', 'Location', 'best');

subplot(2,2,4);
plot(t, whip/1e-3, 'm-', 'LineWidth', 1.3);
grid on;
xlabel('Time [s]'); ylabel('Barrel Whip \theta_{whip} [mrad]');
title('1st-Mode Flexible Barrel Whip (Terrain + 4.0 s Recoil Shock)');