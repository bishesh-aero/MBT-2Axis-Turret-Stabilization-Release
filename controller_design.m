%% controller_design.m
% Step 3: Controller Synthesis & Closed-Loop Verification
% Designs:
%   1) Baseline Cascaded PID Stabilizer (Breech-Gyro Feedback)
%   2) Proposed Disturbance Observer (DOB) + Active Barrel-Whip Damping
%      + Predictive Coincidence Firing-Window Gate

if ~exist('mbt', 'var')
    init_mbt_turret;
end

%% 1. Effective Motor Torque Gains
K_eff_az = mbt.az.eta_gear * mbt.az.N_gear * mbt.motor_az.Kt; % [N*m/A]
K_eff_el = mbt.el.eta_gear * mbt.el.N_gear * mbt.motor_el.Kt; % [N*m/A]

ctrl.az.K_eff = K_eff_az;
ctrl.el.K_eff = K_eff_el;

%% 2. Controller A: Baseline Cascaded PID Gains (Breech-Referenced)
wc_rate_az = 2*pi*8.0;
wc_pos_az  = 2*pi*2.2;

ctrl.pid.az.Kp_rate = (mbt.az.J_eq * mbt.motor_az.Ra * wc_rate_az) / K_eff_az;
ctrl.pid.az.Ki_rate = ctrl.pid.az.Kp_rate * (wc_rate_az / 4.0);
ctrl.pid.az.Kp_pos  = wc_pos_az;
ctrl.pid.az.Ki_pos  = 18.0;
ctrl.pid.az.Kd_pos  = 0.22;
ctrl.pid.az.int_lim = 0.008; % Tight anti-windup clamp prevents post-slew hunting [rad/s]

wc_rate_el = 2*pi*7.0;
wc_pos_el  = 2*pi*2.2;

ctrl.pid.el.Kp_rate = (mbt.el.J_eq * mbt.motor_el.Ra * wc_rate_el) / K_eff_el;
ctrl.pid.el.Ki_rate = ctrl.pid.el.Kp_rate * (wc_rate_el / 4.0);
ctrl.pid.el.Kp_pos  = wc_pos_el;
ctrl.pid.el.Ki_pos  = 20.0;
ctrl.pid.el.Kd_pos  = 0.20;
ctrl.pid.el.int_lim = 0.008;

%% 3. Controller B: Proposed DOB + Active Barrel-Whip Damping
ctrl.dob.az.wQ      = 2*pi*18.0;  % Azimuth DOB bandwidth [rad/s] (18 Hz)
ctrl.dob.az.zetaQ   = 0.707;
ctrl.dob.az.Kp_rate = 1.25 * ctrl.pid.az.Kp_rate;
ctrl.dob.az.Ki_rate = 0.80 * ctrl.pid.az.Ki_rate;
ctrl.dob.az.Kp_pos  = 2*pi*3.0;
ctrl.dob.az.Ki_pos  = 14.0;
ctrl.dob.az.Kd_pos  = 0.25;
ctrl.dob.az.int_lim = 0.006;

ctrl.dob.el.wQ      = 2*pi*16.0;  % Elevation DOB bandwidth [rad/s] (16 Hz)
ctrl.dob.el.zetaQ   = 0.707;
ctrl.dob.el.Kp_rate = 1.20 * ctrl.pid.el.Kp_rate;
ctrl.dob.el.Ki_rate = 0.80 * ctrl.pid.el.Ki_rate;
ctrl.dob.el.Kp_pos  = 2*pi*3.0;
ctrl.dob.el.Ki_pos  = 14.0;
ctrl.dob.el.Kd_pos  = 0.24;
ctrl.dob.el.int_lim = 0.006;

% 1st-Mode Barrel-Whip Observer & Active Modal Damping
wn1   = mbt.barrel.wn_1;
zeta1 = mbt.barrel.zeta_1;

ctrl.whip.A = [ 0,      1;
               -wn1^2, -2*zeta1*wn1 ];
ctrl.whip.B = [ 0;
                wn1^2 ];
ctrl.whip.wc_lpf     = 2*pi*3.0; % Low-pass cutoff for quasi-static tip compensation [rad/s]
ctrl.whip.K_pos_comp = 1.0;      % Quasi-static muzzle-tip deflection compensation [-]
ctrl.whip.K_vel_damp = 0.08;     % Active 11.5 Hz modal velocity damping gain [-]

%% 4. Generate Test Excitation (Active Scenario from init_mbt_turret)
rng(42);
dt = mbt.sim.dt;
t  = (0:dt:mbt.sim.t_end)';
N  = length(t);
v  = mbt.scen.v_tank;

n0 = 0.1; n00 = 0.01;
alpha_road = 2*pi*n00*v;
sigma_road = 2*pi*n0*sqrt(mbt.scen.Gd_n0 * v);

wL = randn(N,1) / sqrt(dt);
wR = 0.75*wL + sqrt(1 - 0.75^2)*(randn(N,1) / sqrt(dt));
zr_L = zeros(N,1); zr_R = zeros(N,1);
for k = 1:N-1
    zr_L(k+1) = zr_L(k) + dt * (-alpha_road * zr_L(k) + sigma_road * wL(k));
    zr_R(k+1) = zr_R(k) + dt * (-alpha_road * zr_R(k) + sigma_road * wR(k));
end

delay_steps = max(1, round((mbt.hull.L_wheel / v) / dt));
zr_front = 0.5 * (zr_L + zr_R);
zr_rear  = [zeros(delay_steps,1); zr_front(1:end-delay_steps)];

sys_pitch = tf(mbt.hull.wn_pitch^2, [1, 2*mbt.hull.zeta_pitch*mbt.hull.wn_pitch, mbt.hull.wn_pitch^2]);
sys_roll  = tf(mbt.hull.wn_roll^2,  [1, 2*mbt.hull.zeta_roll*mbt.hull.wn_roll,   mbt.hull.wn_roll^2]);
sys_heave = tf(mbt.hull.wn_heave^2, [1, 2*mbt.hull.zeta_heave*mbt.hull.wn_heave, mbt.hull.wn_heave^2]);

theta_hull      = lsim(sys_pitch, (zr_front - zr_rear)/mbt.hull.L_wheel, t);
phi_hull        = lsim(sys_roll,  (zr_L - zr_R)/mbt.hull.W_track, t);
z_hull          = lsim(sys_heave, zr_front, t);

theta_hull_dot  = gradient(theta_hull, dt);
theta_hull_ddot = gradient(theta_hull_dot, dt);
phi_hull_dot    = gradient(phi_hull, dt);
z_hull_ddot     = gradient(gradient(z_hull, dt), dt);

psi_ref   = deg2rad(mbt.scen.az_cmd_deg) * (t >= mbt.scen.step_time);
theta_ref = deg2rad(mbt.scen.el_cmd_deg) * ones(N,1);

F_recoil = zeros(N,1);
for idx_f = 1:length(mbt.scen.fire_times)
    tf_shot = mbt.scen.fire_times(idx_f);
    active = (t >= tf_shot) & (t <= tf_shot + mbt.recoil.duration);
    F_recoil(active) = mbt.recoil.F_peak * sin(pi * (t(active) - tf_shot) / mbt.recoil.duration);
end

noise_gyro_az = mbt.sensor.gyro_noise * randn(N,1);
noise_gyro_el = mbt.sensor.gyro_noise * randn(N,1);

%% 5. Run Closed-Loop Nonlinear Simulation for Both Controllers
res_pid = simulate_turret_closed_loop('PID', mbt, ctrl, t, theta_hull, theta_hull_dot, ...
          theta_hull_ddot, phi_hull, phi_hull_dot, z_hull_ddot, F_recoil, ...
          psi_ref, theta_ref, noise_gyro_az, noise_gyro_el);

res_dob = simulate_turret_closed_loop('DOB', mbt, ctrl, t, theta_hull, theta_hull_dot, ...
          theta_hull_ddot, phi_hull, phi_hull_dot, z_hull_ddot, F_recoil, ...
          psi_ref, theta_ref, noise_gyro_az, noise_gyro_el);

%% 6. Quantitative Performance Shootout Table
fprintf('\n========================================================================\n');
fprintf('  CLOSED-LOOP STABILIZATION SHOOTOUT (%s)\n', mbt.scen.name);
fprintf('========================================================================\n');
fprintf('  Metric                              | Baseline PID | Proposed DOB+Whip\n');
fprintf('  ------------------------------------+--------------+------------------\n');
fprintf('  RMS Azimuth LOF Error [mrad]        |    %6.3f    |      %6.3f\n', res_pid.rms_az, res_dob.rms_az);
fprintf('  RMS Muzzle Elevation Error [mrad]   |    %6.3f    |      %6.3f\n', res_pid.rms_muzzle, res_dob.rms_muzzle);
fprintf('  RMS Breech Elevation Error [mrad]   |    %6.3f    |      %6.3f\n', res_pid.rms_breech, res_dob.rms_breech);
fprintf('  Peak Post-Recoil Muzzle Err [mrad]  |    %6.2f    |      %6.2f\n', res_pid.peak_recoil_err, res_dob.peak_recoil_err);
fprintf('  Post-Recoil Re-Lock Time (<0.25mrad)|    %6.3f s  |      %6.3f s\n', res_pid.relock_time, res_dob.relock_time);
fprintf('  Valid Predictive Fire Window [%%]    |    %6.2f %%  |      %6.2f %%\n', res_pid.valid_pct, res_dob.valid_pct);
fprintf('  RMS Elevation Motor Current [A]     |    %6.2f A  |      %6.2f A\n', res_pid.rms_i_el, res_dob.rms_i_el);
fprintf('========================================================================\n');

%% 7. Comparative Plots (4-Panel Head-to-Head Figure)
figure('Name', 'Baseline PID vs Proposed DOB + Active Barrel-Whip Control', ...
       'Color', 'w', 'Position', [120 70 1180 760]);

subplot(2,2,1);
plot(t, res_pid.err_muzzle/1e-3, 'r-', 'LineWidth', 1.1); hold on;
plot(t, res_dob.err_muzzle/1e-3, 'b-', 'LineWidth', 1.4);
yline(0.25, 'g--', 'LineWidth', 1.2); yline(-0.25, 'g--', 'LineWidth', 1.2);
ylim([-3 3]); grid on;
xlabel('Time [s]'); ylabel('Muzzle Elevation Error [mrad]');
title('Muzzle-Tip Elevation Error (Zoomed \pm3 mrad)');
legend('Baseline PID', 'Proposed DOB + Whip Damping', '\pm0.25 mrad Gate', 'Location', 'northeast');

subplot(2,2,2);
idx_zoom = (t >= 3.8) & (t <= 5.5);
plot(t(idx_zoom), res_pid.err_muzzle(idx_zoom)/1e-3, 'r-', 'LineWidth', 1.3); hold on;
plot(t(idx_zoom), res_dob.err_muzzle(idx_zoom)/1e-3, 'b-', 'LineWidth', 1.6);
yline(0.25, 'g--', 'LineWidth', 1.2); yline(-0.25, 'g--', 'LineWidth', 1.2);
grid on;
xlabel('Time [s]'); ylabel('Muzzle Elevation Error [mrad]');
title('Post-Recoil Recovery Zoom (120 mm Shot at t = 4.0 s)');
legend('Baseline PID', 'Proposed DOB + Whip Damping', '\pm0.25 mrad Gate', 'Location', 'best');

subplot(2,2,3);
plot(t, res_pid.err_az/1e-3, 'r-', 'LineWidth', 1.1); hold on;
plot(t, res_dob.err_az/1e-3, 'b-', 'LineWidth', 1.4);
yline(0.25, 'g--', 'LineWidth', 1.2); yline(-0.25, 'g--', 'LineWidth', 1.2);
ylim([-1.5 1.5]); grid on;
xlabel('Time [s]'); ylabel('Azimuth Error [mrad]');
title('Azimuth Line-of-Fire Stabilization Error');
legend('Baseline PID', 'Proposed DOB', '\pm0.25 mrad Gate', 'Location', 'northeast');

subplot(2,2,4);
stairs(t, res_pid.fire_permit * 0.85, 'r-', 'LineWidth', 1.2); hold on;
stairs(t, res_dob.fire_permit * 1.00, 'b-', 'LineWidth', 1.4);
ylim([-0.1 1.25]); grid on;
xlabel('Time [s]'); ylabel('Fire Permit [1 = Valid]');
title('Predictive Coincidence Firing Windows (32 ms Lead Compensated)');
legend('Baseline PID Permit', 'Proposed DOB + Whip Permit', 'Location', 'best');

%% ========================================================================
%  Local Nonlinear Closed-Loop Simulation Function
%  ========================================================================
function out = simulate_turret_closed_loop(mode, mbt, ctrl, t, theta_hull, theta_hull_dot, ...
                 theta_hull_ddot, phi_hull, phi_hull_dot, z_hull_ddot, F_recoil, ...
                 psi_ref, theta_ref, noise_az, noise_el)

    dt = mbt.sim.dt;
    N  = length(t);
    wn1   = mbt.barrel.wn_1;
    zeta1 = mbt.barrel.zeta_1;

    psi_rel   = zeros(N,1); psi_dot   = zeros(N,1); i_az = zeros(N,1);
    theta_rel = zeros(N,1); theta_dot = zeros(N,1); i_el = zeros(N,1);
    whip      = zeros(N,1); whip_dot  = zeros(N,1);
    theta_rel(1) = theta_ref(1);

    int_pos_az = 0; int_rate_az = 0; prev_err_az = 0;
    int_pos_el = 0; int_rate_el = 0; prev_err_el = 0;

    dob_z_az  = [0; 0];
    dob_z_el  = [0; 0];
    u_filt_az = 0;
    u_filt_el = 0;

    x_whip_hat   = [0; 0];
    whip_pos_lpf = 0;

    err_az      = zeros(N,1);
    err_breech  = zeros(N,1);
    err_muzzle  = zeros(N,1);
    fire_permit = zeros(N,1);

    for k = 1:N-1
        psi_inert    = psi_rel(k) - phi_hull(k)*sin(theta_rel(k));
        theta_inert  = theta_hull(k) + theta_rel(k);
        muzzle_inert = theta_inert + whip(k);

        omega_az_meas = psi_dot(k) - phi_hull_dot(k)*sin(theta_rel(k)) + noise_az(k);
        omega_el_meas = theta_hull_dot(k) + theta_dot(k) + noise_el(k);

        err_az(k)     = psi_ref(k) - psi_inert;
        err_breech(k) = theta_ref(k) - theta_inert;
        err_muzzle(k) = theta_ref(k) - muzzle_inert;

        if strcmp(mode, 'PID')
            d_err_az = (err_az(k) - prev_err_az) / dt;
            prev_err_az = err_az(k);
            int_pos_az = max(-ctrl.pid.az.int_lim, min(ctrl.pid.az.int_lim, int_pos_az + err_az(k)*dt));
            w_cmd_az = ctrl.pid.az.Kp_pos*err_az(k) + ctrl.pid.az.Ki_pos*int_pos_az + ctrl.pid.az.Kd_pos*d_err_az;
            w_cmd_az = max(-mbt.az.slew_max, min(mbt.az.slew_max, w_cmd_az));

            e_w_az = w_cmd_az - omega_az_meas;
            int_rate_az = max(-mbt.motor_az.V_max, min(mbt.motor_az.V_max, int_rate_az + ctrl.pid.az.Ki_rate*e_w_az*dt));
            V_az = ctrl.pid.az.Kp_rate*e_w_az + int_rate_az;

            d_err_el = (err_breech(k) - prev_err_el) / dt;
            prev_err_el = err_breech(k);
            int_pos_el = max(-ctrl.pid.el.int_lim, min(ctrl.pid.el.int_lim, int_pos_el + err_breech(k)*dt));
            w_cmd_el = ctrl.pid.el.Kp_pos*err_breech(k) + ctrl.pid.el.Ki_pos*int_pos_el + ctrl.pid.el.Kd_pos*d_err_el;
            w_cmd_el = max(-mbt.el.slew_max, min(mbt.el.slew_max, w_cmd_el));

            e_w_el = w_cmd_el - omega_el_meas;
            int_rate_el = max(-mbt.motor_el.V_max, min(mbt.motor_el.V_max, int_rate_el + ctrl.pid.el.Ki_rate*e_w_el*dt));
            V_el = ctrl.pid.el.Kp_rate*e_w_el + int_rate_el;

            e_az_pred = err_az(k) - mbt.fire.lead_delay * omega_az_meas;
            e_el_pred = err_breech(k) - mbt.fire.lead_delay * omega_el_meas;
            rate_ok   = (abs(omega_az_meas) <= mbt.fire.rate_gate) && (abs(omega_el_meas) <= mbt.fire.rate_gate);

        else
            % 1. Azimuth DOB
            wQa = ctrl.dob.az.wQ; zQa = ctrl.dob.az.zetaQ;
            T_mot_az = ctrl.az.K_eff * i_az(k);
            u_dob_az = mbt.az.b_visc*omega_az_meas - T_mot_az;
            dz1_az = dob_z_az(2);
            dz2_az = -wQa^2 * dob_z_az(1) - 2*zQa*wQa * dob_z_az(2) + wQa^2 * (mbt.az.J_eq*omega_az_meas);
            dob_z_az = dob_z_az + dt * [dz1_az; dz2_az];
            u_filt_az = u_filt_az + dt * wQa * (u_dob_az - u_filt_az);
            T_dist_hat_az = dob_z_az(2) + u_filt_az;

            d_err_az = (err_az(k) - prev_err_az) / dt;
            prev_err_az = err_az(k);
            int_pos_az = max(-ctrl.dob.az.int_lim, min(ctrl.dob.az.int_lim, int_pos_az + err_az(k)*dt));
            w_cmd_az = ctrl.dob.az.Kp_pos*err_az(k) + ctrl.dob.az.Ki_pos*int_pos_az + ctrl.dob.az.Kd_pos*d_err_az;
            w_cmd_az = max(-mbt.az.slew_max, min(mbt.az.slew_max, w_cmd_az));

            e_w_az = w_cmd_az - omega_az_meas;
            int_rate_az = max(-120, min(120, int_rate_az + ctrl.dob.az.Ki_rate*e_w_az*dt));
            V_ff_az = -(mbt.motor_az.Ra / ctrl.az.K_eff) * T_dist_hat_az;
            V_az = ctrl.dob.az.Kp_rate*e_w_az + int_rate_az + V_ff_az;

            % 2. Elevation DOB
            wQe = ctrl.dob.el.wQ; zQe = ctrl.dob.el.zetaQ;
            T_mot_el = ctrl.el.K_eff * i_el(k);
            u_dob_el = mbt.el.b_visc*omega_el_meas - T_mot_el;
            dz1_el = dob_z_el(2);
            dz2_el = -wQe^2 * dob_z_el(1) - 2*zQe*wQe * dob_z_el(2) + wQe^2 * (mbt.el.J_eq*omega_el_meas);
            dob_z_el = dob_z_el + dt * [dz1_el; dz2_el];
            u_filt_el = u_filt_el + dt * wQe * (u_dob_el - u_filt_el);
            T_dist_hat_el = dob_z_el(2) + u_filt_el;

            % 3. Flexible Barrel Whip Observer & Active Modal Damping
            alpha_cradle_est = dob_z_el(2) / mbt.el.J_eq;
            u_exc = mbt.barrel.k_acc * alpha_cradle_est + ...
                    mbt.barrel.k_heave * z_hull_ddot(k) + ...
                    mbt.barrel.k_recoil * F_recoil(k);
            x_whip_hat = x_whip_hat + dt * (ctrl.whip.A * x_whip_hat + ctrl.whip.B * u_exc);

            whip_pos_lpf = whip_pos_lpf + dt * ctrl.whip.wc_lpf * (x_whip_hat(1) - whip_pos_lpf);
            err_muzzle_comp = err_breech(k) - ctrl.whip.K_pos_comp * whip_pos_lpf;

            d_err_breech = (err_breech(k) - prev_err_el) / dt;
            prev_err_el  = err_breech(k);
            int_pos_el   = max(-ctrl.dob.el.int_lim, min(ctrl.dob.el.int_lim, int_pos_el + err_muzzle_comp*dt));

            w_cmd_el = ctrl.dob.el.Kp_pos*err_muzzle_comp + ctrl.dob.el.Ki_pos*int_pos_el + ...
                       ctrl.dob.el.Kd_pos*d_err_breech + ctrl.whip.K_vel_damp * x_whip_hat(2);
            w_cmd_el = max(-mbt.el.slew_max, min(mbt.el.slew_max, w_cmd_el));

            e_w_el = w_cmd_el - omega_el_meas;
            int_rate_el = max(-120, min(120, int_rate_el + ctrl.dob.el.Ki_rate*e_w_el*dt));
            V_ff_el = -(mbt.motor_el.Ra / ctrl.el.K_eff) * T_dist_hat_el;
            V_el = ctrl.dob.el.Kp_rate*e_w_el + int_rate_el + V_ff_el;

            err_muzzle_full_est = err_breech(k) - x_whip_hat(1);
            omega_muzzle_est    = omega_el_meas + x_whip_hat(2);
            e_az_pred = err_az(k) - mbt.fire.lead_delay * omega_az_meas;
            e_el_pred = err_muzzle_full_est - mbt.fire.lead_delay * omega_muzzle_est;
            rate_ok   = (abs(omega_az_meas) <= mbt.fire.rate_gate) && (abs(omega_muzzle_est) <= mbt.fire.rate_gate);
        end

        fire_permit(k) = (abs(e_az_pred) <= mbt.fire.err_gate) && ...
                         (abs(e_el_pred) <= mbt.fire.err_gate) && rate_ok;

        V_az = max(-mbt.motor_az.V_max, min(mbt.motor_az.V_max, V_az));
        V_el = max(-mbt.motor_el.V_max, min(mbt.motor_el.V_max, V_el));

        di_az = (V_az - mbt.motor_az.Ra*i_az(k) - mbt.motor_az.Ke*mbt.az.N_gear*psi_dot(k)) / mbt.motor_az.La;
        i_az(k+1) = max(-mbt.motor_az.I_max, min(mbt.motor_az.I_max, i_az(k) + dt*di_az));

        di_el = (V_el - mbt.motor_el.Ra*i_el(k) - mbt.motor_el.Ke*mbt.el.N_gear*theta_dot(k)) / mbt.motor_el.La;
        i_el(k+1) = max(-mbt.motor_el.I_max, min(mbt.motor_el.I_max, i_el(k) + dt*di_el));

        T_drive_az = ctrl.az.K_eff * i_az(k+1);
        T_drive_el = ctrl.el.K_eff * i_el(k+1);

        T_fric_az = (mbt.az.T_coulomb + (mbt.az.T_stiction - mbt.az.T_coulomb) * ...
                    exp(-(psi_dot(k)/mbt.az.v_stribeck)^2)) * tanh(psi_dot(k)/1e-4);
        T_fric_el = (mbt.el.T_coulomb + (mbt.el.T_stiction - mbt.el.T_coulomb) * ...
                    exp(-(theta_dot(k)/mbt.el.v_stribeck)^2)) * tanh(theta_dot(k)/1e-4);

        T_recoil_az = F_recoil(k) * mbt.recoil.offset_y;
        T_recoil_el = F_recoil(k) * mbt.recoil.offset_z;
        T_unb_el    = -mbt.el.mass * mbt.el.e_cg * (z_hull_ddot(k) + mbt.const.g*(cos(theta_inert) - cos(theta_ref(1))));
        T_inert_el  = -mbt.el.J_load * theta_hull_ddot(k);
        T_cross_az  = -mbt.az.J_load * phi_hull_dot(k) * theta_hull_dot(k);

        psi_ddot   = (T_drive_az + T_recoil_az + T_cross_az - mbt.az.b_visc*psi_dot(k) - T_fric_az) / mbt.az.J_eq;
        theta_ddot = (T_drive_el + T_recoil_el + T_unb_el + T_inert_el - mbt.el.b_visc*theta_dot(k) - T_fric_el) / mbt.el.J_eq;

        theta_inert_ddot = theta_hull_ddot(k) + theta_ddot;
        whip_ddot = -wn1^2 * whip(k) - 2*zeta1*wn1 * whip_dot(k) + ...
                    (wn1^2) * (mbt.barrel.k_acc * theta_inert_ddot + ...
                               mbt.barrel.k_heave * z_hull_ddot(k) + ...
                               mbt.barrel.k_recoil * F_recoil(k));

        psi_dot(k+1)   = psi_dot(k)   + dt * psi_ddot;
        psi_rel(k+1)   = psi_rel(k)   + dt * psi_dot(k+1);
        theta_dot(k+1) = theta_dot(k) + dt * theta_ddot;
        theta_rel(k+1) = max(mbt.el.min_angle, min(mbt.el.max_angle, theta_rel(k) + dt * theta_dot(k+1)));
        whip_dot(k+1)  = whip_dot(k)  + dt * whip_ddot;
        whip(k+1)      = whip(k)      + dt * whip_dot(k+1);
    end

    err_az(end)     = err_az(end-1);
    err_breech(end) = err_breech(end-1);
    err_muzzle(end) = err_muzzle(end-1);

    idx_eval = t >= 0.5;
    out.err_az      = err_az;
    out.err_breech  = err_breech;
    out.err_muzzle  = err_muzzle;
    out.fire_permit = fire_permit;
    out.rms_az      = rms(err_az(idx_eval)) / 1e-3;
    out.rms_breech  = rms(err_breech(idx_eval)) / 1e-3;
    out.rms_muzzle  = rms(err_muzzle(idx_eval)) / 1e-3;
    out.rms_i_el    = rms(i_el(idx_eval));
    out.valid_pct   = 100 * mean(fire_permit(idx_eval));

    if ~isempty(mbt.scen.fire_times)
        t_shot = mbt.scen.fire_times(1);
        idx_post = (t >= t_shot) & (t <= t_shot + 3.0);
        out.peak_recoil_err = max(abs(err_muzzle(idx_post))) / 1e-3;

        t_post = t(idx_post);
        e_post = abs(err_muzzle(idx_post));
        relock = NaN;
        win = round(0.15 / dt);
        for m = 1:(length(t_post) - win)
            if all(e_post(m:m+win) <= mbt.fire.err_gate)
                relock = t_post(m) - t_shot;
                break;
            end
        end
        out.relock_time = relock;
    else
        out.peak_recoil_err = 0;
        out.relock_time = 0;
    end
end