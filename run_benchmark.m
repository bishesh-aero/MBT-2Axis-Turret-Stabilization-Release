%% run_benchmark.m
% Step 5: Automated 4-Scenario Simulink Benchmark & Figure Exporter
% Runs 'MBT_Turret_Stabilization.slx' across all 4 combat scenarios for both
% Baseline PID (mode = 1) and Proposed DOB + Whip Damping (mode = 2),
% prints a full comparison table, and exports publication-grade PNG figures.

if ~exist('mbt', 'var') || ~exist('ctrl', 'var')
    controller_design;
end

modelName = 'MBT_Turret_Stabilization';
if ~exist([modelName '.slx'], 'file')
    build_mbt_simulink;
end
load_system(modelName);

scenarios = [1, 2, 3, 4];
scen_short = {'S1: Smooth Slew', 'S2: Rough Hold', 'S3: Rough+Recoil', 'S4: Severe+2xShot'};
summary = struct();

fprintf('\n================================================================================\n');
fprintf('  RUNNING FULL 4-SCENARIO SIMULINK BENCHMARK (PID vs. PROPOSED DOB+WHIP)\n');
fprintf('================================================================================\n');

for s = 1:length(scenarios)
    sid = scenarios(s);

    switch sid
        case 1
            mbt.scen.name       = 'Scenario 1: Smooth Road Slew & Hold (ISO Class B)';
            mbt.scen.v_tank     = 30 / 3.6;
            mbt.scen.Gd_n0      = 64e-6;
            mbt.scen.az_cmd_deg = 15.0;
            mbt.scen.el_cmd_deg = 4.0;
            mbt.scen.step_time  = 2.0;
            mbt.scen.fire_times = [];
        case 2
            mbt.scen.name       = 'Scenario 2: Rough Off-Road Terrain Hold (ISO Class D)';
            mbt.scen.v_tank     = 40 / 3.6;
            mbt.scen.Gd_n0      = 1024e-6;
            mbt.scen.az_cmd_deg = 0.0;
            mbt.scen.el_cmd_deg = 2.0;
            mbt.scen.step_time  = 0.0;
            mbt.scen.fire_times = [];
        case 3
            mbt.scen.name       = 'Scenario 3: Rough Terrain + Single Recoil (ISO Class D)';
            mbt.scen.v_tank     = 40 / 3.6;
            mbt.scen.Gd_n0      = 1024e-6;
            mbt.scen.az_cmd_deg = 0.0;
            mbt.scen.el_cmd_deg = 2.0;
            mbt.scen.step_time  = 0.0;
            mbt.scen.fire_times = [4.0];
        case 4
            mbt.scen.name       = 'Scenario 4: Severe Cross-Country + Double-Tap (ISO Class E)';
            mbt.scen.v_tank     = 45 / 3.6;
            mbt.scen.Gd_n0      = 4096e-6;
            mbt.scen.az_cmd_deg = 8.0;
            mbt.scen.el_cmd_deg = 3.0;
            mbt.scen.step_time  = 1.5;
            mbt.scen.fire_times = [3.5, 9.5];
    end

    rng(40 + sid);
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

    assignin('base', 'mbt', mbt);
    assignin('base', 'ts_psi_ref', timeseries(psi_ref, t));
    assignin('base', 'ts_theta_ref', timeseries(theta_ref, t));
    assignin('base', 'ts_theta_hull', timeseries(theta_hull, t));
    assignin('base', 'ts_theta_hull_dot', timeseries(theta_hull_dot, t));
    assignin('base', 'ts_theta_hull_ddot', timeseries(theta_hull_ddot, t));
    assignin('base', 'ts_phi_hull', timeseries(phi_hull, t));
    assignin('base', 'ts_phi_hull_dot', timeseries(phi_hull_dot, t));
    assignin('base', 'ts_z_hull_ddot', timeseries(z_hull_ddot, t));
    assignin('base', 'ts_F_recoil', timeseries(F_recoil, t));

    for m = 1:2
        assignin('base', 'controller_mode', m);
        simOut = sim(modelName, 'ReturnWorkspaceOutputs', 'on');

        ts_em = simOut.get('slx_err_muzzle');
        ts_ea = simOut.get('slx_err_az');
        ts_fp = simOut.get('slx_fire_permit');

        t_sim = ts_em.Time;
        em    = ts_em.Data;
        ea    = ts_ea.Data;
        fp    = ts_fp.Data;

        if sid == 1
            idx_eval = (t_sim >= 3.5);
        elseif sid == 4
            idx_eval = (t_sim >= 3.0);
        else
            idx_eval = (t_sim >= 0.5);
        end

        summary(s, m).t      = t_sim;
        summary(s, m).em     = em;
        summary(s, m).ea     = ea;
        summary(s, m).fp     = fp;
        summary(s, m).rms_el = rms(em(idx_eval)) / 1e-3;
        summary(s, m).rms_az = rms(ea(idx_eval)) / 1e-3;
        summary(s, m).gate   = 100 * mean(fp(idx_eval));
    end

    fprintf('  %-20s | PID Muzzle RMS: %5.2f mrad (Gate %5.1f%%) | DOB+Whip RMS: %5.2f mrad (Gate %5.1f%%)\n', ...
            scen_short{s}, summary(s,1).rms_el, summary(s,1).gate, summary(s,2).rms_el, summary(s,2).gate);
end
fprintf('================================================================================\n');

%% Export Figure 1: 4-Scenario Bar Chart Shootout
fig1 = figure('Name', '4-Scenario Stabilization Shootout', 'Color', 'w', 'Position', [100 90 1120 460]);

subplot(1,2,1);
rms_mat = [ [summary(:,1).rms_el]', [summary(:,2).rms_el]' ];
b1 = bar(rms_mat);
b1(1).FaceColor = [0.85 0.25 0.25];
b1(2).FaceColor = [0.15 0.45 0.85];
set(gca, 'XTickLabel', scen_short, 'FontSize', 10);
ylabel('RMS Muzzle Elevation Error [mrad]');
title('Muzzle Line-of-Fire Error Across All 4 Scenarios (Lower is Better)');
legend('Baseline PID', 'Proposed DOB + Whip Damping', 'Location', 'northwest');
grid on;

subplot(1,2,2);
gate_mat = [ [summary(:,1).gate]', [summary(:,2).gate]' ];
b2 = bar(gate_mat);
b2(1).FaceColor = [0.85 0.25 0.25];
b2(2).FaceColor = [0.15 0.45 0.85];
set(gca, 'XTickLabel', scen_short, 'FontSize', 10);
ylabel('Valid Predictive Firing Window [%]');
title('Coincidence Fire-Gate Availability (Higher is Better)');
legend('Baseline PID', 'Proposed DOB + Whip Damping', 'Location', 'northeast');
grid on;

exportgraphics(fig1, 'fig1_scenario_shootout.png', 'Resolution', 300);

%% Export Figure 2: Scenario 1 Slew Step & Scenario 4 Severe Double-Tap
fig2 = figure('Name', 'Slew Step & Double-Tap Recoil Performance', 'Color', 'w', 'Position', [120 70 1150 720]);

subplot(2,2,1);
plot(summary(1,1).t, summary(1,1).ea/1e-3, 'r-', 'LineWidth', 1.2); hold on;
plot(summary(1,2).t, summary(1,2).ea/1e-3, 'b-', 'LineWidth', 1.5);
xlim([1.8 4.0]); ylim([-20 280]); grid on;
xlabel('Time [s]'); ylabel('Azimuth Error [mrad]');
title('Scenario 1: 15\circ (262 mrad) Target Acquisition Slew');
legend('Baseline PID', 'Proposed DOB', 'Location', 'northeast');

subplot(2,2,2);
plot(summary(1,1).t, summary(1,1).ea/1e-3, 'r-', 'LineWidth', 1.2); hold on;
plot(summary(1,2).t, summary(1,2).ea/1e-3, 'b-', 'LineWidth', 1.5);
yline(0.25, 'g--', 'LineWidth', 1.1); yline(-0.25, 'g--', 'LineWidth', 1.1);
xlim([3.0 15.0]); ylim([-1.0 1.0]); grid on;
xlabel('Time [s]'); ylabel('Azimuth Error [mrad]');
title('Scenario 1: Post-Slew Hold & Stribeck Friction Rejection');
legend('Baseline PID', 'Proposed DOB', '\pm0.25 mrad Gate', 'Location', 'northeast');

subplot(2,2,3);
plot(summary(4,1).t, summary(4,1).em/1e-3, 'r-', 'LineWidth', 1.0); hold on;
plot(summary(4,2).t, summary(4,2).em/1e-3, 'b-', 'LineWidth', 1.3);
ylim([-35 35]); grid on;
xlabel('Time [s]'); ylabel('Muzzle Elevation Error [mrad]');
title('Scenario 4: ISO Class E + Double-Tap Recoil (3.5 s & 9.5 s)');
legend('Baseline PID', 'Proposed DOB + Whip Damping', 'Location', 'northeast');

subplot(2,2,4);
stairs(summary(4,1).t, summary(4,1).fp*0.85, 'r-', 'LineWidth', 1.2); hold on;
stairs(summary(4,2).t, summary(4,2).fp*1.00, 'b-', 'LineWidth', 1.4);
ylim([-0.1 1.25]); grid on;
xlabel('Time [s]'); ylabel('Fire Permit [1 = Valid]');
title('Scenario 4: Double-Tap Re-Engagement Firing Windows');
legend('Baseline PID Permit', 'Proposed DOB + Whip Permit', 'Location', 'best');

exportgraphics(fig2, 'fig2_slew_and_doubletap.png', 'Resolution', 300);

fprintf('Saved high-resolution plots: fig1_scenario_shootout.png & fig2_slew_and_doubletap.png\n');