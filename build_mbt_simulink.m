%% build_mbt_simulink.m
% Step 4: Programmatically builds, wires, arranges, and saves the complete
%         visual Simulink model 'MBT_Turret_Stabilization.slx'.

if ~exist('mbt', 'var') || ~exist('ctrl', 'var')
    controller_design;
end

%% 1. Prepare Time-Series Inputs for Simulink 'From Workspace' Blocks
ts_psi_ref         = timeseries(psi_ref, t);
ts_theta_ref       = timeseries(theta_ref, t);
ts_theta_hull      = timeseries(theta_hull, t);
ts_theta_hull_dot  = timeseries(theta_hull_dot, t);
ts_theta_hull_ddot = timeseries(theta_hull_ddot, t);
ts_phi_hull        = timeseries(phi_hull, t);
ts_phi_hull_dot    = timeseries(phi_hull_dot, t);
ts_z_hull_ddot     = timeseries(z_hull_ddot, t);
ts_F_recoil        = timeseries(F_recoil, t);

% Toggle variable in Base Workspace: 1 = Baseline PID, 2 = Proposed DOB + Whip
controller_mode = 2;

%% 2. Create Clean Simulink Model
modelName = 'MBT_Turret_Stabilization';
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if exist([modelName '.slx'], 'file')
    delete([modelName '.slx']);
end

new_system(modelName);
open_system(modelName);

set_param(modelName, 'SolverType', 'Fixed-step', ...
                     'Solver', 'ode4', ...
                     'FixedStep', num2str(mbt.sim.dt), ...
                     'StopTime', num2str(mbt.sim.t_end));

%% 3. Top-Level Blocks & Subsystems
add_block('simulink/Sources/Constant', [modelName '/Mode_Select_1PID_2DOB'], ...
          'Value', 'controller_mode');

add_block('simulink/Ports & Subsystems/Subsystem', [modelName '/Terrain_&_Target_Inputs']);
add_block('simulink/Ports & Subsystems/Subsystem', [modelName '/Controller_A_Baseline_PID']);
add_block('simulink/Ports & Subsystems/Subsystem', [modelName '/Controller_B_Proposed_DOB_Whip']);
add_block('simulink/Signal Routing/Multiport Switch', [modelName '/Control_Mode_Switch'], ...
          'Inputs', '2', 'DataPortOrder', 'One-based contiguous');
add_block('simulink/Ports & Subsystems/Subsystem', [modelName '/2Axis_Turret_&_Barrel_Plant']);
add_block('simulink/Ports & Subsystems/Subsystem', [modelName '/Predictive_Coincidence_Gate']);

add_block('simulink/Math Operations/Sum', [modelName '/Err_Az_Sum'], 'Inputs', '+-');
add_block('simulink/Math Operations/Sum', [modelName '/Err_Breech_Sum'], 'Inputs', '+-');
add_block('simulink/Math Operations/Sum', [modelName '/Err_Muzzle_Sum'], 'Inputs', '+-');

add_block('simulink/Math Operations/Gain', [modelName '/To_mrad_Az'], 'Gain', '1000');
add_block('simulink/Math Operations/Gain', [modelName '/To_mrad_Muzzle'], 'Gain', '1000');
add_block('simulink/Math Operations/Gain', [modelName '/To_mrad_Whip'], 'Gain', '1000');

add_block('simulink/Sinks/Scope', [modelName '/Scope_Muzzle_Error_mrad']);
add_block('simulink/Sinks/Scope', [modelName '/Scope_Azimuth_Error_mrad']);
add_block('simulink/Sinks/Scope', [modelName '/Scope_Barrel_Whip_mrad']);
add_block('simulink/Sinks/Scope', [modelName '/Scope_Fire_Permit']);

add_block('simulink/Sinks/To Workspace', [modelName '/Log_Err_Muzzle'], ...
          'VariableName', 'slx_err_muzzle', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Err_Az'], ...
          'VariableName', 'slx_err_az', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Fire_Permit'], ...
          'VariableName', 'slx_fire_permit', 'SaveFormat', 'Timeseries');

%% 4. Populate Subsystem 1: Terrain_&_Target_Inputs
subIn = [modelName '/Terrain_&_Target_Inputs'];
Simulink.SubSystem.deleteContents(subIn);

inVars = {'ts_psi_ref', 'ts_theta_ref', 'ts_theta_hull', 'ts_theta_hull_dot', ...
          'ts_theta_hull_ddot', 'ts_phi_hull', 'ts_phi_hull_dot', 'ts_z_hull_ddot', 'ts_F_recoil'};
outNames = {'psi_ref', 'theta_ref', 'theta_hull', 'theta_hull_dot', ...
            'theta_hull_ddot', 'phi_hull', 'phi_hull_dot', 'z_hull_ddot', 'F_recoil'};

for idx = 1:length(inVars)
    add_block('simulink/Sources/From Workspace', [subIn '/FW_' outNames{idx}], ...
              'VariableName', inVars{idx});
    add_block('simulink/Sinks/Out1', [subIn '/' outNames{idx}]);
    add_line(subIn, ['FW_' outNames{idx} '/1'], [outNames{idx} '/1']);
end
Simulink.BlockDiagram.arrangeSystem(subIn);

%% 5. Populate Subsystem 2: 2Axis_Turret_&_Barrel_Plant
subP = [modelName '/2Axis_Turret_&_Barrel_Plant'];
Simulink.SubSystem.deleteContents(subP);

pIn = {'V_az', 'V_el', 'theta_hull', 'theta_hull_dot', 'theta_hull_ddot', ...
       'phi_hull', 'phi_hull_dot', 'z_hull_ddot', 'F_recoil'};
for idx = 1:length(pIn)
    add_block('simulink/Sources/In1', [subP '/' pIn{idx}]);
end

pOut = {'psi_inert', 'omega_az_meas', 'i_az', 'theta_inert', ...
        'omega_el_meas', 'i_el', 'muzzle_inert', 'whip'};
for idx = 1:length(pOut)
    add_block('simulink/Sinks/Out1', [subP '/' pOut{idx}]);
end

% Azimuth Electrical + Mechanical Integrators
add_block('simulink/Signal Routing/Mux', [subP '/Mux_di_az'], 'Inputs', '3');
add_block('simulink/User-Defined Functions/Fcn', [subP '/Fcn_di_az'], ...
          'Expr', '(u[1] - mbt.motor_az.Ra*u[2] - mbt.motor_az.Ke*mbt.az.N_gear*u[3]) / mbt.motor_az.La');
add_block('simulink/Continuous/Integrator', [subP '/Int_i_az'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', 'mbt.motor_az.I_max', ...
          'LowerSaturationLimit', '-mbt.motor_az.I_max');

add_block('simulink/Signal Routing/Mux', [subP '/Mux_psi_ddot'], 'Inputs', '5');
expr_psi = ['(ctrl.az.K_eff*u[2] + u[3]*mbt.recoil.offset_y - mbt.az.J_load*u[4]*u[5] ' ...
            '- mbt.az.b_visc*u[1] - (mbt.az.T_coulomb + (mbt.az.T_stiction - mbt.az.T_coulomb)*' ...
            'exp(-(u[1]/mbt.az.v_stribeck)^2))*tanh(u[1]/1e-4)) / mbt.az.J_eq'];
add_block('simulink/User-Defined Functions/Fcn', [subP '/Fcn_psi_ddot'], 'Expr', expr_psi);
add_block('simulink/Continuous/Integrator', [subP '/Int_psi_dot']);
add_block('simulink/Continuous/Integrator', [subP '/Int_psi_rel']);

% Elevation Electrical + Mechanical Integrators
add_block('simulink/Signal Routing/Mux', [subP '/Mux_di_el'], 'Inputs', '3');
add_block('simulink/User-Defined Functions/Fcn', [subP '/Fcn_di_el'], ...
          'Expr', '(u[1] - mbt.motor_el.Ra*u[2] - mbt.motor_el.Ke*mbt.el.N_gear*u[3]) / mbt.motor_el.La');
add_block('simulink/Continuous/Integrator', [subP '/Int_i_el'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', 'mbt.motor_el.I_max', ...
          'LowerSaturationLimit', '-mbt.motor_el.I_max');

add_block('simulink/Signal Routing/Mux', [subP '/Mux_theta_ddot'], 'Inputs', '6');
expr_theta = ['(ctrl.el.K_eff*u[2] + u[3]*mbt.recoil.offset_z ' ...
              '- mbt.el.mass*mbt.el.e_cg*(u[4] + mbt.const.g*(cos(u[5]) - cos(deg2rad(mbt.scen.el_cmd_deg)))) ' ...
              '- mbt.el.J_load*u[6] - mbt.el.b_visc*u[1] ' ...
              '- (mbt.el.T_coulomb + (mbt.el.T_stiction - mbt.el.T_coulomb)*' ...
              'exp(-(u[1]/mbt.el.v_stribeck)^2))*tanh(u[1]/1e-4)) / mbt.el.J_eq'];
add_block('simulink/User-Defined Functions/Fcn', [subP '/Fcn_theta_ddot'], 'Expr', expr_theta);
add_block('simulink/Continuous/Integrator', [subP '/Int_theta_dot']);
add_block('simulink/Continuous/Integrator', [subP '/Int_theta_rel'], ...
          'InitialCondition', 'deg2rad(mbt.scen.el_cmd_deg)', ...
          'LimitOutput', 'on', 'UpperSaturationLimit', 'mbt.el.max_angle', ...
          'LowerSaturationLimit', 'mbt.el.min_angle');

% Flexible Barrel Whip Integrators
add_block('simulink/Math Operations/Sum', [subP '/Sum_theta_inert_ddot'], 'Inputs', '++');
add_block('simulink/Signal Routing/Mux', [subP '/Mux_whip_ddot'], 'Inputs', '5');
expr_whip = ['-mbt.barrel.wn_1^2*u[1] - 2*mbt.barrel.zeta_1*mbt.barrel.wn_1*u[2] + ' ...
             '(mbt.barrel.wn_1^2)*(mbt.barrel.k_acc*u[3] + mbt.barrel.k_heave*u[4] + mbt.barrel.k_recoil*u[5])'];
add_block('simulink/User-Defined Functions/Fcn', [subP '/Fcn_whip_ddot'], 'Expr', expr_whip);
add_block('simulink/Continuous/Integrator', [subP '/Int_whip_dot']);
add_block('simulink/Continuous/Integrator', [subP '/Int_whip']);

% Kinematics & Gyro Sensor Noise
add_block('simulink/Signal Routing/Mux', [subP '/Mux_kin'], 'Inputs', '6');
add_block('simulink/User-Defined Functions/Fcn', [subP '/Fcn_psi_inert'], 'Expr', 'u[1] - u[2]*sin(u[3])');
add_block('simulink/User-Defined Functions/Fcn', [subP '/Fcn_omega_az'], 'Expr', 'u[4] - u[5]*sin(u[3])');
add_block('simulink/Math Operations/Sum', [subP '/Sum_theta_inert'], 'Inputs', '++');
add_block('simulink/Math Operations/Sum', [subP '/Sum_omega_el'], 'Inputs', '++');
add_block('simulink/Math Operations/Sum', [subP '/Sum_muzzle_inert'], 'Inputs', '++');

add_block('simulink/Sources/Band-Limited White Noise', [subP '/Noise_Gyro_Az'], ...
          'Cov', 'mbt.sensor.gyro_noise^2 * mbt.sim.dt', 'Ts', 'mbt.sim.dt', 'Seed', '101');
add_block('simulink/Sources/Band-Limited White Noise', [subP '/Noise_Gyro_El'], ...
          'Cov', 'mbt.sensor.gyro_noise^2 * mbt.sim.dt', 'Ts', 'mbt.sim.dt', 'Seed', '202');
add_block('simulink/Math Operations/Sum', [subP '/Sum_Gyro_Az_Noise'], 'Inputs', '++');
add_block('simulink/Math Operations/Sum', [subP '/Sum_Gyro_El_Noise'], 'Inputs', '++');

% Wire Plant Connections
add_line(subP, 'V_az/1', 'Mux_di_az/1');
add_line(subP, 'Int_i_az/1', 'Mux_di_az/2');
add_line(subP, 'Int_psi_dot/1', 'Mux_di_az/3');
add_line(subP, 'Mux_di_az/1', 'Fcn_di_az/1');
add_line(subP, 'Fcn_di_az/1', 'Int_i_az/1');

add_line(subP, 'Int_psi_dot/1', 'Mux_psi_ddot/1');
add_line(subP, 'Int_i_az/1', 'Mux_psi_ddot/2');
add_line(subP, 'F_recoil/1', 'Mux_psi_ddot/3');
add_line(subP, 'phi_hull_dot/1', 'Mux_psi_ddot/4');
add_line(subP, 'theta_hull_dot/1', 'Mux_psi_ddot/5');
add_line(subP, 'Mux_psi_ddot/1', 'Fcn_psi_ddot/1');
add_line(subP, 'Fcn_psi_ddot/1', 'Int_psi_dot/1');
add_line(subP, 'Int_psi_dot/1', 'Int_psi_rel/1');

add_line(subP, 'V_el/1', 'Mux_di_el/1');
add_line(subP, 'Int_i_el/1', 'Mux_di_el/2');
add_line(subP, 'Int_theta_dot/1', 'Mux_di_el/3');
add_line(subP, 'Mux_di_el/1', 'Fcn_di_el/1');
add_line(subP, 'Fcn_di_el/1', 'Int_i_el/1');

add_line(subP, 'theta_hull/1', 'Sum_theta_inert/1');
add_line(subP, 'Int_theta_rel/1', 'Sum_theta_inert/2');

add_line(subP, 'Int_theta_dot/1', 'Mux_theta_ddot/1');
add_line(subP, 'Int_i_el/1', 'Mux_theta_ddot/2');
add_line(subP, 'F_recoil/1', 'Mux_theta_ddot/3');
add_line(subP, 'z_hull_ddot/1', 'Mux_theta_ddot/4');
add_line(subP, 'Sum_theta_inert/1', 'Mux_theta_ddot/5');
add_line(subP, 'theta_hull_ddot/1', 'Mux_theta_ddot/6');
add_line(subP, 'Mux_theta_ddot/1', 'Fcn_theta_ddot/1');
add_line(subP, 'Fcn_theta_ddot/1', 'Int_theta_dot/1');
add_line(subP, 'Int_theta_dot/1', 'Int_theta_rel/1');

add_line(subP, 'theta_hull_ddot/1', 'Sum_theta_inert_ddot/1');
add_line(subP, 'Fcn_theta_ddot/1', 'Sum_theta_inert_ddot/2');

add_line(subP, 'Int_whip/1', 'Mux_whip_ddot/1');
add_line(subP, 'Int_whip_dot/1', 'Mux_whip_ddot/2');
add_line(subP, 'Sum_theta_inert_ddot/1', 'Mux_whip_ddot/3');
add_line(subP, 'z_hull_ddot/1', 'Mux_whip_ddot/4');
add_line(subP, 'F_recoil/1', 'Mux_whip_ddot/5');
add_line(subP, 'Mux_whip_ddot/1', 'Fcn_whip_ddot/1');
add_line(subP, 'Fcn_whip_ddot/1', 'Int_whip_dot/1');
add_line(subP, 'Int_whip_dot/1', 'Int_whip/1');

add_line(subP, 'Int_psi_rel/1', 'Mux_kin/1');
add_line(subP, 'phi_hull/1', 'Mux_kin/2');
add_line(subP, 'Int_theta_rel/1', 'Mux_kin/3');
add_line(subP, 'Int_psi_dot/1', 'Mux_kin/4');
add_line(subP, 'phi_hull_dot/1', 'Mux_kin/5');
add_line(subP, 'theta_hull_dot/1', 'Mux_kin/6');
add_line(subP, 'Mux_kin/1', 'Fcn_psi_inert/1');
add_line(subP, 'Mux_kin/1', 'Fcn_omega_az/1');

add_line(subP, 'Fcn_omega_az/1', 'Sum_Gyro_Az_Noise/1');
add_line(subP, 'Noise_Gyro_Az/1', 'Sum_Gyro_Az_Noise/2');

add_line(subP, 'theta_hull_dot/1', 'Sum_omega_el/1');
add_line(subP, 'Int_theta_dot/1', 'Sum_omega_el/2');
add_line(subP, 'Sum_omega_el/1', 'Sum_Gyro_El_Noise/1');
add_line(subP, 'Noise_Gyro_El/1', 'Sum_Gyro_El_Noise/2');

add_line(subP, 'Sum_theta_inert/1', 'Sum_muzzle_inert/1');
add_line(subP, 'Int_whip/1', 'Sum_muzzle_inert/2');

add_line(subP, 'Fcn_psi_inert/1', 'psi_inert/1');
add_line(subP, 'Sum_Gyro_Az_Noise/1', 'omega_az_meas/1');
add_line(subP, 'Int_i_az/1', 'i_az/1');
add_line(subP, 'Sum_theta_inert/1', 'theta_inert/1');
add_line(subP, 'Sum_Gyro_El_Noise/1', 'omega_el_meas/1');
add_line(subP, 'Int_i_el/1', 'i_el/1');
add_line(subP, 'Sum_muzzle_inert/1', 'muzzle_inert/1');
add_line(subP, 'Int_whip/1', 'whip/1');

Simulink.BlockDiagram.arrangeSystem(subP);

%% 6. Populate Subsystem 3: Controller_A_Baseline_PID
subPID = [modelName '/Controller_A_Baseline_PID'];
Simulink.SubSystem.deleteContents(subPID);

cIn = {'err_az', 'omega_az', 'i_az', 'err_breech', 'omega_el', 'i_el', 'z_hull_ddot', 'F_recoil'};
for idx = 1:length(cIn)
    add_block('simulink/Sources/In1', [subPID '/' cIn{idx}]);
end
add_block('simulink/Sinks/Out1', [subPID '/Ctrl_Bus_Out']);
add_block('simulink/Signal Routing/Mux', [subPID '/Mux_Out'], 'Inputs', '4');

% Azimuth PID
add_block('simulink/Math Operations/Gain', [subPID '/Kp_pos_az'], 'Gain', 'ctrl.pid.az.Kp_pos');
add_block('simulink/Math Operations/Gain', [subPID '/Ki_pos_az'], 'Gain', 'ctrl.pid.az.Ki_pos');
add_block('simulink/Continuous/Integrator', [subPID '/Int_pos_az'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', 'ctrl.pid.az.int_lim', ...
          'LowerSaturationLimit', '-ctrl.pid.az.int_lim');
add_block('simulink/Continuous/Transfer Fcn', [subPID '/Deriv_pos_az'], ...
          'Numerator', '[ctrl.pid.az.Kd_pos 0]', 'Denominator', '[0.005 1]');
add_block('simulink/Math Operations/Sum', [subPID '/Sum_w_az'], 'Inputs', '+++');
add_block('simulink/Discontinuities/Saturation', [subPID '/Sat_w_az'], ...
          'UpperLimit', 'mbt.az.slew_max', 'LowerLimit', '-mbt.az.slew_max');

add_block('simulink/Math Operations/Sum', [subPID '/Sum_ew_az'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [subPID '/Kp_rate_az'], 'Gain', 'ctrl.pid.az.Kp_rate');
add_block('simulink/Math Operations/Gain', [subPID '/Ki_rate_az'], 'Gain', 'ctrl.pid.az.Ki_rate');
add_block('simulink/Continuous/Integrator', [subPID '/Int_rate_az'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', 'mbt.motor_az.V_max', ...
          'LowerSaturationLimit', '-mbt.motor_az.V_max');
add_block('simulink/Math Operations/Sum', [subPID '/Sum_V_az'], 'Inputs', '++');
add_block('simulink/Discontinuities/Saturation', [subPID '/Sat_V_az'], ...
          'UpperLimit', 'mbt.motor_az.V_max', 'LowerLimit', '-mbt.motor_az.V_max');

% Elevation PID
add_block('simulink/Math Operations/Gain', [subPID '/Kp_pos_el'], 'Gain', 'ctrl.pid.el.Kp_pos');
add_block('simulink/Math Operations/Gain', [subPID '/Ki_pos_el'], 'Gain', 'ctrl.pid.el.Ki_pos');
add_block('simulink/Continuous/Integrator', [subPID '/Int_pos_el'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', 'ctrl.pid.el.int_lim', ...
          'LowerSaturationLimit', '-ctrl.pid.el.int_lim');
add_block('simulink/Continuous/Transfer Fcn', [subPID '/Deriv_pos_el'], ...
          'Numerator', '[ctrl.pid.el.Kd_pos 0]', 'Denominator', '[0.005 1]');
add_block('simulink/Math Operations/Sum', [subPID '/Sum_w_el'], 'Inputs', '+++');
add_block('simulink/Discontinuities/Saturation', [subPID '/Sat_w_el'], ...
          'UpperLimit', 'mbt.el.slew_max', 'LowerLimit', '-mbt.el.slew_max');

add_block('simulink/Math Operations/Sum', [subPID '/Sum_ew_el'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [subPID '/Kp_rate_el'], 'Gain', 'ctrl.pid.el.Kp_rate');
add_block('simulink/Math Operations/Gain', [subPID '/Ki_rate_el'], 'Gain', 'ctrl.pid.el.Ki_rate');
add_block('simulink/Continuous/Integrator', [subPID '/Int_rate_el'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', 'mbt.motor_el.V_max', ...
          'LowerSaturationLimit', '-mbt.motor_el.V_max');
add_block('simulink/Math Operations/Sum', [subPID '/Sum_V_el'], 'Inputs', '++');
add_block('simulink/Discontinuities/Saturation', [subPID '/Sat_V_el'], ...
          'UpperLimit', 'mbt.motor_el.V_max', 'LowerLimit', '-mbt.motor_el.V_max');

% Wire PID
add_line(subPID, 'err_az/1', 'Kp_pos_az/1');
add_line(subPID, 'err_az/1', 'Int_pos_az/1');
add_line(subPID, 'Int_pos_az/1', 'Ki_pos_az/1');
add_line(subPID, 'err_az/1', 'Deriv_pos_az/1');
add_line(subPID, 'Kp_pos_az/1', 'Sum_w_az/1');
add_line(subPID, 'Ki_pos_az/1', 'Sum_w_az/2');
add_line(subPID, 'Deriv_pos_az/1', 'Sum_w_az/3');
add_line(subPID, 'Sum_w_az/1', 'Sat_w_az/1');

add_line(subPID, 'Sat_w_az/1', 'Sum_ew_az/1');
add_line(subPID, 'omega_az/1', 'Sum_ew_az/2');
add_line(subPID, 'Sum_ew_az/1', 'Kp_rate_az/1');
add_line(subPID, 'Sum_ew_az/1', 'Ki_rate_az/1');
add_line(subPID, 'Ki_rate_az/1', 'Int_rate_az/1');
add_line(subPID, 'Kp_rate_az/1', 'Sum_V_az/1');
add_line(subPID, 'Int_rate_az/1', 'Sum_V_az/2');
add_line(subPID, 'Sum_V_az/1', 'Sat_V_az/1');

add_line(subPID, 'err_breech/1', 'Kp_pos_el/1');
add_line(subPID, 'err_breech/1', 'Int_pos_el/1');
add_line(subPID, 'Int_pos_el/1', 'Ki_pos_el/1');
add_line(subPID, 'err_breech/1', 'Deriv_pos_el/1');
add_line(subPID, 'Kp_pos_el/1', 'Sum_w_el/1');
add_line(subPID, 'Ki_pos_el/1', 'Sum_w_el/2');
add_line(subPID, 'Deriv_pos_el/1', 'Sum_w_el/3');
add_line(subPID, 'Sum_w_el/1', 'Sat_w_el/1');

add_line(subPID, 'Sat_w_el/1', 'Sum_ew_el/1');
add_line(subPID, 'omega_el/1', 'Sum_ew_el/2');
add_line(subPID, 'Sum_ew_el/1', 'Kp_rate_el/1');
add_line(subPID, 'Sum_ew_el/1', 'Ki_rate_el/1');
add_line(subPID, 'Ki_rate_el/1', 'Int_rate_el/1');
add_line(subPID, 'Kp_rate_el/1', 'Sum_V_el/1');
add_line(subPID, 'Int_rate_el/1', 'Sum_V_el/2');
add_line(subPID, 'Sum_V_el/1', 'Sat_V_el/1');

add_line(subPID, 'Sat_V_az/1', 'Mux_Out/1');
add_line(subPID, 'Sat_V_el/1', 'Mux_Out/2');
add_line(subPID, 'err_breech/1', 'Mux_Out/3');
add_line(subPID, 'omega_el/1', 'Mux_Out/4');
add_line(subPID, 'Mux_Out/1', 'Ctrl_Bus_Out/1');

Simulink.BlockDiagram.arrangeSystem(subPID);

%% 7. Populate Subsystem 4: Controller_B_Proposed_DOB_Whip
subDOB = [modelName '/Controller_B_Proposed_DOB_Whip'];
Simulink.SubSystem.deleteContents(subDOB);

for idx = 1:length(cIn)
    add_block('simulink/Sources/In1', [subDOB '/' cIn{idx}]);
end
add_block('simulink/Sinks/Out1', [subDOB '/Ctrl_Bus_Out']);
add_block('simulink/Signal Routing/Mux', [subDOB '/Mux_Out'], 'Inputs', '4');

% Azimuth DOB + Position/Rate Loop
wQa = ctrl.dob.az.wQ; zQa = ctrl.dob.az.zetaQ;
add_block('simulink/Continuous/Transfer Fcn', [subDOB '/DOB_J_az'], ...
          'Numerator', mat2str([mbt.az.J_eq*(wQa^2), 0]), ...
          'Denominator', mat2str([1, 2*zQa*wQa, wQa^2]));
add_block('simulink/Continuous/Transfer Fcn', [subDOB '/DOB_b_az'], ...
          'Numerator', mat2str([mbt.az.b_visc*(wQa^2)]), ...
          'Denominator', mat2str([1, 2*zQa*wQa, wQa^2]));
add_block('simulink/Continuous/Transfer Fcn', [subDOB '/DOB_T_az'], ...
          'Numerator', mat2str([ctrl.az.K_eff*(wQa^2)]), ...
          'Denominator', mat2str([1, 2*zQa*wQa, wQa^2]));
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_Tdist_az'], 'Inputs', '++-');
add_block('simulink/Math Operations/Gain', [subDOB '/Vff_Gain_az'], ...
          'Gain', '-mbt.motor_az.Ra / ctrl.az.K_eff');

add_block('simulink/Math Operations/Gain', [subDOB '/Kp_pos_az'], 'Gain', 'ctrl.dob.az.Kp_pos');
add_block('simulink/Math Operations/Gain', [subDOB '/Ki_pos_az'], 'Gain', 'ctrl.dob.az.Ki_pos');
add_block('simulink/Continuous/Integrator', [subDOB '/Int_pos_az'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', 'ctrl.dob.az.int_lim', ...
          'LowerSaturationLimit', '-ctrl.dob.az.int_lim');
add_block('simulink/Continuous/Transfer Fcn', [subDOB '/Deriv_pos_az'], ...
          'Numerator', '[ctrl.dob.az.Kd_pos 0]', 'Denominator', '[0.005 1]');
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_w_az'], 'Inputs', '+++');
add_block('simulink/Discontinuities/Saturation', [subDOB '/Sat_w_az'], ...
          'UpperLimit', 'mbt.az.slew_max', 'LowerLimit', '-mbt.az.slew_max');

add_block('simulink/Math Operations/Sum', [subDOB '/Sum_ew_az'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [subDOB '/Kp_rate_az'], 'Gain', 'ctrl.dob.az.Kp_rate');
add_block('simulink/Math Operations/Gain', [subDOB '/Ki_rate_az'], 'Gain', 'ctrl.dob.az.Ki_rate');
add_block('simulink/Continuous/Integrator', [subDOB '/Int_rate_az'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', '120', 'LowerSaturationLimit', '-120');
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_V_az'], 'Inputs', '+++');
add_block('simulink/Discontinuities/Saturation', [subDOB '/Sat_V_az'], ...
          'UpperLimit', 'mbt.motor_az.V_max', 'LowerLimit', '-mbt.motor_az.V_max');

% Elevation DOB + Flexible Barrel-Whip Observer + Active Modal Damping
wQe = ctrl.dob.el.wQ; zQe = ctrl.dob.el.zetaQ;
add_block('simulink/Continuous/Transfer Fcn', [subDOB '/DOB_J_el'], ...
          'Numerator', mat2str([mbt.el.J_eq*(wQe^2), 0]), ...
          'Denominator', mat2str([1, 2*zQe*wQe, wQe^2]));
add_block('simulink/Continuous/Transfer Fcn', [subDOB '/DOB_b_el'], ...
          'Numerator', mat2str([mbt.el.b_visc*(wQe^2)]), ...
          'Denominator', mat2str([1, 2*zQe*wQe, wQe^2]));
add_block('simulink/Continuous/Transfer Fcn', [subDOB '/DOB_T_el'], ...
          'Numerator', mat2str([ctrl.el.K_eff*(wQe^2)]), ...
          'Denominator', mat2str([1, 2*zQe*wQe, wQe^2]));
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_Tdist_el'], 'Inputs', '++-');
add_block('simulink/Math Operations/Gain', [subDOB '/Vff_Gain_el'], ...
          'Gain', '-mbt.motor_el.Ra / ctrl.el.K_eff');

add_block('simulink/Math Operations/Gain', [subDOB '/Inv_Jel'], 'Gain', '1 / mbt.el.J_eq');
add_block('simulink/Math Operations/Gain', [subDOB '/Gain_kacc'], 'Gain', 'mbt.barrel.k_acc');
add_block('simulink/Math Operations/Gain', [subDOB '/Gain_kheave'], 'Gain', 'mbt.barrel.k_heave');
add_block('simulink/Math Operations/Gain', [subDOB '/Gain_krecoil'], 'Gain', 'mbt.barrel.k_recoil');
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_Whip_Exc'], 'Inputs', '+++');
add_block('simulink/Continuous/State-Space', [subDOB '/Barrel_Whip_Observer'], ...
          'A', 'ctrl.whip.A', 'B', 'ctrl.whip.B', 'C', 'eye(2)', 'D', 'zeros(2,1)');
add_block('simulink/Signal Routing/Demux', [subDOB '/Demux_Whip'], 'Outputs', '2');

add_block('simulink/Continuous/Transfer Fcn', [subDOB '/LPF_Whip_Pos'], ...
          'Numerator', '[ctrl.whip.wc_lpf]', 'Denominator', '[1 ctrl.whip.wc_lpf]');
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_Muzzle_Comp'], 'Inputs', '+-');
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_Muzzle_Full'], 'Inputs', '+-');
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_Omega_Muzzle'], 'Inputs', '++');

add_block('simulink/Math Operations/Gain', [subDOB '/Kp_pos_el'], 'Gain', 'ctrl.dob.el.Kp_pos');
add_block('simulink/Math Operations/Gain', [subDOB '/Ki_pos_el'], 'Gain', 'ctrl.dob.el.Ki_pos');
add_block('simulink/Continuous/Integrator', [subDOB '/Int_pos_el'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', 'ctrl.dob.el.int_lim', ...
          'LowerSaturationLimit', '-ctrl.dob.el.int_lim');
add_block('simulink/Continuous/Transfer Fcn', [subDOB '/Deriv_pos_el'], ...
          'Numerator', '[ctrl.dob.el.Kd_pos 0]', 'Denominator', '[0.005 1]');
add_block('simulink/Math Operations/Gain', [subDOB '/K_vel_damp'], 'Gain', 'ctrl.whip.K_vel_damp');
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_w_el'], 'Inputs', '++++');
add_block('simulink/Discontinuities/Saturation', [subDOB '/Sat_w_el'], ...
          'UpperLimit', 'mbt.el.slew_max', 'LowerLimit', '-mbt.el.slew_max');

add_block('simulink/Math Operations/Sum', [subDOB '/Sum_ew_el'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [subDOB '/Kp_rate_el'], 'Gain', 'ctrl.dob.el.Kp_rate');
add_block('simulink/Math Operations/Gain', [subDOB '/Ki_rate_el'], 'Gain', 'ctrl.dob.el.Ki_rate');
add_block('simulink/Continuous/Integrator', [subDOB '/Int_rate_el'], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', '120', 'LowerSaturationLimit', '-120');
add_block('simulink/Math Operations/Sum', [subDOB '/Sum_V_el'], 'Inputs', '+++');
add_block('simulink/Discontinuities/Saturation', [subDOB '/Sat_V_el'], ...
          'UpperLimit', 'mbt.motor_el.V_max', 'LowerLimit', '-mbt.motor_el.V_max');

% Wire DOB + Whip Controller
add_line(subDOB, 'omega_az/1', 'DOB_J_az/1');
add_line(subDOB, 'omega_az/1', 'DOB_b_az/1');
add_line(subDOB, 'i_az/1', 'DOB_T_az/1');
add_line(subDOB, 'DOB_J_az/1', 'Sum_Tdist_az/1');
add_line(subDOB, 'DOB_b_az/1', 'Sum_Tdist_az/2');
add_line(subDOB, 'DOB_T_az/1', 'Sum_Tdist_az/3');
add_line(subDOB, 'Sum_Tdist_az/1', 'Vff_Gain_az/1');

add_line(subDOB, 'err_az/1', 'Kp_pos_az/1');
add_line(subDOB, 'err_az/1', 'Int_pos_az/1');
add_line(subDOB, 'Int_pos_az/1', 'Ki_pos_az/1');
add_line(subDOB, 'err_az/1', 'Deriv_pos_az/1');
add_line(subDOB, 'Kp_pos_az/1', 'Sum_w_az/1');
add_line(subDOB, 'Ki_pos_az/1', 'Sum_w_az/2');
add_line(subDOB, 'Deriv_pos_az/1', 'Sum_w_az/3');
add_line(subDOB, 'Sum_w_az/1', 'Sat_w_az/1');

add_line(subDOB, 'Sat_w_az/1', 'Sum_ew_az/1');
add_line(subDOB, 'omega_az/1', 'Sum_ew_az/2');
add_line(subDOB, 'Sum_ew_az/1', 'Kp_rate_az/1');
add_line(subDOB, 'Sum_ew_az/1', 'Ki_rate_az/1');
add_line(subDOB, 'Ki_rate_az/1', 'Int_rate_az/1');
add_line(subDOB, 'Kp_rate_az/1', 'Sum_V_az/1');
add_line(subDOB, 'Int_rate_az/1', 'Sum_V_az/2');
add_line(subDOB, 'Vff_Gain_az/1', 'Sum_V_az/3');
add_line(subDOB, 'Sum_V_az/1', 'Sat_V_az/1');

add_line(subDOB, 'omega_el/1', 'DOB_J_el/1');
add_line(subDOB, 'omega_el/1', 'DOB_b_el/1');
add_line(subDOB, 'i_el/1', 'DOB_T_el/1');
add_line(subDOB, 'DOB_J_el/1', 'Sum_Tdist_el/1');
add_line(subDOB, 'DOB_b_el/1', 'Sum_Tdist_el/2');
add_line(subDOB, 'DOB_T_el/1', 'Sum_Tdist_el/3');
add_line(subDOB, 'Sum_Tdist_el/1', 'Vff_Gain_el/1');

add_line(subDOB, 'DOB_J_el/1', 'Inv_Jel/1');
add_line(subDOB, 'Inv_Jel/1', 'Gain_kacc/1');
add_line(subDOB, 'z_hull_ddot/1', 'Gain_kheave/1');
add_line(subDOB, 'F_recoil/1', 'Gain_krecoil/1');
add_line(subDOB, 'Gain_kacc/1', 'Sum_Whip_Exc/1');
add_line(subDOB, 'Gain_kheave/1', 'Sum_Whip_Exc/2');
add_line(subDOB, 'Gain_krecoil/1', 'Sum_Whip_Exc/3');
add_line(subDOB, 'Sum_Whip_Exc/1', 'Barrel_Whip_Observer/1');
add_line(subDOB, 'Barrel_Whip_Observer/1', 'Demux_Whip/1');

add_line(subDOB, 'Demux_Whip/1', 'LPF_Whip_Pos/1');
add_line(subDOB, 'err_breech/1', 'Sum_Muzzle_Comp/1');
add_line(subDOB, 'LPF_Whip_Pos/1', 'Sum_Muzzle_Comp/2');

add_line(subDOB, 'err_breech/1', 'Sum_Muzzle_Full/1');
add_line(subDOB, 'Demux_Whip/1', 'Sum_Muzzle_Full/2');
add_line(subDOB, 'omega_el/1', 'Sum_Omega_Muzzle/1');
add_line(subDOB, 'Demux_Whip/2', 'Sum_Omega_Muzzle/2');

add_line(subDOB, 'Sum_Muzzle_Comp/1', 'Kp_pos_el/1');
add_line(subDOB, 'Sum_Muzzle_Comp/1', 'Int_pos_el/1');
add_line(subDOB, 'Int_pos_el/1', 'Ki_pos_el/1');
add_line(subDOB, 'err_breech/1', 'Deriv_pos_el/1');
add_line(subDOB, 'Demux_Whip/2', 'K_vel_damp/1');
add_line(subDOB, 'Kp_pos_el/1', 'Sum_w_el/1');
add_line(subDOB, 'Ki_pos_el/1', 'Sum_w_el/2');
add_line(subDOB, 'Deriv_pos_el/1', 'Sum_w_el/3');
add_line(subDOB, 'K_vel_damp/1', 'Sum_w_el/4');
add_line(subDOB, 'Sum_w_el/1', 'Sat_w_el/1');

add_line(subDOB, 'Sat_w_el/1', 'Sum_ew_el/1');
add_line(subDOB, 'omega_el/1', 'Sum_ew_el/2');
add_line(subDOB, 'Sum_ew_el/1', 'Kp_rate_el/1');
add_line(subDOB, 'Sum_ew_el/1', 'Ki_rate_el/1');
add_line(subDOB, 'Ki_rate_el/1', 'Int_rate_el/1');
add_line(subDOB, 'Kp_rate_el/1', 'Sum_V_el/1');
add_line(subDOB, 'Int_rate_el/1', 'Sum_V_el/2');
add_line(subDOB, 'Vff_Gain_el/1', 'Sum_V_el/3');
add_line(subDOB, 'Sum_V_el/1', 'Sat_V_el/1');

add_line(subDOB, 'Sat_V_az/1', 'Mux_Out/1');
add_line(subDOB, 'Sat_V_el/1', 'Mux_Out/2');
add_line(subDOB, 'Sum_Muzzle_Full/1', 'Mux_Out/3');
add_line(subDOB, 'Sum_Omega_Muzzle/1', 'Mux_Out/4');
add_line(subDOB, 'Mux_Out/1', 'Ctrl_Bus_Out/1');

Simulink.BlockDiagram.arrangeSystem(subDOB);

%% 8. Populate Subsystem 5: Predictive_Coincidence_Gate
subGate = [modelName '/Predictive_Coincidence_Gate'];
Simulink.SubSystem.deleteContents(subGate);

gIn = {'err_az', 'omega_az', 'err_el_est', 'omega_el_est'};
for idx = 1:length(gIn)
    add_block('simulink/Sources/In1', [subGate '/' gIn{idx}]);
end
add_block('simulink/Sinks/Out1', [subGate '/Fire_Permit']);

add_block('simulink/Math Operations/Gain', [subGate '/Lead_Az'], 'Gain', 'mbt.fire.lead_delay');
add_block('simulink/Math Operations/Sum', [subGate '/Pred_Err_Az'], 'Inputs', '+-');
add_block('simulink/Math Operations/Gain', [subGate '/Lead_El'], 'Gain', 'mbt.fire.lead_delay');
add_block('simulink/Math Operations/Sum', [subGate '/Pred_Err_El'], 'Inputs', '+-');

add_block('simulink/Math Operations/Abs', [subGate '/Abs_eAz']);
add_block('simulink/Math Operations/Abs', [subGate '/Abs_eEl']);
add_block('simulink/Math Operations/Abs', [subGate '/Abs_wAz']);
add_block('simulink/Math Operations/Abs', [subGate '/Abs_wEl']);

add_block('simulink/Logic and Bit Operations/Compare To Constant', [subGate '/Chk_eAz'], ...
          'relop', '<=', 'const', 'mbt.fire.err_gate');
add_block('simulink/Logic and Bit Operations/Compare To Constant', [subGate '/Chk_eEl'], ...
          'relop', '<=', 'const', 'mbt.fire.err_gate');
add_block('simulink/Logic and Bit Operations/Compare To Constant', [subGate '/Chk_wAz'], ...
          'relop', '<=', 'const', 'mbt.fire.rate_gate');
add_block('simulink/Logic and Bit Operations/Compare To Constant', [subGate '/Chk_wEl'], ...
          'relop', '<=', 'const', 'mbt.fire.rate_gate');

add_block('simulink/Logic and Bit Operations/Logical Operator', [subGate '/AND_Gate'], ...
          'Operator', 'AND', 'Inputs', '4');
add_block('simulink/Signal Attributes/Data Type Conversion', [subGate '/Bool_To_Double'], ...
          'OutDataTypeStr', 'double');

add_line(subGate, 'omega_az/1', 'Lead_Az/1');
add_line(subGate, 'err_az/1', 'Pred_Err_Az/1');
add_line(subGate, 'Lead_Az/1', 'Pred_Err_Az/2');
add_line(subGate, 'Pred_Err_Az/1', 'Abs_eAz/1');
add_line(subGate, 'Abs_eAz/1', 'Chk_eAz/1');

add_line(subGate, 'omega_el_est/1', 'Lead_El/1');
add_line(subGate, 'err_el_est/1', 'Pred_Err_El/1');
add_line(subGate, 'Lead_El/1', 'Pred_Err_El/2');
add_line(subGate, 'Pred_Err_El/1', 'Abs_eEl/1');
add_line(subGate, 'Abs_eEl/1', 'Chk_eEl/1');

add_line(subGate, 'omega_az/1', 'Abs_wAz/1');
add_line(subGate, 'Abs_wAz/1', 'Chk_wAz/1');
add_line(subGate, 'omega_el_est/1', 'Abs_wEl/1');
add_line(subGate, 'Abs_wEl/1', 'Chk_wEl/1');

add_line(subGate, 'Chk_eAz/1', 'AND_Gate/1');
add_line(subGate, 'Chk_eEl/1', 'AND_Gate/2');
add_line(subGate, 'Chk_wAz/1', 'AND_Gate/3');
add_line(subGate, 'Chk_wEl/1', 'AND_Gate/4');
add_line(subGate, 'AND_Gate/1', 'Bool_To_Double/1');
add_line(subGate, 'Bool_To_Double/1', 'Fire_Permit/1');

Simulink.BlockDiagram.arrangeSystem(subGate);

%% 9. Wire Top-Level Diagram
add_block('simulink/Signal Routing/Demux', [modelName '/Demux_Ctrl_Bus'], 'Outputs', '4');

add_line(modelName, 'Mode_Select_1PID_2DOB/1', 'Control_Mode_Switch/1');
add_line(modelName, 'Controller_A_Baseline_PID/1', 'Control_Mode_Switch/2');
add_line(modelName, 'Controller_B_Proposed_DOB_Whip/1', 'Control_Mode_Switch/3');
add_line(modelName, 'Control_Mode_Switch/1', 'Demux_Ctrl_Bus/1');

add_line(modelName, 'Demux_Ctrl_Bus/1', '2Axis_Turret_&_Barrel_Plant/1');
add_line(modelName, 'Demux_Ctrl_Bus/2', '2Axis_Turret_&_Barrel_Plant/2');
for idx = 3:9
    add_line(modelName, ['Terrain_&_Target_Inputs/' num2str(idx)], ...
             ['2Axis_Turret_&_Barrel_Plant/' num2str(idx)]);
end

add_line(modelName, 'Terrain_&_Target_Inputs/1', 'Err_Az_Sum/1');
add_line(modelName, '2Axis_Turret_&_Barrel_Plant/1', 'Err_Az_Sum/2');

add_line(modelName, 'Terrain_&_Target_Inputs/2', 'Err_Breech_Sum/1');
add_line(modelName, '2Axis_Turret_&_Barrel_Plant/4', 'Err_Breech_Sum/2');

add_line(modelName, 'Terrain_&_Target_Inputs/2', 'Err_Muzzle_Sum/1');
add_line(modelName, '2Axis_Turret_&_Barrel_Plant/7', 'Err_Muzzle_Sum/2');

ctrlSubs = {'Controller_A_Baseline_PID', 'Controller_B_Proposed_DOB_Whip'};
for cIdx = 1:2
    cName = ctrlSubs{cIdx};
    add_line(modelName, 'Err_Az_Sum/1', [cName '/1']);
    add_line(modelName, '2Axis_Turret_&_Barrel_Plant/2', [cName '/2']);
    add_line(modelName, '2Axis_Turret_&_Barrel_Plant/3', [cName '/3']);
    add_line(modelName, 'Err_Breech_Sum/1', [cName '/4']);
    add_line(modelName, '2Axis_Turret_&_Barrel_Plant/5', [cName '/5']);
    add_line(modelName, '2Axis_Turret_&_Barrel_Plant/6', [cName '/6']);
    add_line(modelName, 'Terrain_&_Target_Inputs/8', [cName '/7']);
    add_line(modelName, 'Terrain_&_Target_Inputs/9', [cName '/8']);
end

add_line(modelName, 'Err_Az_Sum/1', 'Predictive_Coincidence_Gate/1');
add_line(modelName, '2Axis_Turret_&_Barrel_Plant/2', 'Predictive_Coincidence_Gate/2');
add_line(modelName, 'Demux_Ctrl_Bus/3', 'Predictive_Coincidence_Gate/3');
add_line(modelName, 'Demux_Ctrl_Bus/4', 'Predictive_Coincidence_Gate/4');

add_line(modelName, 'Err_Muzzle_Sum/1', 'To_mrad_Muzzle/1');
add_line(modelName, 'To_mrad_Muzzle/1', 'Scope_Muzzle_Error_mrad/1');
add_line(modelName, 'Err_Muzzle_Sum/1', 'Log_Err_Muzzle/1');

add_line(modelName, 'Err_Az_Sum/1', 'To_mrad_Az/1');
add_line(modelName, 'To_mrad_Az/1', 'Scope_Azimuth_Error_mrad/1');
add_line(modelName, 'Err_Az_Sum/1', 'Log_Err_Az/1');

add_line(modelName, '2Axis_Turret_&_Barrel_Plant/8', 'To_mrad_Whip/1');
add_line(modelName, 'To_mrad_Whip/1', 'Scope_Barrel_Whip_mrad/1');

add_line(modelName, 'Predictive_Coincidence_Gate/1', 'Scope_Fire_Permit/1');
add_line(modelName, 'Predictive_Coincidence_Gate/1', 'Log_Fire_Permit/1');

Simulink.BlockDiagram.arrangeSystem(modelName);
save_system(modelName);

fprintf('\n==============================================================\n');
fprintf('  Simulink Model Built & Saved: %s.slx\n', modelName);
fprintf('  Set controller_mode = 1 (PID) or 2 (DOB+Whip) and press Run!\n');
fprintf('==============================================================\n');