%% ME568 - Harsh's Weeks 4-7 Deliverables Verification (Combined Stream)
clear; clc; close all;

fprintf('====================================================\n');
fprintf('   ME568 ART Project: Harsh Tasks Wks 4-7 Test      \n');
fprintf('====================================================\n\n');

%% 1. Structural & Dynamic Parameters
[veh, tire, act] = get_art_params();

%% 2. Simulation Environment
Vx_test = 25.0; % Test velocity [m/s]
dt      = 0.002;
t_vec   = 0:dt:3.5;
N       = length(t_vec);

% Step Steer Input: 3 deg front wheel angle at t = 0.5s
delta_f_vec = zeros(1, N);
delta_f_vec(t_vec >= 0.5) = deg2rad(3);

w0 = Vx_test / veh.Rw;
x0 = [Vx_test; 0; 0; w0*ones(4,1); 0; 0; 0];

% Cases to evaluate for Harsh's Tasks:
% Case 1: Passive Baseline (No ART)
% Case 2: Harsh Wks 4-5 Baseline PID (No FF, No GS, No AW)
% Case 3: Harsh Wks 6-7 Feedforward Only (FB_on = 0 -> Kp = Ki = 0)
test_cases(1).name = 'Passive (No ART)';
test_cases(1).flags = struct('FF_on', 0, 'GS_on', 0, 'AW_on', 0);
test_cases(1).art_active = false;

test_cases(2).name = 'Baseline PID';
test_cases(2).flags = struct('FF_on', 0, 'GS_on', 0, 'AW_on', 0);
test_cases(2).art_active = true;

test_cases(3).name = 'Feedforward-Only';
test_cases(3).flags = struct('FF_on', 1, 'GS_on', 0, 'AW_on', 0, 'FB_on', 0); % PI gains zeroed
test_cases(3).art_active = true;

results = struct();
[Vx_g, df_g, AY_des_mat] = generate_ay_des_surface();

%% 3. Execution Loop
for c = 1:length(test_cases)
    fprintf(' Running Case %d: %s...\n', c, test_cases(c).name);
    
    x_curr     = x0;
    ctrl_state = struct('xi', 0, 'e_prev', 0);
    ay_act     = 0;
    
    % Reset persistent actuator state buffer for each test case
    simulate_actuator([], [], [], true);
    sc_state = struct('I', 0);           % speed-controller state
    
    ay_hist   = zeros(1, N);
    ay_des_h  = zeros(1, N);
    dr_cmd_h  = zeros(1, N);
    
    for i = 1:N
        t  = t_vec(i);
        df = delta_f_vec(i);
        Vx = x_curr(1);
        
        % 1. Target Ay lookup
        ay_des = lookup_ay_des(Vx_g, df_g, AY_des_mat, Vx, df);
        
        % 2. Evaluate Rear Steer Command
        if test_cases(c).art_active
            [dr_cmd, ctrl_state] = art_controller(ay_des, ay_act, Vx, df, dt, ...
                ctrl_state, test_cases(c).flags, veh);
        else
            dr_cmd = 0;
        end
        
        % 3. Actuator dynamics & Ackermann splitter
        [dr_act, ~]  = simulate_actuator([0 dt], [dr_cmd dr_cmd], act);
        [d_rl, d_rr] = ackermann_rear_splitter(df, dr_act(end), veh.L, veh.t);
        
        % 4. Advance Plant & Measure Actual Output
        [Tw, sc_state] = speed_controller(Vx_test, x_curr(1), dt, sc_state, veh);  % hold Vx
        u_plant = [df; df; d_rl; d_rr; Tw];
        [dx_plant, plant_out] = vehicle_7dof(t, x_curr, u_plant, veh, tire);
        
        % Read actual lateral acceleration output from plant
        ay_act = plant_out.ay;
        
        % State integration
        x_curr = x_curr + dx_plant * dt;
        
        % Store telemetry
        ay_hist(i)  = ay_act;
        ay_des_h(i) = ay_des;
        dr_cmd_h(i) = dr_cmd;
    end
    
    results(c).ay     = ay_hist;
    results(c).ay_des = ay_des_h;
    results(c).dr_cmd = dr_cmd_h;
end

%% 4. Plot Verification Visuals
figure('Name', 'Harsh Tasks Wks 4-7 Verification');
subplot(2,1,1);
plot(t_vec, results(1).ay_des, 'k:', 'LineWidth', 1.5); hold on;
plot(t_vec, results(1).ay, 'g-.', 'LineWidth', 1.5);
plot(t_vec, results(2).ay, 'r--', 'LineWidth', 1.8);
plot(t_vec, results(3).ay, 'b-', 'LineWidth', 2.0);
grid on; ylabel('Lateral Accel a_y [m/s^2]');
title('Verification: Step Steer Comparison at 25 m/s');
legend('Target a_{y,des}', 'Passive (No ART)', 'Baseline PID (W4-5)', 'FF-Only (W6-7)');

subplot(2,1,2);
plot(t_vec, rad2deg(results(1).dr_cmd), 'g-.', 'LineWidth', 1.5); hold on;
plot(t_vec, rad2deg(results(2).dr_cmd), 'r--', 'LineWidth', 1.8);
plot(t_vec, rad2deg(results(3).dr_cmd), 'b-', 'LineWidth', 2.0);
grid on; xlabel('Time [s]'); ylabel('Rear Steer Cmd \delta_r [deg]');
legend('Passive (0^\circ)', 'Baseline PID', 'FF-Only');

fprintf(' -> Verification Completed Successfully!\n\n');
