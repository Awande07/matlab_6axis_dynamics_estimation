%% demo_control.m — Control Systems Analysis of the 6-Axis Arm
%
% Applies the standard control systems analysis tools to the 6-axis
% arm under PD and computed-torque control:
%   1. Open-loop stability (linearization, RHP pole)
%   2. Closed-loop stability (poles move into LHP)
%   3. Step response (rise time, overshoot, settling time)
%   4. Bode plot on the open-loop (gain margin, phase margin)
%   5. Eigenvalue locus (MIMO root locus — poles vs gain)
%
% Author: Awande Lindani Gcabashé
% Date:   December 2026

clear all; clc; close all;

%% ---- Paths and parameters ----
addpath(genpath('/home/awande/Documents/matlab_6axis_robot_arm/src'));
addpath(genpath('/home/awande/Documents/matlab_6axis_dynamics_estimation/src'));

dyn = robotDynamicsParams();

%% ---- Operating point and gains ----
q_eq   = zeros(6, 1);              % vertical configuration (unstable)
q_des  = q_eq;                      % target = equilibrium
qd_des = zeros(6, 1);
qdd_des = zeros(6, 1);

q0  = [0.1; 0.05; 0.05; 0.0; 0.0; 0.0];  % small perturbation
qd0 = zeros(6, 1);

% Critically damped second-order: wn = 5 rad/s, zeta = 1
wn = 5; zeta = 1.0;
Kp = wn^2 * eye(6);                 % = 25 * I
Kd = 2 * zeta * wn * eye(6);        % = 10 * I

fprintf('========================================\n');
fprintf(' CONTROL SYSTEMS ANALYSIS — 6-AXIS ARM\n');
fprintf('========================================\n');
fprintf('Gains: wn=%.1f rad/s, zeta=%.1f (critically damped)\n', wn, zeta);

%% ---- 1. Open-loop stability (Section 4 tool #2) ----
fprintf('\n=== 1. Open-loop stability ===\n');
[A, B, C, D] = linearizeArm(q_eq, dyn);
eig_ol = eig(A);
ol_unstable = sum(real(eig_ol) > 1e-6);
ol_maxreal  = max(real(eig_ol));
fprintf('Open-loop RHP poles:   %d  (unstable!)\n', ol_unstable);
fprintf('Open-loop max real:    %.4f  (the inverted-pendulum mode)\n', ol_maxreal);

figure('Name', 'Figure 1: Open-loop poles', 'Position', [100 100 700 500]);
plot(real(eig_ol), imag(eig_ol), 'rx', 'MarkerSize', 12, 'LineWidth', 2);
hold on;
xline(0, 'k--', 'LineWidth', 1.5);
xlim([-250 50]);
xlabel('Real'); ylabel('Imaginary');
title(sprintf('Open-loop poles (RHP poles: %d — UNSTABLE)', ol_unstable));
grid on; axis equal;

%% ---- 2. Closed-loop stability (computed-torque) ----
fprintf('\n=== 2. Closed-loop stability (computed-torque) ===\n');
A_cl = A - B * [Kp, Kd];
eig_cl = eig(A_cl);
cl_unstable = sum(real(eig_cl) > 1e-6);
cl_maxreal  = max(real(eig_cl));
fprintf('Closed-loop RHP poles: %d  (should be 0 — STABLE)\n', cl_unstable);
fprintf('Closed-loop max real:  %.4f  (should be < 0)\n', cl_maxreal);

figure('Name', 'Figure 2: Closed-loop poles', 'Position', [100 100 700 500]);
plot(real(eig_cl), imag(eig_cl), 'bo', 'MarkerSize', 12, 'LineWidth', 2);
hold on;
plot(real(eig_ol), imag(eig_ol), 'rx', 'MarkerSize', 8);
xline(0, 'k--', 'LineWidth', 1.5);
xlim([-250 50]);
xlabel('Real'); ylabel('Imaginary');
title('Closed-loop poles (computed-torque): RHP -> LHP');
legend('Closed-loop', 'Open-loop', 'Location', 'best');
grid on; axis equal;

%% ---- 3. Step response (nonlinear simulation) ----
fprintf('\n=== 3. Step response ===\n');
sim_pd = simulateClosedLoop(q0, qd0, [], q_des, qd_des, qdd_des, Kp, Kd, [0 3], dyn, 'pd');
sim_ct = simulateClosedLoop(q0, qd0, [], q_des, qd_des, qdd_des, Kp, Kd, [0 3], dyn, 'computed-torque');

err_pd = norm(sim_pd.q(end,:)' - q_des);
err_ct = norm(sim_ct.q(end,:)' - q_des);
fprintf('PD final error:              %.4f rad\n', err_pd);
fprintf('Computed-torque final error: %.4f rad\n', err_ct);

figure('Name', 'Figure 3: Step response', 'Position', [100 100 1000 700]);
subplot(2,1,1);
plot(sim_pd.t, sim_pd.q(:,2), 'b-', 'LineWidth', 1.5); hold on;
plot(sim_ct.t, sim_ct.q(:,2), 'r-', 'LineWidth', 1.5);
plot(sim_pd.t, q_des(2)*ones(size(sim_pd.t)), 'k--', 'LineWidth', 1);
xlabel('Time (s)'); ylabel('q_2 (rad)');
title('Step response — joint 2 (shoulder)');
legend('PD', 'Computed-torque', 'Target', 'Location', 'best');
grid on;

subplot(2,1,2);
plot(sim_pd.t, sim_pd.q(:,2) - q_des(2), 'b-', 'LineWidth', 1.5); hold on;
plot(sim_ct.t, sim_ct.q(:,2) - q_des(2), 'r-', 'LineWidth', 1.5);
yline(0, 'k--');
xlabel('Time (s)'); ylabel('Tracking error (rad)');
title('Tracking error — joint 2');
legend('PD', 'Computed-torque', 'Location', 'best');
grid on;

%% ---- 3b. Step response metrics (EXACT computed-torque closed loop) ----
fprintf('\n=== 3b. Step response metrics (computed-torque) ===\n');
% Under computed-torque, the closed loop per joint is EXACTLY:
%     e'' + Kd*e' + Kp*e = 0
% With Kp = wn^2, Kd = 2*zeta*wn (critical damping, zeta=1):
%     transfer function = wn^2 / (s^2 + 2*zeta*wn*s + wn^2)
% For joint 2:
sys_ct_j2 = tf(Kp(2,2), [1, Kd(2,2), Kp(2,2)]);
info = stepinfo(sys_ct_j2);
fprintf('Settling time (joint 2): %.3f s\n', info.SettlingTime);
fprintf('Rise time     (joint 2): %.3f s\n', info.RiseTime);
fprintf('Overshoot     (joint 2): %.2f%%\n', info.Overshoot);

%% ---- 4. Bode plot with margins (OPEN-loop, joint 1) ----
fprintf('\n=== 4. Bode plot (OPEN-loop, joint 1) ===\n');
% The margins are a property of the OPEN-loop transfer function
% L(s) = C(s) * G(s)  (controller * plant, loop "opened" at the input).
% For joint 1:
%   plant G(s) = linearized arm, input 1 -> output 1
%   controller C(s) = Kd*s + Kp  (PD)
sys_plant_j1 = ss(A, B(:,1), C(1,:), D(1,1));
s = tf('s');
C_pd = Kd(1,1)*s + Kp(1,1);
L_j1 = C_pd * sys_plant_j1;

figure('Name', 'Figure 4: Bode with margins (open-loop, joint 1)');
margin(L_j1);
[Gm, Pm, Wcg, Wcp] = margin(L_j1);
fprintf('Gain margin:  %.2f dB\n', 20*log10(Gm));
fprintf('Phase margin: %.2f deg\n', Pm);

%% ---- 5. Eigenvalue locus (MIMO root locus) ----
fprintf('\n=== 5. Eigenvalue locus (vary PD gain) ===\n');
k_vals = linspace(0.01, 2.0, 50);
n_k = numel(k_vals);
eig_locus = zeros(12, n_k);
for ii = 1:n_k
    k = k_vals(ii);
    A_k = A - B * (k * [Kp, Kd]);
    eig_locus(:, ii) = eig(A_k);
end

figure('Name', 'Figure 5: Eigenvalue locus (vary PD gain)', 'Position', [100 100 700 500]);
plot(real(eig_locus), imag(eig_locus), 'b.');
hold on;
xline(0, 'k--', 'LineWidth', 1.5);
xlim([-20 10]);
xlabel('Real'); ylabel('Imaginary');
title('Eigenvalue locus — closed-loop poles as PD gain k varies (0.01 to 2)');
grid on;

%% ---- Summary ----
fprintf('\n========================================\n');
fprintf(' SUMMARY\n');
fprintf('========================================\n');
fprintf('  Open-loop RHP poles:        %d (unstable)\n', ol_unstable);
fprintf('  Closed-loop RHP poles:      %d (stable)\n', cl_unstable);
fprintf('  PD final error:             %.4f rad\n', err_pd);
fprintf('  Computed-torque error:      %.4f rad\n', err_ct);
fprintf('  Settling time (joint 2):    %.3f s\n', info.SettlingTime);
fprintf('  Overshoot (joint 2):        %.2f%%\n', info.Overshoot);
fprintf('  Phase margin (joint 1):     %.2f deg\n', Pm);
fprintf('========================================\n');
fprintf(' Demo complete. 5 figures: open-loop poles, closed-loop\n');
fprintf(' poles, step response, Bode (open-loop), eigenvalue locus.\n');
fprintf('========================================\n');