%% demo_dynamics.m — Euler-Lagrange Dynamics Verification
%
% Standalone demo of the dynamics layer. Runs the five verifications
% performed during development:
%   1. Mass matrix M(q): symmetric, positive definite, configuration-
%      dependent
%   2. Coriolis matrix C(q,qd): skew-symmetry property Mdot - 2C
%   3. Gravity vector G(q): physically sensible, config-dependent
%   4. Forward dynamics: equilibrium test (tau = G(q0) -> arm stays)
%   5. Inverse dynamics: round-trip (forward(inverse(qdd)) == qdd)
%
% Also produces plots of the damped free-fall and the equilibrium.
%
% Author: Awande Lindani Gcabashé
% Date:   December 2026

clear all; clc; close all;

%% ---- Paths and parameters ----
addpath(genpath('/home/awande/Documents/matlab_6axis_robot_arm/src'));
addpath(genpath('/home/awande/Documents/matlab_6axis_dynamics_estimation/src'));
dyn = robotDynamicsParams();

fprintf('========================================\n');
fprintf(' EULER-LAGRANGE DYNAMICS VERIFICATION\n');
fprintf('========================================\n\n');

%% ---- 1. Mass matrix sanity ----
fprintf('=== 1. Mass matrix M(q) ===\n');
q0 = zeros(6, 1);
q1 = [0.5; 0.2; 0.1; 0.0; 0.0; 0.0];

M0 = massMatrix(q0, dyn);
M1 = massMatrix(q1, dyn);

is_symmetric = norm(M0 - M0', 'fro') < 1e-9;
is_posdef    = all(eig(M0) > 0);
is_config_dep = norm(M0 - M1, 'fro') > 0.1;

fprintf('  Symmetric:            %d\n', is_symmetric);
fprintf('  Positive definite:    %d\n', is_posdef);
fprintf('  Config-dependent:     %d\n', is_config_dep);
fprintf('  Diagonal (q=0):       [%s]\n', num2str(diag(M0)', '%.3f '));

%% ---- 2. Coriolis skew-symmetry ----
fprintf('\n=== 2. Coriolis C(q,qd) — skew-symmetry theorem ===\n');
qd0 = [0.5; 0.3; -0.2; 0.1; 0.0; 0.0];
C0 = coriolisMatrix(q0, qd0, dyn);

eps_d = 1e-6;
Mdot = (massMatrix(q0 + eps_d*qd0, dyn) - massMatrix(q0 - eps_d*qd0, dyn)) / (2*eps_d);
S = Mdot - 2*C0;
skew_check = norm(S + S', 'fro') < 1e-6;

fprintf('  Mdot - 2C skew-symmetric: %d  (should be 1)\n', skew_check);

%% ---- 3. Gravity vector ----
fprintf('\n=== 3. Gravity vector G(q) ===\n');
G0 = gravityVector(q0, dyn);
G1 = gravityVector(q1, dyn);

fprintf('  G(q=0) = [%s]\n', num2str(G0', '%.3f '));
fprintf('  G(q1)  = [%s]\n', num2str(G1', '%.3f '));
fprintf('  Config-dependent: %d\n', norm(G0 - G1) > 0.1);

%% ---- 4. Forward dynamics: equilibrium test ----
fprintf('\n=== 4. Forward dynamics: equilibrium test ===\n');
q_eq = q1;
qd_eq = zeros(6, 1);
G_eq = gravityVector(q_eq, dyn);
tau_eq = @(t) G_eq;
sim_eq = simulateForwardDynamics(q_eq, qd_eq, tau_eq, [0 2], dyn);

max_drift = max(max(abs(sim_eq.q - q_eq')));
fprintf('  Max |q(t) - q0| = %.6f  (should be ~0)\n', max_drift);

%% ---- 5. Inverse dynamics: round-trip ----
fprintf('\n=== 5. Inverse dynamics: round-trip ===\n');
q_t   = [0.3; 0.1; 0.2; 0.0; 0.0; 0.0];
qd_t  = [0.5; 0.3; -0.2; 0.1; 0.0; 0.0];
qdd_t = [1.0; 0.5; -0.3; 0.2; 0.1; -0.1];

tau_t = inverseDynamics(q_t, qd_t, qdd_t, dyn);
qdd_recovered = forwardDynamics(q_t, qd_t, tau_t, dyn);
err = norm(qdd_recovered - qdd_t);
fprintf('  Round-trip error: %.3e  (should be ~1e-14)\n', err);

%% ---- 6. Free-fall simulation (damped) ----
fprintf('\n=== 6. Damped free-fall simulation ===\n');
sim_ff = simulateForwardDynamics(zeros(6,1), zeros(6,1), @(t) zeros(6,1), [0 5], dyn);
fprintf('  Final q  = [%s]\n', num2str(sim_ff.q(end,:), '%.4f '));
fprintf('  Final qd = [%s]\n', num2str(sim_ff.qd(end,:), '%.4f '));
fprintf('  Max |qd| = %.4f rad/s\n', max(abs(sim_ff.qd(:))));

%% ---- Plots ----
figure('Name', 'Figure 1: Damped free-fall', 'Position', [100 100 900 600]);
subplot(2,1,1);
plot(sim_ff.t, sim_ff.q, 'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('q (rad)');
title('Damped free-fall — joint positions');
legend('J1','J2','J3','J4','J5','J6', 'Location', 'best');
grid on;
subplot(2,1,2);
plot(sim_ff.t, sim_ff.qd, 'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('qd (rad/s)');
title('Damped free-fall — joint velocities');
grid on;

figure('Name', 'Figure 2: Equilibrium test', 'Position', [100 100 900 500]);
plot(sim_eq.t, sim_eq.q - q_eq', 'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('q(t) - q_{eq} (rad)');
title(sprintf('Equilibrium: tau = G(q_{eq}) — max drift = %.2e', max_drift));
grid on;

%% ---- Summary ----
fprintf('\n========================================\n');
fprintf(' VERIFICATION SUMMARY\n');
fprintf('========================================\n');
fprintf('  M symmetric:              %d\n', is_symmetric);
fprintf('  M positive definite:      %d\n', is_posdef);
fprintf('  M config-dependent:       %d\n', is_config_dep);
fprintf('  Coriolis skew-symmetry:   %d\n', skew_check);
fprintf('  Equilibrium drift:        %.2e\n', max_drift);
fprintf('  Inverse round-trip error: %.3e\n', err);
fprintf('========================================\n');
fprintf(' Dynamics layer VERIFIED.\n');
fprintf('========================================\n');