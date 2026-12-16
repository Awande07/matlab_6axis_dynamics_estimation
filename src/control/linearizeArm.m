function [A, B, C, D, q_eq, tau_eq] = linearizeArm(q_eq, dyn, varargin)
%LINEARIZEARM Linearize the 6-axis arm dynamics around an equilibrium.
%
%   [A, B, C, D, q_eq, tau_eq] = LINEARIZEARM(q_eq, dyn) returns the
%   linear state-space model of the arm around the operating point
%   (q_eq, qd_eq = 0, tau_eq = G(q_eq)):
%
%       dx_dot = A * dx + B * dtau
%       dy     = C * dx + D * dtau
%
%   State (12x1): x = [q; qd]
%   Input (6x1):  u = tau
%   Output (6x1): y = q
%
%   The Jacobians are computed by central finite differences on the
%   nonlinear dynamics (forwardDynamics), same method used in the EKF.
%
%   Inputs:
%     q_eq  - 6x1 operating point (joint positions). The equilibrium
%             velocity is qd_eq = 0 and the equilibrium torque is
%             tau_eq = gravityVector(q_eq, dyn).
%     dyn   - dynamics params from robotDynamicsParams()
%
%   Name/Value:
%     'Eps' - finite-difference step (default 1e-6)
%
%   Outputs:
%     A, B, C, D   - state-space matrices
%     q_eq, tau_eq - the operating point used
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

p = inputParser;
addParameter(p, 'Eps', 1e-6);
parse(p, varargin{:});
eps_d = p.Results.Eps;

if isrow(q_eq), q_eq = q_eq(:); end
if numel(q_eq) ~= 6
    error('linearizeArm:badQ', 'q_eq must be 6x1');
end

% Equilibrium: zero velocity, torque = gravity
qd_eq  = zeros(6, 1);
tau_eq = gravityVector(q_eq, dyn);

% Nominal state and input
x_eq = [q_eq; qd_eq];

% Nonlinear dynamics f(x, tau) = [qd; M^-1*(tau - C*qd - G - D*qd)]
f = @(x, tau) armDynamics(x, tau, dyn);

n = 12;   % state dimension
m = 6;    % input dimension

% ---- A = df/dx (12x12) ----
A = zeros(n, n);
for j = 1:n
    e_j = zeros(n, 1); e_j(j) = 1;
    x_plus  = x_eq + eps_d * e_j;
    x_minus = x_eq - eps_d * e_j;
    A(:, j) = (f(x_plus, tau_eq) - f(x_minus, tau_eq)) / (2 * eps_d);
end

% ---- B = df/dtau (12x6) ----
B = zeros(n, m);
for j = 1:m
    e_j = zeros(m, 1); e_j(j) = 1;
    tau_plus  = tau_eq + eps_d * e_j;
    tau_minus = tau_eq - eps_d * e_j;
    B(:, j) = (f(x_eq, tau_plus) - f(x_eq, tau_minus)) / (2 * eps_d);
end

% ---- C = [I6, 0] (6x12), D = 0 (6x6) ----
C = [eye(6), zeros(6, 6)];
D = zeros(6, 6);
end

function xdot = armDynamics(x, tau, dyn)
%ARMDYNAMICS Nonlinear arm dynamics: xdot = [qd; qdd].
q  = x(1:6);
qd = x(7:12);
qdd = forwardDynamics(q, qd, tau, dyn);
xdot = [qd; qdd];
end