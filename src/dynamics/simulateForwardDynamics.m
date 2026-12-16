function sim = simulateForwardDynamics(q0, qd0, tauFun, tspan, dyn)
%SIMULATEFORWARDDYNAMICS Simulate forward dynamics with ode45.
%
%   sim = SIMULATEFORWARDDYNAMICS(q0, qd0, tauFun, tspan, dyn)
%   integrates the Euler-Lagrange dynamics over tspan = [t0 tf]:
%       M(q)*qdd + C(q,qd)*qd + G(q) = tauFun(t)
%   using ode45.
%
%   Inputs:
%     q0, qd0  - initial positions and velocities (6x1)
%     tauFun   - function handle: tau = tauFun(t) returns 6x1 torques
%                (constant tau: use @(t) tau_const)
%     tspan    - [t0 tf] time span (s)
%     dyn      - dynamics parameters from robotDynamicsParams()
%
%   Returns sim with:
%     .t       - time vector (Nx1)
%     .q       - joint positions (Nx6)
%     .qd      - joint velocities (Nx6)
%     .qdd     - joint accelerations (Nx6, computed post-hoc)
%     .tau     - applied torques (Nx6)
%
%   Example:
%     tau_const = [0; 0; 0; 0; 0; 0];  % free fall (no actuation)
%     sim = simulateForwardDynamics(zeros(6,1), zeros(6,1), ...
%             @(t) tau_const, [0 2], dyn);
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

if isrow(q0), q0 = q0(:); end
if isrow(qd0), qd0 = qd0(:); end

% ---- State: [q; qd] (12x1) ----
x0 = [q0; qd0];

% ---- ODE: xdot = [qd; M^-1*(tau - C*qd - G)] ----
odeFun = @(t, x) forwardDynamicsODE(t, x, tauFun, dyn);

% ---- Integrate ----
opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', 0.01);
[t, X] = ode45(odeFun, tspan, x0, opts);

% ---- Extract ----
N = numel(t);
sim.t   = t;
sim.q   = X(:, 1:6);
sim.qd  = X(:, 7:12);
sim.qdd = zeros(N, 6);
sim.tau = zeros(N, 6);

for i = 1:N
    q_i   = sim.q(i, :)';
    qd_i  = sim.qd(i, :)';
    tau_i = tauFun(t(i));
    if isrow(tau_i), tau_i = tau_i(:); end
    sim.qdd(i, :) = forwardDynamics(q_i, qd_i, tau_i, dyn)';
    sim.tau(i, :) = tau_i';
end
end

function xdot = forwardDynamicsODE(t, x, tauFun, dyn)
q  = x(1:6);
qd = x(7:12);
tau = tauFun(t);
if isrow(tau), tau = tau(:); end
qdd = forwardDynamics(q, qd, tau, dyn);
xdot = [qd; qdd];
end