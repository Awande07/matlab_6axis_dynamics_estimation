function sim = simulateClosedLoop(q0, qd0, tauFun, q_des, qd_des, qdd_des, Kp, Kd, tspan, dyn, controllerType)
%SIMULATECLOSEDLOOP Closed-loop simulation with state feedback.
%
%   sim = SIMULATECLOSEDLOOP(q0, qd0, tauFun, q_des, qd_des, qdd_des,
%         Kp, Kd, tspan, dyn, controllerType) integrates the dynamics
%   with a feedback controller that computes torque from the
%   current state:
%       tau = controller(q, qd, q_des, qd_des, qdd_des, Kp, Kd, dyn)
%
%   controllerType: 'pd' or 'computed-torque'
%
%   Returns sim with .t, .q, .qd, .tau, .qdd (as simulateForwardDynamics).
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

if isrow(q0), q0 = q0(:); end
if isrow(qd0), qd0 = qd0(:); end

x0 = [q0; qd0];
odeFun = @(t, x) closedLoopODE(t, x, q_des, qd_des, qdd_des, Kp, Kd, dyn, controllerType);

opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', 0.01);
[t, X] = ode45(odeFun, tspan, x0, opts);

N = numel(t);
sim.t   = t;
sim.q   = X(:, 1:6);
sim.qd  = X(:, 7:12);
sim.qdd = zeros(N, 6);
sim.tau = zeros(N, 6);

for i = 1:N
    q_i  = sim.q(i, :)';
    qd_i = sim.qd(i, :)';
    tau_i = computeTorque(q_i, qd_i, q_des, qd_des, qdd_des, Kp, Kd, dyn, controllerType);
    sim.tau(i, :) = tau_i';
    % Recompute qdd from the same tau to be consistent
    qdd_i = forwardDynamics(q_i, qd_i, tau_i, dyn);
    sim.qdd(i, :) = qdd_i';
end
end

function xdot = closedLoopODE(t, x, q_des, qd_des, qdd_des, Kp, Kd, dyn, controllerType)
q  = x(1:6);
qd = x(7:12);
tau = computeTorque(q, qd, q_des, qd_des, qdd_des, Kp, Kd, dyn, controllerType);
qdd = forwardDynamics(q, qd, tau, dyn);
xdot = [qd; qdd];
end

function tau = computeTorque(q, qd, q_des, qd_des, qdd_des, Kp, Kd, dyn, controllerType)
switch controllerType
    case 'pd'
        tau = pdController(q, qd, q_des, qd_des, Kp, Kd);
    case 'computed-torque'
        tau = computedTorqueController(q, qd, q_des, qd_des, qdd_des, Kp, Kd, dyn);
    otherwise
        error('simulateClosedLoop:badController', ...
            'Unknown controller type: %s', controllerType);
end
end