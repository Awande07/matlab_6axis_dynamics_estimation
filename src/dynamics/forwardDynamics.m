function qdd = forwardDynamics(q, qd, tau, dyn)
%FORWARDDYNAMICS Forward dynamics: qdd = M^-1 * (tau - C*qd - G).
%
%   qdd = FORWARDDYNAMICS(q, qd, tau, dyn) computes the joint
%   accelerations for joint positions q, velocities qd, and applied
%   torques tau (all 6x1), given the dynamics parameters dyn.
%
%   Uses the Euler-Lagrange equation:
%       M(q)*qdd + C(q,qd)*qd + G(q) = tau
%   solved for qdd:
%       qdd = M(q)^-1 * (tau - C(q,qd)*qd - G(q))
%
%   This is the single-step function. For simulation over time, see
%   the helper simulateForwardDynamics (below) or demo_dynamics.m.
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

if isrow(q), q = q(:); end
if isrow(qd), qd = qd(:); end
if isrow(tau), tau = tau(:); end
if numel(q) ~= 6 || numel(qd) ~= 6 || numel(tau) ~= 6
    error('forwardDynamics:badInput', 'q, qd, tau must be 6x1');
end

M = massMatrix(q, dyn);
C = coriolisMatrix(q, qd, dyn);
G = gravityVector(q, dyn);
D = diag(dyn.damping);

qdd = M \ (tau - C * qd - G - D * qd);
end