function tau = inverseDynamics(q, qd, qdd, dyn)
%INVERSEDYNAMICS Inverse dynamics: tau = M*qdd + C*qd + G.
%
%   tau = INVERSEDYNAMICS(q, qd, qdd, dyn) computes the joint torques
%   required to produce the motion (q, qd, qdd), given the dynamics
%   parameters dyn.
%
%   Uses the Euler-Lagrange equation:
%       tau = M(q)*qdd + C(q,qd)*qd + G(q)
%
%   Note: damping IS included — the torques compensate for both the
%   rigid-body dynamics and the joint friction (-D*qd). This makes
%   inverseDynamics and forwardDynamics exact inverses of each other.
%
%   This is the "inverse" of forwardDynamics:
%       forwardDynamics(q, qd, inverseDynamics(q, qd, qdd, dyn), dyn) == qdd
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

if isrow(q),   q   = q(:);   end
if isrow(qd),  qd  = qd(:);  end
if isrow(qdd), qdd = qdd(:); end
if numel(q) ~= 6 || numel(qd) ~= 6 || numel(qdd) ~= 6
    error('inverseDynamics:badInput', 'q, qd, qdd must be 6x1');
end

M = massMatrix(q, dyn);
C = coriolisMatrix(q, qd, dyn);
G = gravityVector(q, dyn);
D = diag(dyn.damping);

tau = M * qdd + C * qd + G + D * qd;
end