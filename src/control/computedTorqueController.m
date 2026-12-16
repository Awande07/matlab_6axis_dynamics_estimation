function tau = computedTorqueController(q, qd, q_des, qd_des, qdd_des, Kp, Kd, dyn)
%COMPUTEDTORQUECONTROLLER Computed-torque (feedback linearization) controller.
%
%   tau = COMPUTEDTORQUECONTROLLER(q, qd, q_des, qd_des, qdd_des, Kp, Kd, dyn)
%   computes joint torques that cancel the arm dynamics and impose
%   a linear error dynamics:
%
%       tau = M(q) * (qdd_des + Kd*ed + Kp*e) + C(q,qd)*qd + G(q) + D*qd
%
%   where e = q_des - q,  ed = qd_des - qd.
%
%   Substituting this into the arm dynamics
%       M(q)*qdd + C*qd + G + D*qd = tau
%   gives the closed-loop error dynamics:
%       edd + Kd*ed + Kp*e = 0
%   which is LINEAR — the nonlinearity is cancelled. Choose Kp, Kd
%   for the desired error dynamics (e.g. critically damped).
%
%   Inputs:
%     q, qd           - current joint positions, velocities (6x1)
%     q_des, qd_des   - desired positions, velocities (6x1)
%     qdd_des         - desired acceleration (6x1) — feedforward
%     Kp, Kd          - 6x6 gain matrices
%     dyn             - dynamics params from robotDynamicsParams()
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

if isrow(q),       q       = q(:);       end
if isrow(qd),      qd      = qd(:);      end
if isrow(q_des),   q_des   = q_des(:);   end
if isrow(qd_des),  qd_des  = qd_des(:);  end
if isrow(qdd_des), qdd_des = qdd_des(:); end

% ---- Errors ----
e  = q_des - q;
ed = qd_des - qd;

% ---- Desired closed-loop acceleration (linear error dynamics) ----
v = qdd_des + Kd * ed + Kp * e;

% ---- Dynamics terms ----
M = massMatrix(q, dyn);
C = coriolisMatrix(q, qd, dyn);
G = gravityVector(q, dyn);
D = diag(dyn.damping);

% ---- Computed torque ----
tau = M * v + C * qd + G + D * qd;
end