function tau = pdController(q, qd, q_des, qd_des, Kp, Kd)
%PDCONTROLLER Simple joint-space PD controller.
%
%   tau = PDCONTROLLER(q, qd, q_des, qd_des, Kp, Kd) computes joint
%   torques from the PD law:
%       tau = Kp * (q_des - q) + Kd * (qd_des - qd)
%
%   Inputs:
%     q, qd       - current joint positions, velocities (6x1)
%     q_des, qd_des - desired positions, velocities (6x1)
%     Kp, Kd      - 6x6 proportional/derivative gain matrices
%                   (typically diagonal, e.g. diag([kp1..kp6]))
%
%   NOTE: This is the "naive" PD — it ignores the arm dynamics
%   (M, C, G). It works for small motions near a setpoint, but
%   for fast trajectories or large moves it will struggle (the
%   dynamics is not compensated). See computedTorqueController for
%   the dynamics-aware controller.
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

if isrow(q),      q      = q(:);      end
if isrow(qd),     qd     = qd(:);     end
if isrow(q_des),  q_des  = q_des(:);  end
if isrow(qd_des), qd_des = qd_des(:); end

e  = q_des - q;
ed = qd_des - qd;

tau = Kp * e + Kd * ed;
end