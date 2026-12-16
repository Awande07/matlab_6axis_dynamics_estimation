function G = gravityVector(q, dyn)
%GRAVITYVECTOR Gravity torque vector G(q) for the 6-axis arm.
%
%   G = GRAVITYVECTOR(q, dyn) returns the 6x1 vector of joint torques
%   required to hold the arm static against gravity at configuration q.
%
%   Formula (Jacobian-based):
%       G_j = sum_{i=j..6}  m_i * g' * Jv_i(:, j)
%   where Jv_i is the 3x6 linear Jacobian of link i's COM (same as in
%   massMatrix), and g is the gravity vector (world frame).
%
%   Sign convention: G is the torque the actuators must apply to
%   counteract gravity. In the Euler-Lagrange equation
%       M(q)*qdd + C(q,qd)*qd + G(q) = tau
%   a static arm (qdd=0, qd=0) is held by tau = G.
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

if isrow(q), q = q(:); end
if numel(q) ~= 6
    error('gravityVector:badQ', 'q must be 6x1, got %dx%d', size(q,1), size(q,2));
end

% ---- Link world transforms ----
T = linkTransforms(q, dyn.dh);

% ---- Joint origins + axes ----
p = zeros(3, 6);
z = zeros(3, 6);
for j = 1:6
    if j == 1
        T_prev = eye(4);
    else
        T_prev = T(:, :, j-1);
    end
    p(:, j) = T_prev(1:3, 4);
    z(:, j) = T_prev(1:3, 3);
end

g = dyn.gravity;   % 3x1 (e.g. [0; 0; -9.81])

% ---- Accumulate G ----
G = zeros(6, 1);

for i = 1:6
    T_i   = T(:, :, i);
    R_i   = T_i(1:3, 1:3);
    p_li  = T_i(1:3, 4);
    m_i   = dyn.mass(i);
    r_li  = dyn.com(i, :)';

    % COM of link i in world frame
    p_com = p_li + R_i * r_li;

    % Linear Jacobian of link i's COM (3x6), same as massMatrix
    Jv = zeros(3, 6);
    for j = 1:i
        Jv(:, j) = cross(z(:, j), p_com - p(:, j));
    end

    % Gravity contribution: m_i * (g' * Jv)  -> 1x6 row, transpose -> 6x1
    G = G + m_i * (Jv' * g);
end
end