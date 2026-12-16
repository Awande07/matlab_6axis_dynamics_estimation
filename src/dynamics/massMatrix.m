function M = massMatrix(q, dyn)
%MASSMATRIX Inertia/mass matrix M(q) for the 6-axis arm (Jacobian form).
%
%   M = MASSMATRIX(q, dyn) returns the 6x6 symmetric positive-definite
%   mass matrix at configuration q (6x1, rad).
%
%   dyn is the struct from robotDynamicsParams() with fields:
%       .mass, .com, .inertia, .dh, .gravity, .jointLimits, ...
%
%   Formulation (Jacobean-based, standard for serial manipulators):
%       M(q) = sum_i [ m_i * Jv_i' * Jv_i  +  Jw_i' * R_i * I_i * R_i' * Jw_i ]
%   where, for each link i:
%       Jv_i - 3x6 linear Jacobian of link i's center of mass
%       Jw_i - 3x6 angular Jacobian of link i
%       R_i  - 3x3 rotation of link i's frame (world)
%       I_i  - 3x3 inertia tensor (local frame)
%       m_i  - link mass,  r_i - COM position (local frame)
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

if isrow(q), q = q(:); end
if numel(q) ~= 6
    error('massMatrix:badQ', 'q must be 6x1, got %dx%d', size(q,1), size(q,2));
end

% ---- Link world transforms ----
T = linkTransforms(q, dyn.dh);

% ---- Extract axes (z_i) and positions (p_i) of joints 1..6 ----
% Joint i's axis is the z-axis of the *previous* link frame.
% We store joint origins (p_j) and axes (z_j) for j = 1..6.
p = zeros(3, 6);   % joint origin positions (world)
z = zeros(3, 6);   % joint axes (world, unit)
for j = 1:6
    if j == 1
        T_prev = eye(4);   % base frame before joint 1
    else
        T_prev = T(:, :, j-1);
    end
    p(:, j) = T_prev(1:3, 4);
    z(:, j) = T_prev(1:3, 3);
end

% ---- Accumulate M(q) ----
M = zeros(6, 6);

for i = 1:6
    T_i  = T(:, :, i);
    R_i  = T_i(1:3, 1:3);            % link i rotation (local -> world)
    p_li = T_i(1:3, 4);              % link i frame origin
    m_i  = dyn.mass(i);
    r_li = dyn.com(i, :)';           % COM in link i's local frame
    I_i  = squeeze(dyn.inertia(i, :, :));

    % COM position in world frame
    p_com = p_li + R_i * r_li;

    % ---- Linear Jacobian of the COM (3x6) ----
    Jv = zeros(3, 6);
    for j = 1:i   % only joints <= i affect link i (serial chain)
        Jv(:, j) = cross(z(:, j), p_com - p(:, j));
    end

    % ---- Angular Jacobian (3x6) ----
    Jw = zeros(3, 6);
    for j = 1:i
        Jw(:, j) = z(:, j);
    end

    % ---- Rotate inertia to world ----
    I_world = R_i * I_i * R_i';

    % ---- Accumulate ----
    M = M + m_i * (Jv' * Jv) + (Jw' * I_world * Jw);
end

% ---- Symmetrize (numerical hygiene) ----
M = 0.5 * (M + M');
end