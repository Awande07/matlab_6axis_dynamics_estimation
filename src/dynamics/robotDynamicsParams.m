function dyn = robotDynamicsParams()
%ROBOTDYNAMICSPARAMS Physical parameters for the 6-axis arm dynamics.
%
%   Returns a struct with:
%     .mass        - 6x1 link masses (kg), link1..link6 (base excluded)
%     .com         - 6x3 center-of-mass positions in each link's local frame (m)
%     .inertia     - 6x3x3 inertia tensors (kg·m²) in each link's local frame
%     .gravity     - 3x1 gravity vector in world frame (m/s²)
%     .dh          - 6x4 DH parameter table (from robotParams)
%     .jointLimits - 6x2 joint limits [min max] (rad)
%     .linkLengths - 6x1 approximate link lengths (m)
%     .jointNames  - 1x6 cell of joint names
%     .damping     - 6x1 joint damping coefficients (N·m·s/rad)
%
%   Sources:
%     - DH table, joint limits, mass, CoM: from the old project's robotParams()
%     - Inertia tensors: computed from mass + link length (slender-rod model),
%       since robotParams() does not define inertia.
%
%   Note: robotParams().mass and .CoM are 7-element/7-row arrays
%   (base + 6 links). We use the last 6 (link1..link6); the base is fixed.
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

% ---- Load the old project's parameters (composition) ----
try
    params = robotParams();
    dh          = params.DH;
    jointLimits = params.jointLimits;
    massAll     = params.mass;
    comAll      = params.CoM;
    jointNames  = params.jointNames;
catch ME
    error('robotDynamicsParams:noOldProject', ...
        ['Could not load robotParams(). Make sure the old project is on ' ...
        'the path:\n  addpath(genpath(''/home/awande/Documents/matlab_6axis_robot_arm/src''))\n' ...
        'Original error: %s'], ME.message);
end

% ---- Extract the 6 link masses and COMs (skip base = index 1) ----
if numel(massAll) == 7
    mass = massAll(2:7)';       % 6x1 (link1..link6)
else
    mass = massAll(:);          % assume already 6
end
if size(comAll, 1) == 7
    com = comAll(2:7, :);       % 6x3
else
    com = comAll;
end

% ---- Link lengths from the DH table (for inertia estimate) ----
% Use the larger of |a| or |d| for each link's primary dimension.
L = zeros(6, 1);
for i = 1:6
    L(i) = max(abs(dh(i, 1)), abs(dh(i, 3)));   % max(|a|, |d|)
end
% Joint 5 has a=0, d=0 in the DH table — assign a typical wrist length
if L(5) == 0
    L(5) = 0.30;
end

% ---- Inertia tensors (slender-rod model, kg·m²) ----
% I_transverse = m*L^2/12;  I_axial ≈ small (rod radius ~0.05 m)
inertia = zeros(6, 3, 3);
r_rod = 0.05;
for i = 1:6
    I_trans = mass(i) * L(i)^2 / 12;
    I_axial = 0.5 * mass(i) * r_rod^2;
    % Determine the primary axis of each link from its DH orientation
    if i == 1
        I = diag([I_trans, I_trans, I_axial]);   % axis z (base)
    elseif i == 2 || i == 3
        I = diag([I_axial, I_trans, I_trans]);   % axis x (a-links)
    else
        I = diag([I_trans, I_trans, I_axial]);   % axis z (d-links)
    end
    inertia(i, :, :) = I;
end

% ---- Gravity (world frame) ----
gravity = [0; 0; -9.81];

% ---- Joint damping (viscous friction, N·m·s/rad) ----
% Realistic values for a small/medium industrial arm.
% Higher for base/shoulder (larger joints), lower for wrist.
damping = [2.0;   % joint1: base rotation
    2.0;   % joint2: shoulder
    1.5;   % joint3: elbow
    0.5;   % joint4: wrist1
    0.3;   % joint5: wrist2
    0.2];  % joint6: tool roll
% ---- Pack ----
dyn.mass        = mass;
dyn.com         = com;
dyn.inertia     = inertia;
dyn.gravity     = gravity;
dyn.dh          = dh;
dyn.jointLimits = jointLimits;
dyn.linkLengths = L;
dyn.jointNames  = jointNames;
dyn.damping = damping;
end