function C = coriolisMatrix(q, qd, dyn)
%CORIOLISMATRIX Coriolis/centrifugal matrix C(q, qd) for the 6-axis arm.
%
%   C = CORIOLISMATRIX(q, qd, dyn) returns the 6x6 Coriolis/centrifugal
%   matrix using the Christoffel-symbol formulation:
%       C_ij(q, qd) = sum_k c_ijk * qd_k
%       c_ijk = 0.5 * ( dM_ij/dq_k + dM_ik/dq_j - dM_jk/dq_i )
%
%   The partial derivatives dM/dq_k are computed by central finite
%   differences on massMatrix (smooth function, accurate to ~1e-8).
%
%   The Coriolis torque vector is C * qd (used in forwardDynamics).
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

if isrow(q), q = q(:); end
if isrow(qd), qd = qd(:); end
if numel(q) ~= 6 || numel(qd) ~= 6
    error('coriolisMatrix:badInput', 'q and qd must be 6x1');
end

% ---- Partial derivatives dM/dq_k (6 matrices, each 6x6) ----
eps_d = 1e-6;              % finite-difference step
dM_dq = zeros(6, 6, 6);    % dM_dq(:,:,k) = dM/dq_k
for k = 1:6
    e_k = zeros(6, 1); e_k(k) = 1;
    M_plus  = massMatrix(q + eps_d * e_k, dyn);
    M_minus = massMatrix(q - eps_d * e_k, dyn);
    dM_dq(:, :, k) = (M_plus - M_minus) / (2 * eps_d);
end

% ---- Christoffel symbols + C matrix ----
C = zeros(6, 6);
for i = 1:6
    for j = 1:6
        c_ij = 0;
        for k = 1:6
            c_ijk = 0.5 * ( dM_dq(i, j, k) ...
                + dM_dq(i, k, j) ...
                - dM_dq(j, k, i) );
            c_ij = c_ij + c_ijk * qd(k);
        end
        C(i, j) = c_ij;
    end
end
end