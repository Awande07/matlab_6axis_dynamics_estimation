function est = ukfJointState(meas, tauFun, dt, dyn, varargin)
%UKFJOINTSTATE Unscented Kalman Filter for joint state estimation.
%
%   est = UKFJOINTSTATE(meas, tauFun, dt, dyn) runs a UKF over the
%   noisy joint measurements in meas (from simulateNoisyEncoders),
%   using the dynamics model with torque input tauFun(t).
%
%   State (12x1): x = [q; qd]  (positions; velocities)
%   Measurement (6x1): z = q + noise
%   Dynamics: discrete Euler integration of forwardDynamics
%
%   The UKF uses the Unscented Transform: 2n+1 = 25 sigma points
%   (n = 12) propagated through the nonlinear dynamics — no Jacobians.
%   This is second-order accurate (vs the EKF's first-order).
%
%   Name/Value:
%     'Q'   - 12x12 process noise covariance (default: 1e-5 * I)
%     'R'   - 6x6 measurement noise covariance (default: sigma^2 * I)
%     'x0'  - 12x1 initial state (default: [meas.z(1,:)'; zeros(6,1)])
%     'P0'  - 12x12 initial covariance (default: 1e-2 * I)
%     'alpha','beta','kappa' - UKF scaling (default: 1, 2, 0)
%
%   Returns est with:
%     .t    - time vector (Nx1)
%     .x    - estimated state (Nx12)
%     .q    - estimated positions (Nx6)
%     .qd   - estimated velocities (Nx6)
%     .rmse_q - RMSE vs true q (for validation)
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

    % ---- Parse inputs ----
    p = inputParser;
    addParameter(p, 'Q',     1e-5 * eye(12));
    addParameter(p, 'R',     meas.sigma^2 * eye(6));
    addParameter(p, 'x0',    []);
    addParameter(p, 'P0',    1e-2 * eye(12));
    addParameter(p, 'alpha', 1.0);
    addParameter(p, 'beta',  2.0);
    addParameter(p, 'kappa', 0.0);
    parse(p, varargin{:});
    opts = p.Results;

    n = 12;   % state dimension
    N = numel(meas.t);
    if isempty(opts.x0)
        x = [meas.z(1,:)'; zeros(6,1)];
    else
        x = opts.x0;
    end
    P = opts.P0;

    H = [eye(6), zeros(6, 6)];   % linear measurement
    Q = opts.Q;
    R = opts.R;

    % ---- UKF scaling ----
    lambda = opts.alpha^2 * (n + opts.kappa) - n;
    c = n + lambda;               % scaling for covariance weights

    % Weights (mean: Wm, covariance: Wc)
    Wm = [lambda / c; repmat(1 / (2*c), 2*n, 1)];
    Wc = [lambda / c + (1 - opts.alpha^2 + opts.beta); ...
          repmat(1 / (2*c), 2*n, 1)];

    est.t  = meas.t;
    est.x  = zeros(N, 12);
    est.x(1,:) = x';

    for k = 1:N-1
        t_k = meas.t(k);
        tau_k = tauFun(t_k);
        if isrow(tau_k), tau_k = tau_k(:); end

        % ---- 1. Sigma points from (x, P) ----
        X = sigmaPoints(x, P, c);   % 12 x 25 (each column = one sigma point)

        % ---- 2. Propagate each sigma point through dynamics ----
        Y = zeros(n, 2*n + 1);
        for j = 1:(2*n + 1)
            xj = X(:, j);
            qj  = xj(1:6);
            qdj = xj(7:12);
            qddj = forwardDynamics(qj, qdj, tau_k, dyn);
            q_pred  = qj  + dt * qdj;
            qd_pred = qdj + dt * qddj;
            Y(:, j) = [q_pred; qd_pred];
        end

        % ---- 3. Recover predicted mean + covariance ----
        x_pred = Y * Wm;                    % 12x1
        Y_diff = Y - x_pred;                % 12 x 25
        P_pred = (Y_diff .* Wc') * Y_diff' + Q;

        % ---- 4. Measurement prediction (linear: z = H*x) ----
        Z = H * Y;                          % 6 x 25
        z_pred = Z * Wm;                    % 6x1
        Z_diff = Z - z_pred;                % 6 x 25
        % Cross-covariance P_xz and innovation S
        P_xz = (Y_diff .* Wc') * Z_diff';   % 12 x 6
        S    = (Z_diff .* Wc') * Z_diff' + R;   % 6 x 6

        % ---- 5. Kalman update ----
        z_k = meas.z(k+1, :)';
        K = P_xz / S;
        x = x_pred + K * (z_k - z_pred);
        P = P_pred - K * S * K';

        est.x(k+1, :) = x';
    end

    est.q  = est.x(:, 1:6);
    est.qd = est.x(:, 7:12);

    if isfield(meas, 'q') && ~isempty(meas.q)
        err_q = est.q - meas.q;
        est.rmse_q = sqrt(mean(err_q(:).^2));
    else
        est.rmse_q = NaN;
    end
end

function X = sigmaPoints(x, P, c)
%SIGMAPOINTS Generate 2n+1 sigma points for the UKF.
    n = numel(x);
    X = zeros(n, 2*n + 1);
    X(:, 1) = x;
    % Cholesky of P (try P, fall back to P + tiny*I if not PD)
    try
        L = chol(P, 'lower');
    catch
        L = chol(P + 1e-12 * eye(n), 'lower');
    end
    L_c = L * sqrt(c);
    for i = 1:n
        X(:, 1+i)    = x + L_c(:, i);
        X(:, 1+n+i)  = x - L_c(:, i);
    end
end