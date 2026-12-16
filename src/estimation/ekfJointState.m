function est = ekfJointState(meas, tauFun, dt, dyn, varargin)
%EKFJOINTSTATE Extended Kalman Filter for joint state estimation.
%
%   est = EKFJOINTSTATE(meas, tauFun, dt, dyn) runs an EKF over the
%   noisy joint measurements in meas (from simulateNoisyEncoders),
%   using the dynamics model with torque input tauFun(t).
%
%   State (12x1): x = [q; qd]  (positions; velocities)
%   Measurement (6x1): z = q + noise
%   Dynamics: discrete Euler integration of forwardDynamics
%
%   Inputs:
%     meas    - from simulateNoisyEncoders: .t, .z (Nx6), .q (Nx6)
%     tauFun  - function handle tau = tauFun(t) -> 6x1 torques
%     dt      - time step (from meas.t)
%     dyn     - dynamics params from robotDynamicsParams()
%
%   Name/Value:
%     'Q'     - 12x12 process noise covariance (default: 1e-6 * I)
%     'R'     - 6x6 measurement noise covariance (default: sigma^2 * I)
%     'x0'    - 12x1 initial state (default: [meas.z(1,:)'; zeros(6,1)])
%     'P0'    - 12x12 initial covariance (default: 1e-2 * I)
%
%   Returns est with:
%     .t    - time vector (Nx1)
%     .x    - estimated state (Nx12)  [q_est, qd_est]
%     .q    - estimated positions (Nx6)
%     .qd   - estimated velocities (Nx6)
%     .rmse_q  - RMSE vs true q (for validation)
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

    % ---- Parse inputs ----
    p = inputParser;
    addParameter(p, 'Q',  1e-6 * eye(12));
    addParameter(p, 'R',  meas.sigma^2 * eye(6));
    addParameter(p, 'x0', []);
    addParameter(p, 'P0', 1e-2 * eye(12));
    parse(p, varargin{:});
    opts = p.Results;

    N = numel(meas.t);
    if isempty(opts.x0)
        x = [meas.z(1,:)'; zeros(6,1)];   % start from first measurement
    else
        x = opts.x0;
    end
    P = opts.P0;

    % Measurement matrix: z = H * x, H = [I6 0_6]
    H = [eye(6), zeros(6, 6)];
    Q = opts.Q;
    R = opts.R;

    % Storage
    est.t  = meas.t;
    est.x  = zeros(N, 12);
    est.x(1,:) = x';

    for k = 1:N-1
        t_k = meas.t(k);
        tau_k = tauFun(t_k);
        if isrow(tau_k), tau_k = tau_k(:); end

        % ---- Predict ----
        [x_pred, F] = ekfPredict(x, tau_k, dt, dyn);
        P_pred = F * P * F' + Q;

        % ---- Update ----
        z_k = meas.z(k+1, :)';
        y   = z_k - H * x_pred;                  % innovation
        S   = H * P_pred * H' + R;               % innovation covariance
        K   = P_pred * H' / S;                   % Kalman gain
        x   = x_pred + K * y;
        P   = (eye(12) - K * H) * P_pred;

        est.x(k+1, :) = x';
    end

    est.q  = est.x(:, 1:6);
    est.qd = est.x(:, 7:12);

    % ---- RMSE vs true (if available) ----
    if isfield(meas, 'q') && ~isempty(meas.q)
        err_q = est.q - meas.q;
        est.rmse_q = sqrt(mean(err_q(:).^2));
    else
        est.rmse_q = NaN;
    end
end

function [x_pred, F] = ekfPredict(x, tau, dt, dyn)
%EKFPREDICT One-step EKF prediction + Jacobian F via finite differences.
    q  = x(1:6);
    qd = x(7:12);

    % Nominal one-step prediction (Euler)
    qdd = forwardDynamics(q, qd, tau, dyn);
    q_pred  = q  + dt * qd;
    qd_pred = qd + dt * qdd;
    x_pred  = [q_pred; qd_pred];

    % ---- Jacobian F = df/dx (12x12) via central finite differences ----
    eps_d = 1e-6;
    F = zeros(12, 12);
    for j = 1:12
        e_j = zeros(12, 1); e_j(j) = 1;
        % x + eps
        q_p  = q  + eps_d * e_j(1:6);
        qd_p = qd + eps_d * e_j(7:12);
        qdd_p = forwardDynamics(q_p, qd_p, tau, dyn);
        xp = [q_p  + dt * qd_p; qd_p + dt * qdd_p];
        % x - eps
        q_m  = q  - eps_d * e_j(1:6);
        qd_m = qd - eps_d * e_j(7:12);
        qdd_m = forwardDynamics(q_m, qd_m, tau, dyn);
        xm = [q_m  + dt * qd_m; qd_m + dt * qdd_m];
        % derivative
        F(:, j) = (xp - xm) / (2 * eps_d);
    end
end