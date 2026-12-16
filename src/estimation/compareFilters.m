function compareFilters(meas, tauFun, dt, dyn, varargin)
%COMPAREFILTERS Compare EKF and UKF on the same noisy measurements.
%
%   COMPAREFILTERS(meas, tauFun, dt, dyn) runs both the EKF and UKF
%   on the same data and produces comparison plots:
%     - time series (true / noisy / EKF / UKF) for a selected joint
%     - error time series (|estimate - true|)
%     - RMSE bar chart
%
%   Optional Name/Value:
%     'Q'      - process noise (default: 1e-5 * eye(12))
%     'Joint'  - joint index to plot (default: 2, the shoulder)
%     'Save'   - file path prefix to save figures (default: '')
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

p = inputParser;
addParameter(p, 'Q', 1e-5 * eye(12));
addParameter(p, 'Joint', 2);
addParameter(p, 'Save', '');
parse(p, varargin{:});
opts = p.Results;

% ---- Run both filters ----
fprintf('Running EKF...\n');
est_ekf = ekfJointState(meas, tauFun, dt, dyn, 'Q', opts.Q);
fprintf('Running UKF...\n');
est_ukf = ukfJointState(meas, tauFun, dt, dyn, 'Q', opts.Q);

% ---- RMSE ----
rmse_noisy = sqrt(mean((meas.z(:) - meas.q(:)).^2));
rmse_ekf   = est_ekf.rmse_q;
rmse_ukf   = est_ukf.rmse_q;

fprintf('\nFilter comparison:\n');
fprintf('  Noisy RMSE:  %.5f rad\n', rmse_noisy);
fprintf('  EKF RMSE:    %.5f rad  (%.2fx improvement)\n', rmse_ekf, rmse_noisy/rmse_ekf);
fprintf('  UKF RMSE:    %.5f rad  (%.2fx improvement)\n', rmse_ukf, rmse_noisy/rmse_ukf);

% ---- Plot ----
j = opts.Joint;
t = meas.t;

% Figure 1: time series + error
fig1 = figure('Name', 'EKF vs UKF — State Estimation', ...
    'Position', [100 100 1200 800]);

subplot(2,1,1);
plot(t, meas.q(:,j), 'k-',  'LineWidth', 2); hold on;
plot(t, meas.z(:,j), 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5);
plot(t, est_ekf.q(:,j), 'b-',  'LineWidth', 1.5);
plot(t, est_ukf.q(:,j), 'r--', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('Joint angle (rad)');
title(sprintf('Joint %d — True / Noisy / EKF / UKF', j));
legend('True', 'Noisy', 'EKF', 'UKF', 'Location', 'best');
grid on;

subplot(2,1,2);
plot(t, abs(meas.z(:,j) - meas.q(:,j)), 'Color', [0.7 0.7 0.7], 'LineWidth', 0.8); hold on;
plot(t, abs(est_ekf.q(:,j) - meas.q(:,j)), 'b-',  'LineWidth', 1.2);
plot(t, abs(est_ukf.q(:,j) - meas.q(:,j)), 'r--', 'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('|Error| (rad)');
title(sprintf('Joint %d — Estimation Error', j));
legend('Noisy', 'EKF', 'UKF', 'Location', 'best');
grid on;

% Figure 2: RMSE bar chart
fig2 = figure('Name', 'RMSE Comparison', 'Position', [150 150 500 400]);
bar([rmse_noisy, rmse_ekf, rmse_ukf]);
set(gca, 'XTickLabel', {'Noisy', 'EKF', 'UKF'});
ylabel('RMSE (rad)');
title('Filter Comparison: RMSE');
grid on;

if ~isempty(opts.Save)
    saveas(fig1, [opts.Save '_timeseries.png']);
    saveas(fig2, [opts.Save '_rmse.png']);
    fprintf('Saved figures: %s_timeseries.png, %s_rmse.png\n', opts.Save, opts.Save);
end
end