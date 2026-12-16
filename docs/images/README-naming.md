# Screenshot Naming Convention

Pattern: `<layer>-<what-it-shows>.png` (lowercase, hyphen-separated, no spaces, no dates)

## Layer prefixes
- `dynamics-*`   — dynamics simulation / validation
- `ekf-ukf-*`    — state estimation comparisons
- `control-*`    — control demos and analysis
- `demo-*`       — standalone demo outputs

## Planned screenshots

### Dynamics (done)
- (captured during development, optional for README)

### State estimation (done)
- `ekf-ukf-comparison.png`       — EKF vs UKF time series + error  [HERO]
- `ekf-ukf-rmse-barchart.png`    — RMSE bar chart (noisy / EKF / UKF)

### Control (upcoming)
- `control-step-response.png`    — step response + annotations      [HERO]
- `control-trajectory-tracking.png` — desired vs actual
- `control-bode-margins.png`     — frequency domain (GM/PM)
- `control-root-locus.png`       — poles vs gain
- `control-pd-vs-computedtorque.png` — PD vs computed torque comparison

## Rules
1. Rename immediately after taking (don't wait — filenames get lost)
2. Move to docs/images/ once renamed
3. Commit screenshots together at the end (not per-file)
