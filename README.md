# MATLAB 6-Axis Dynamics & State Estimation

Euler-Lagrange dynamics, Kalman filtering (EKF + UKF), and computed-torque control for a six-axis robotic arm — in pure MATLAB.

This project **composes** the kinematic model from
[`matlab_6axis_robot_arm`](https://github.com/Awande07/matlab_6axis_robot_arm)
(reused via `addpath`, not copied).

## Status

🚧 **In progress** — building the dynamics, estimation, and control layers.

| Component | Status |
|---|---|
| Euler-Lagrange dynamics (M, C, G) | ⏳ Planned |
| Forward / inverse dynamics | ⏳ Planned |
| EKF state estimation | ⏳ Planned |
| UKF state estimation | ⏳ Planned |
| EKF vs UKF comparison | ⏳ Planned |
| PD / computed-torque control | ⏳ Planned |

## Repository Structure
matlab_6axis_dynamics_estimation/
├── src/
│ ├── dynamics/ # M(q), C(q,q̇), G(q), forward/inverse dynamics
│ ├── estimation/ # EKF, UKF, noisy encoder simulation
│ └── control/ # PD, computed-torque controllers
├── examples/ # Demo scripts
├── docs/images/ # Screenshots
├── README.md
├── .gitignore
└── LICENSE

## Prerequisites

- MATLAB R2026a with Robotics System Toolbox
- The old MATLAB project cloned at `~/Documents/matlab_6axis_robot_arm`

## Author

Awande Lindani Gcabashé — [@Awande07](https://github.com/Awande07)
