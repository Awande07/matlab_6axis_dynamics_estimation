# MATLAB 6-Axis Dynamics & State Estimation

![MATLAB](https://img.shields.io/badge/MATLAB-R2026a-blue)
![Toolbox](https://img.shields.io/badge/Toolbox-Control_System-blue)
![Toolbox](https://img.shields.io/badge/Toolbox-Robotics_System-blue)
![License](https://img.shields.io/badge/License-MIT-green)
![Platform](https://img.shields.io/badge/Platform-Linux-lightgrey)
![Status](https://img.shields.io/badge/Status-Complete-brightgreen)

**Euler-Lagrange dynamics, Kalman filtering (EKF + UKF), and computed-torque control for a six-axis robotic arm, pure MATLAB, from first principles.**

The arm at its vertical equilibrium is **unstable** (an inverted-pendulum mode). This project derives its full nonlinear dynamics, implements **two Kalman filters** to estimate the joint state from noisy encoders, and designs controllers that **stabilize and track perfectly**.

> **Part of a 4-project:** this project composes the kinematic model from
> [matlab_6axis_robot_arm](https://github.com/Awande07/matlab_6axis_robot_arm) (DH parameters, IK, trajectory planning) — reused via `addpath`, not copied.

---

##  Project Showcase

| State Estimation — EKF vs UKF | Control — PD vs Computed-Torque |
| :---: | :---: |
| ![EKF vs UKF](docs/images/ekf-ukf-comparison.png) | ![Step response](docs/images/control-step-response.png) |
| *Both filters recover the true state (noisy RMSE 0.016 → 0.0072 rad)* | *PD fails (1.15 rad error); computed-torque tracks perfectly (0.000)* |

---

##  Architecture

```mermaid
flowchart TB
    subgraph DYN["Dynamics — Euler-Lagrange"]
        direction LR
        M["M(q)<br/>mass matrix<br/>(Jacobian form)"]
        C["C(q,q̇)<br/>Coriolis<br/>(Christoffel)"]
        G["G(q)<br/>gravity"]
        D["D<br/>damping"]
        M --> EOM["M·q̈ + C·q̇ + G + D·q̇ = τ"]
        C --> EOM
        G --> EOM
        D --> EOM
    end

    EOM --> FD["forwardDynamics<br/>(ode45)"]
    EOM --> ID["inverseDynamics<br/>(exact inverse)"]

    FD --> SIM["simulateForwardDynamics<br/>true trajectory"]
    SIM --> NOISE["simulateNoisyEncoders<br/>+ Gaussian noise σ=0.02"]
    NOISE --> EKF["EKF<br/>finite-diff Jacobians"]
    NOISE --> UKF["UKF<br/>25 sigma points"]
    EKF --> CMP["compareFilters<br/>2.2× RMSE reduction"]
    UKF --> CMP

    ID --> CTRL["computedTorqueController<br/>feedback linearization"]
    CTRL --> CL["simulateClosedLoop<br/>perfect tracking"]
    CTRL --> LIN["linearizeArm<br/>(A, B, C, D)"]
    LIN --> S4["Section 4 analysis<br/>poles · Bode · locus · stepinfo"]

    style EOM fill:#1f6feb,color:#fff
    style CMP fill:#2ea043,color:#fff
    style CL fill:#2ea043,color:#fff
    style S4 fill:#8957e5,color:#fff
```

**Three layers:**
- **Dynamics** (blue) — the Euler-Lagrange model, derived from first principles, verified six ways
- **State Estimation** (green) — EKF + UKF on noisy encoders, 2.2× RMSE reduction
- **Control** (purple) — PD (fails) vs computed-torque (perfect), with the Section 4 analysis tools

---

##  Mathematical Foundations

### The Euler-Lagrange Equation

For an N-DOF serial manipulator with generalized coordinates **q** ∈ ℝᴺ:

**M(q)·q̈ + C(q,q̇)·q̇ + G(q) + D·q̇ = τ**

where:
- **M(q) ∈ ℝᴺˣᴺ** — mass/inertia matrix (symmetric, positive definite)
- **C(q,q̇) ∈ ℝᴺˣᴺ** — Coriolis/centrifugal matrix
- **G(q) ∈ ℝᴺ** — gravity torque vector
- **D ∈ ℝᴺˣᴺ** — viscous damping matrix (diagonal)
- **τ ∈ ℝᴺ** — applied joint torques

### Mass Matrix — Jacobian Formulation

```
M(q) = Σᵢ [ mᵢ · Jvᵢᵀ·Jvᵢ  +  Jωᵢᵀ·Rᵢ·Iᵢ·Rᵢᵀ·Jωᵢ ]
```

where for each link `i`:
- **Jvᵢ ∈ ℝ³ˣ⁶** — linear velocity Jacobian of link `i`'s center of mass
- **Jωᵢ ∈ ℝ³ˣ⁶** — angular velocity Jacobian of link `i`
- **Rᵢ ∈ ℝ³ˣ³** — rotation from link `i`'s local frame to world
- **Iᵢ ∈ ℝ³ˣ³** — inertia tensor in the local frame
- **mᵢ, rᵢ** — mass and center of mass (from the kinematic model)

### Coriolis Matrix — Christoffel Symbols

```
Cᵢⱼ(q, q̇) = Σₖ cᵢⱼₖ · q̇ₖ

cᵢⱼₖ = ½ · ( ∂Mᵢⱼ/∂qₖ + ∂Mᵢₖ/∂qⱼ − ∂Mⱼₖ/∂qᵢ )
```

The **skew-symmetry theorem** (Ṁ − 2C is skew-symmetric) is **verified** as the correctness test.

### Gravity Vector

```
Gⱼ = Σᵢ₌ⱼᴺ  mᵢ · gᵀ · Jvᵢ(:, j)
```

where **g = [0; 0; −9.81]** m/s² — the "moment arm" of each link's weight on joint `j`.

### Extended Kalman Filter (EKF)

State: **x = [q; q̇]** ∈ ℝ¹². Prediction via finite-difference Jacobian of the discrete dynamics; measurement **z = q** (linear).

```
A = ∂f/∂x  at (q, q̇, τ)   — 12×12, central finite differences
B = ∂f/∂τ                  — 12×6
```

### Unscented Kalman Filter (UKF)

**2n + 1 = 25 sigma points** propagated through the nonlinear dynamics — **no Jacobians**. Second-order accurate.

```
X = [ x,  x ± √(c)·L ]      (L = Cholesky of P)
Y = f(X)                      (propagate each point)
x̂ = Σ wᵢ·Yᵢ   P̂ = Σ wᵢ·(Yᵢ − x̂)(Yᵢ − x̂)ᵀ + Q
```

### Computed-Torque Control (Feedback Linearization)

```
τ = M(q)·(q̈_des + Kd·ė + Kp·e) + C(q,q̇)·q̇ + G(q) + D·q̇
```

where **e = q_des − q**, **ė = q̇_des − q̇**. **This cancels the nonlinear dynamics** and imposes the linear error dynamics:

```
ë + Kd·ė + Kp·e = 0
```

With **Kp = ωₙ²·I, Kd = 2ζωₙ·I** (critically damped, ζ = 1), the closed loop is a **stable second-order system** per joint.

### Linearization at Equilibrium

Around `(q_eq, q̇_eq = 0, τ_eq = G(q_eq))`:

```
A = ∂f/∂x |_(q_eq,0,G)   B = ∂f/∂τ |_(q_eq,0,G)
```

Gives the linear state-space model `(A, B, C = [I₆ 0], D = 0)` — used for the **Control System Toolbox** analysis (poles, Bode, eigenvalue locus).

---

##  Project Overview

| Layer | Component | Status | Description |
| :--- | :--- | :--- | :--- |
| **Dynamics** | Mass matrix `M(q)` |  Complete | Jacobian-based; symmetric, positive definite, configuration-dependent |
| **Dynamics** | Coriolis `C(q,q̇)` |  Complete | Christoffel-symbol formulation; skew-symmetry theorem verified |
| **Dynamics** | Gravity `G(q)` |  Complete | Shoulder ≈ −75 N·m, zero at vertical (physically correct) |
| **Dynamics** | Forward / inverse |  Complete | `ode45` integration; inverse is exact inverse (round-trip 3×10⁻¹⁴) |
| **Estimation** | EKF |  Complete | Jacobian-based; 2.21× RMSE reduction |
| **Estimation** | UKF |  Complete | Sigma points (no Jacobians); 2.22× RMSE reduction |
| **Estimation** | Noisy encoders |  Complete | i.i.d. Gaussian noise simulation (σ = 0.02 rad) |
| **Control** | PD (naive) |  Complete | **Fails** — 1.15 rad steady-state error (unstable under PD) |
| **Control** | Computed-torque |  Complete | Feedback linearization — **0.000 rad** error, 0% overshoot, 1.17 s settling |
| **Analysis** | Linearization |  Complete | Open-loop RHP pole +3.69 (inverted pendulum); closed-loop 0 RHP poles |
| **Analysis** | Section 4 tools |  Complete | Step response, poles, Bode, eigenvalue locus |

---

##  Verification Methodology & Key Results

### Dynamics — six verifications, all pass

| Verification | Test | Result |
| :--- | :--- | :--- |
| Mass matrix symmetric | `‖M − Mᵀ‖ < 1e-9` | Done |
| Mass matrix positive definite | all eigenvalues > 0 | Done |
| Mass matrix configuration-dependent | `M(0) ≠ M(q₁)` | Done |
| Coriolis skew-symmetry | `‖(Ṁ − 2C) + (Ṁ − 2C)ᵀ‖ < 1e-6` | Done |
| Equilibrium | `τ = G(q₀)` → max drift |  **0.000000 rad** |
| Inverse→forward round-trip | `‖fwd(inv(q̈)) − q̈‖` |  **3.02×10⁻¹⁴** |

**Why these tests prove correctness:**
- **Symmetry + positive definiteness** of M — required for the dynamics to be well-posed (M invertible)
- **Skew-symmetry of Ṁ − 2C** — a *theorem* of the Christoffel formulation; if it holds, C is correct
- **Equilibrium** — independently validates `forwardDynamics` against `gravityVector`
- **Round-trip** — proves `inverseDynamics` and `forwardDynamics` are exact inverses (to machine precision)

### State estimation — EKF vs UKF

| | Noisy | EKF | UKF |
| :--- | :---: | :---: | :---: |
| **RMSE (rad)** | 0.01603 | 0.00726 | **0.00722** |
| **Improvement** | — | 2.21× | **2.22×** |

**Engineering findings:**
- **Resampling to a uniform 100 Hz grid** was essential (ode45's adaptive time steps broke the EKF's fixed-`dt` prediction)
- **Q = 1e-5** is the sweet spot; UKF is slightly more accurate at the optimum but **more sensitive to Q** (at Q = 1e-3: UKF 1.26× vs EKF 2.21×)
- **Noise-free check** (`Q = R = 1e-10`): RMSE ≈ 8×10⁻⁴ — consistent with Euler discretization error, **not a bug** — confirms the filters are correct

### Control — the "unstable plant → stabilized" story

| Metric | PD (naive) | Computed-torque |
| :--- | :---: | :---: |
| **Final error** | 1.1514 rad | **0.0000 rad** |
| **Tracking RMSE** | 0.4196 rad | **0.0412 rad** |
| **Overshoot** | — | **0.00%** (critically damped) |
| **Settling time** | — | **1.167 s** |
| **Open-loop RHP poles** | **1 (+3.69, unstable!)** | — |
| **Closed-loop RHP poles** | — | **0 (stable)** |

**The engineering story:**
1. **The open-loop arm is unstable** — the linearization at vertical shows an **inverted-pendulum pole at +3.69** (+2.27 at a bent configuration). Without feedback, any perturbation makes the arm fall.
2. **The naive PD cannot stabilize it** — the Bode gain margin is **negative (−162 dB)** — the PD loop is unstable regardless of gain.
3. **The computed-torque controller** cancels the nonlinear dynamics (`M·v + C·q̇ + G + D·q̇`) and imposes **linear error dynamics** (`ë + Kd·ė + Kp·e = 0`). With **ωₙ = 5 rad/s, ζ = 1** (critically damped), the closed loop is **stable, 0% overshoot, 1.17 s settling, perfect tracking (0.000 rad)**.

**Control Systems Engineering Theory Section 4 tools applied:**
- **Step response** (`stepinfo`) — rise time, overshoot, settling time
- **Stability** — poles (open-loop RHP +3.69 → closed-loop all LHP)
- **Bode** — gain/phase margins on the PD open-loop (negative — PD fails)
- **Eigenvalue locus** — MIMO root locus (closed-loop poles vs gain)

---

##  Quick Start

### Prerequisites
- MATLAB R2026a with **Control System Toolbox** and **Robotics System Toolbox**
- The kinematic model cloned at `~/Documents/matlab_6axis_robot_arm`

### Run the demos

```matlab
% Add paths (old kinematic project + this project)
addpath(genpath('/home/awande/Documents/matlab_6axis_robot_arm/src'));
addpath(genpath('/home/awande/Documents/matlab_6axis_dynamics_estimation/src'));

% Dynamics verification (6 checks, 2 figures)
cd examples; demo_dynamics

% State estimation (EKF vs UKF, 2 figures — the hero plot)
demo_kalman

% Control systems analysis (5 figures — step response, poles, Bode, locus)
demo_control
```

### Use the functions directly

```matlab
dyn = robotDynamicsParams();

% Dynamics
M = massMatrix(q, dyn);
C = coriolisMatrix(q, qd, dyn);
G = gravityVector(q, dyn);
qdd = forwardDynamics(q, qd, tau, dyn);
tau = inverseDynamics(q, qd, qdd, dyn);

% State estimation
sim  = simulateForwardDynamics(q0, qd0, tauFun, [0 5], dyn);
meas = simulateNoisyEncoders(sim, 0.02);
est  = ekfJointState(meas, tauFun, dt, dyn);   % or ukfJointState

% Control
sim_ct = simulateClosedLoop(q0, qd0, [], q_des, qd_des, qdd_des, Kp, Kd, [0 3], dyn, 'computed-torque');
[A, B, C, D] = linearizeArm(q_eq, dyn);
```

---

##  Repository Structure

```
matlab_6axis_dynamics_estimation/
├── src/
│   ├── dynamics/
│   │   ├── robotDynamicsParams.m    # Physical params (mass, CoM, inertia, damping)
│   │   ├── linkTransforms.m         # World transforms for all 6 links (DH)
│   │   ├── massMatrix.m             # M(q) — Jacobian formulation
│   │   ├── coriolisMatrix.m         # C(q,qd) — Christoffel symbols
│   │   ├── gravityVector.m          # G(q)
│   │   ├── forwardDynamics.m        # qdd = M⁻¹(τ − C·q̇ − G − D·q̇)
│   │   ├── simulateForwardDynamics.m# ode45 integration
│   │   └── inverseDynamics.m        # τ = M·q̈ + C·q̇ + G + D·q̇
│   ├── estimation/
│   │   ├── simulateNoisyEncoders.m  # Gaussian encoder noise
│   │   ├── ekfJointState.m          # Extended Kalman Filter
│   │   ├── ukfJointState.m          # Unscented Kalman Filter
│   │   └── compareFilters.m         # EKF vs UKF comparison plots
│   └── control/
│       ├── pdController.m           # Naive PD
│       ├── computedTorqueController.m # Feedback linearization
│       ├── simulateClosedLoop.m     # Closed-loop ode45 simulation
│       └── linearizeArm.m           # Linearization (A, B, C, D) at equilibrium
├── examples/
│   ├── demo_dynamics.m              # Dynamics verification suite
│   ├── demo_kalman.m                # EKF vs UKF demo
│   └── demo_control.m               # Section 4 control analysis
├── docs/images/                     # Screenshots + naming convention
├── README.md
├── .gitignore
└── LICENSE
```

---

##  Gallery

Additional screenshots (click to view):

| Free-fall | Equilibrium | Open-loop poles | Closed-loop poles |
| :---: | :---: | :---: | :---: |
| ![ff](docs/images/dynamics-freefall.png) | ![eq](docs/images/dynamics-equilibrium.png) | ![ol](docs/images/control-openloop-poles.png) | ![cl](docs/images/control-closedloop-poles.png) |

| Bode (PD, unstable) | Eigenvalue locus | RMSE bar chart |
| :---: | :---: | :---: |
| ![bode](docs/images/control-bode-pd-unstable.png) | ![locus](docs/images/control-eigenvalue-locus.png) | ![rmse](docs/images/ekf-ukf-rmse-barchart.png) |

---

##  Known Limitations

- **Physical parameters are engineering estimates.** Link masses, centers of mass, and inertia tensors are realistic estimates for a 2.19 m industrial-scale arm — not measured from a physical robot. The damping coefficients are also estimates. All are documented in `robotDynamicsParams.m` and easily replaceable with measured/CAD values.
- **Linearization is around a single operating point.** The Bode/eigenvalue analysis is valid for small deviations around the chosen equilibrium. The nonlinear behavior far from it is captured by the nonlinear simulation (`simulateClosedLoop`), not the linear model.
- **The Bode gain margin is negative** — because the **PD loop is unstable** (correct — the naive PD does not stabilize the inverted pendulum). The computed-torque controller has no classical "loop gain" (it is feedback linearization), so the classical margin analysis does not directly apply to it.
- **The EKF/UKF use finite-difference Jacobians** (EKF) / sigma points (UKF) — accurate but computationally heavy. A production implementation would use analytical Jacobians or a C++ implementation. The 100 Hz resampling makes the demos practical.
- **The damping constants are assumed**, not identified. A real system would use system identification (System Identification Toolbox is available).

---

##  Skills Demonstrated

| Skill Category | Specific Skills Demonstrated |
| :--- | :--- |
| **Control Systems** | **Feedback Linearization:** Derived and implemented computed-torque control that cancels the nonlinear Euler-Lagrange dynamics, imposing linear error dynamics. Analyzed stability with poles, step response (`stepinfo`), Bode (margins), and eigenvalue locus — including diagnosing the unstable open-loop (RHP pole +3.69) and the naive PD's failure. |
| **Dynamics Modeling** | **Euler-Lagrange from First Principles:** Derived the mass matrix (Jacobian form), Coriolis matrix (Christoffel symbols), gravity vector, and viscous damping for a 6-DOF arm from its DH parameters. Validated with the skew-symmetry theorem, equilibrium test, and inverse round-trip (3×10⁻¹⁴). |
| **State Estimation** | **Kalman Filtering:** Implemented both the Extended Kalman Filter (finite-difference Jacobians) and Unscented Kalman Filter (sigma points, no Jacobians) on noisy encoder measurements. Achieved 2.2× RMSE reduction; compared robustness and Q-sensitivity of both filters. |
| **Mathematical Modeling** | **Linear Algebra & Nonlinear Analysis:** Finite-difference Jacobians (A, B), linearization at equilibrium, eigenvalue analysis, positive-definite validation, skew-symmetry verification, Cholesky-based sigma points. |
| **Numerical Methods** | **ODE Integration & Time Stepping:** `ode45` (adaptive) for nonlinear dynamics; central finite differences for derivatives; uniform resampling (100 Hz) to reconcile adaptive integrator output with fixed-step estimation. |
| **Software Engineering** | **Modular, Compositional Design:** 17 functions in three layers (dynamics, estimation, control) + 3 demos. Composes the existing kinematic model via `addpath` (no duplication). Defensive validation, clear docstrings, reproducible demos. |
| **Data Visualization** | **Control Systems Plots:** Time series, s-plane pole plots, step responses, Bode plots with margins, eigenvalue locus, RMSE bar charts — all standard control-engineering visualizations. |

---

##  License

MIT — see [LICENSE](LICENSE).

---

## 👤 Author

**Awande Lindani Gcabashé** — [@Awande07](https://github.com/Awande07) | awandelindani07@gmail.com

- BSc Applied Mathematics & Computer Science student (independent robotics & data science portfolio)
- Robotics Technician (1 year experience)
- Python & MATLAB developer
- Data Science & Robotics dual-track

**About this project:** Built entirely from scratch — no tutors, no lab equipment, no physical robot — using university-provided MATLAB licenses. Demonstrates that mastering graduate-level control systems and state estimation is possible through self-directed learning.

---

##  Acknowledgments

- [University of South Africa](https://www.unisa.ac.za) — Applied Mathematics & Computer Science
- [MathWorks](https://www.mathworks.com) — MATLAB, Control System Toolbox, Robotics System Toolbox
- [Denavit, J., & Hartenberg, R. S. (1955)](https://doi.org/10.1115/1.4011045) — A kinematic notation for lower-pair mechanisms based on matrices
- [Craig, J. J. (2005)](https://www.pearson.com) — Introduction to Robotics: Mechanics and Control
- [Siciliano, B., & Khatib, O. (2016)](https://link.springer.com/book/10.1007/978-3-319-32552-1) — Springer Handbook of Robotics
- [MathWorks (2026)](https://www.mathworks.com) — Robotics System Toolbox Documentation

---

**Built with persistence > perfect conditions. 🇿🇦**
