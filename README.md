<div align="center">

# Sailaja Kolluru

**UAV Control Researcher · Nonlinear & Optimal Flight Systems · MATLAB, Simulink & Python**

[![GitHub](https://img.shields.io/badge/GitHub-@sailajasyam-181717?style=flat-square&logo=github)](https://github.com/sailajasyam)
[![Repositories](https://img.shields.io/badge/Repositories-29-0969da?style=flat-square&logo=github)](https://github.com/sailajasyam?tab=repositories)
[![Roadmap](https://img.shields.io/badge/Project-UAV%20Research%20Roadmap-2ea44f?style=flat-square&logo=github)](https://github.com/users/sailajasyam/projects/1)
[![Email](https://img.shields.io/badge/Email-Contact-EA4335?style=flat-square&logo=gmail&logoColor=white)](mailto:sailajakolluru@gmail.com)

</div>

---

## About

I design, simulate, and benchmark **robust nonlinear flight control, disturbance rejection, optimal control, state estimation, and autonomous navigation systems** for Unmanned Aerial Vehicles (UAVs) in **MATLAB, Simulink, and Python**.

My open-source portfolio spans **26 modular UAV repositories** covering **6-DOF quadrotor & VTOL dynamics**, **80 state/disturbance observers**, **Physics-Informed Neural Networks (PINNs)**, **Agentic AI mission compilation**, **Digital Twins**, **Terrain-Following LiDAR**, **MPC/LQR & PSO auto-tuning**, **3D RRT\* & minimum-snap planning**, **fault-tolerant swarms**, and **CBF geofencing**.

---

## Featured Projects

### 1. Unified UAV Disturbance & State Observers Suite (80 Observers)
> `MATLAB` `Python` `Luenberger` `Kalman` `EKF` `UKF` `SMO` `HOSMO` `LESO` `NLESO` `FTESO` `PTESO` `UDE` `RBF-NN`

Unified benchmark suite implementing **80 state and disturbance observers** across linear, stochastic, Kalman/Bayesian, sliding-mode, finite/fixed/prescribed-time, neural, frequency-domain, passivity, and contraction-theory architectures.

- **80 Observer Architectures** — Complete Python library (`uav_observers/`) + unified MATLAB bank (`uav_observer_bank.m`) + deep-dive theory guide
- **Verified** — `unittest` suite confirming convergence across all 80 observers

[![Repo](https://img.shields.io/badge/GitHub-uav--disturbance--observers-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-disturbance-observers)

---

### 2. 6-DOF Quadrotor Control & Disturbance Observer Framework
> `MATLAB` `Simulink` `FTCSMC` `Tanh-NLESO` `FTESO` `ADRC` `RK4`

Modular 6-DOF nonlinear quadrotor flight control and disturbance estimation suite with programmatic Simulink model generation.

- **Full 6-DOF Plant & 4 Controllers** — Cascaded PD, `tanh`-SMC, Fixed-Time Terminal SMC (FTCSMC), and ADRC with $-\hat{d}/m$ feedforward
- **Simulink Builder** — Programmatically generates `quadrotor_control_sim.slx` via `build_simulink_model.m`

[![Repo](https://img.shields.io/badge/GitHub-uav--quadrotor--control-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-quadrotor-control)

---

### 3. Constrained MPC & LQR Optimal Flight Control
> `MATLAB` `LQR` `MPC` `Riccati` `QP` `Wind Gust Benchmark`

Optimal and predictive state-feedback control for a 12-state linearized quadrotor under actuator box constraints and external wind gusts.

- **LQR & Condensed MPC** — CARE/Riccati state-feedback and $N_p = 15$ constrained QP solver with wind-gust rejection benchmarks

[![Repo](https://img.shields.io/badge/GitHub-uav--mpc--lqr--control-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-mpc-lqr-control)

---

### 4. 3D RRT\* & Minimum-Snap Trajectory Planner
> `MATLAB` `3D RRT*` `Minimum-Snap` `7th-Order Polynomial` `Dynamic Replanning`

Sampling-based 3D obstacle-free path planning paired with $C^3$-smooth minimum-snap trajectory generation and moving-obstacle replanning.

- **Static & Dynamic Environments** — Neighborhood rewiring, $+0.35\text{m}$ safety inflation, and receding-horizon moving-obstacle avoidance

[![Repo](https://img.shields.io/badge/GitHub-uav--trajectory--planner-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-trajectory-planner)

---

### 5. Fault-Tolerant Multi-UAV Swarm Formation
> `MATLAB` `Consensus Control` `APF` `Leader Election` `Multi-Agent`

Decentralized $N$-UAV formation control with Artificial Potential Field (APF) collision avoidance and dynamic leader-loss recovery.

- **Leader-Loss Reconfiguration** — Detects agent dropout, isolates failed links, elects a healthy leader, and shifts formation offsets

[![Repo](https://img.shields.io/badge/GitHub-uav--swarm--formation-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-swarm-formation)

---

### 6. Python 6-DOF Nonlinear Quadrotor Simulator
> `Python` `NumPy` `Matplotlib` `FTCSMC` `Tanh-NLESO` `unittest`

Pure-Python 6-DOF quadrotor dynamics, nonlinear controllers, and extended state observers with automated unit tests.

- **Verified** — `unittest` suite validating closed-loop hover convergence and NLESO disturbance estimation (`2/2` passing)

[![Repo](https://img.shields.io/badge/GitHub-uav--python--sim-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-python-sim)

---

## All 29 Repositories by Domain

<details open>
<summary><strong>Control Systems Engineering Benchmarks (3 Repos)</strong></summary>

- [**control-inverted-pendulum-lqr-mpc**](https://github.com/sailajasyam/control-inverted-pendulum-lqr-mpc) — Cart-pole energy swing-up & LQR upright stabilization (`Python`)
- [**control-kalman-state-space-lab**](https://github.com/sailajasyam/control-kalman-state-space-lab) — State-space controllability, LQR & Kalman LQG separation principle lab (`MATLAB`)
- [**control-robust-hinf-mu-synthesis**](https://github.com/sailajasyam/control-robust-hinf-mu-synthesis) — Robust loop-shaping control across $\pm 40\%$ parametric uncertainty (`Python`)

</details>

<details open>
<summary><strong>Control, Optimization &amp; Airframe Dynamics (7 Repos)</strong></summary>

- [**uav-quadrotor-control**](https://github.com/sailajasyam/uav-quadrotor-control) — 6-DOF plant, PD, SMC, FTCSMC, ADRC, LESO/NLESO/FTESO & Simulink builder (`MATLAB`)
- [**uav-mpc-lqr-control**](https://github.com/sailajasyam/uav-mpc-lqr-control) — Infinite-horizon LQR & constrained MPC under wind gusts (`MATLAB`)
- [**uav-geometric-se3-control**](https://github.com/sailajasyam/uav-geometric-se3-control) — Singularity-free geometric tracking control on $SE(3)$ (`Python`)
- [**uav-slung-load-control**](https://github.com/sailajasyam/uav-slung-load-control) — Cable-suspended slung-load dynamics & anti-swing control (`MATLAB`)
- [**uav-vtol-transition-control**](https://github.com/sailajasyam/uav-vtol-transition-control) — Tilt-rotor VTOL hover-to-cruise transition corridor control (`MATLAB`)
- [**uav-pid-pso-autotuner**](https://github.com/sailajasyam/uav-pid-pso-autotuner) — Particle Swarm Optimization (PSO) ITAE PID auto-tuner (`MATLAB`)
- [**uav-energy-optimal-landing**](https://github.com/sailajasyam/uav-energy-optimal-landing) — Minimum-energy precision landing with ground-effect compensation (`MATLAB`)

</details>

<details open>
<summary><strong>Observers, Sensor Fusion &amp; Fault Tolerance (5 Repos)</strong></summary>

- [**uav-disturbance-observers**](https://github.com/sailajasyam/uav-disturbance-observers) — 80 state & disturbance observers + theory/tuning guide (`MATLAB` / `Python`)
- [**uav-ekf-sensor-fusion**](https://github.com/sailajasyam/uav-ekf-sensor-fusion) — 6-state Extended Kalman Filter fusing IMU, GPS & Barometer (`Python`)
- [**uav-wind-field-estimation**](https://github.com/sailajasyam/uav-wind-field-estimation) — Wind-triangle estimator & Gaussian-kernel spatial wind map (`Python`)
- [**uav-fault-tolerant-control**](https://github.com/sailajasyam/uav-fault-tolerant-control) — Actuator FDIR & weighted pseudo-inverse rotor allocation (`MATLAB`)
- [**uav-sensor-fault-diagnosis**](https://github.com/sailajasyam/uav-sensor-fault-diagnosis) — Barometer & IMU bias fault detection via EWMA residuals (`MATLAB`)

</details>

<details open>
<summary><strong>Planning, Avoidance, Swarms &amp; Safety (6 Repos)</strong></summary>

- [**uav-terrain-following-radar**](https://github.com/sailajasyam/uav-terrain-following-radar) — Forward-looking LiDAR/radar terrain-following & AGL altitude control (`MATLAB`)
- [**uav-trajectory-planner**](https://github.com/sailajasyam/uav-trajectory-planner) — 3D RRT\*, 7th-order minimum-snap & dynamic obstacle replanning (`MATLAB`)
- [**uav-obstacle-avoidance-optical-flow**](https://github.com/sailajasyam/uav-obstacle-avoidance-optical-flow) — 2D/3D optical flow & time-to-collision reactive avoidance (`MATLAB`)
- [**uav-swarm-formation**](https://github.com/sailajasyam/uav-swarm-formation) — Consensus V-formation, APF avoidance & leader-loss recovery (`MATLAB`)
- [**uav-geo-fence-safety-filter**](https://github.com/sailajasyam/uav-geo-fence-safety-filter) — Control Barrier Function (CBF) 3D geofence & altitude filter (`MATLAB`)
- [**uav-gimbal-target-tracking**](https://github.com/sailajasyam/uav-gimbal-target-tracking) — 2-axis camera gimbal stabilization & moving target LOS tracking (`MATLAB`)

</details>

<details open>
<summary><strong>Python Simulation, PINNs, Agentic AI &amp; Datasets (8 Repos)</strong></summary>

- [**uav-digital-twin-sim**](https://github.com/sailajasyam/uav-digital-twin-sim) — Real-time UAV Digital Twin & predictive propulsion anomaly monitor (`Python`)
- [**uav-flight-benchmark-dataset**](https://github.com/sailajasyam/uav-flight-benchmark-dataset) — Synthetic 100 Hz 6-DOF UAV hover, wind-gust & rotor-fault CSV datasets (`CSV` / `Python`)
- [**uav-pinn-aerodynamics-control**](https://github.com/sailajasyam/uav-pinn-aerodynamics-control) — Physics-Informed Neural Network (PINN) residual aerodynamics learning & control (`Python`)
- [**uav-llm-mission-copilot**](https://github.com/sailajasyam/uav-llm-mission-copilot) — Agentic AI natural-language-to-UAV mission compiler with NFZ/geofence safety verifier (`Python`)
- [**uav-python-sim**](https://github.com/sailajasyam/uav-python-sim) — 6-DOF RK4 quadrotor simulator with PD, SMC, FTCSMC & Tanh-NLESO (`Python`)
- [**uav-rl-hover-control**](https://github.com/sailajasyam/uav-rl-hover-control) — REINFORCE Policy Gradient UAV hover & altitude control (`Python`)
- [**uav-px4-mavlink-bridge**](https://github.com/sailajasyam/uav-px4-mavlink-bridge) — PX4/MAVLink offboard flight state machine & SITL mission runner (`Python`)
- [**uav-battery-endurance-planner**](https://github.com/sailajasyam/uav-battery-endurance-planner) — Aerodynamic power model, battery SoC & automatic RTL planner (`Python`)

</details>

---

## Technical Skills

**Flight Control & Estimation**
`PID / PD` `SMC` `FTCSMC` `ADRC` `SE(3) Geometric` `LQR` `MPC` `CBF` `LESO / NLESO / FTESO` `EKF / UKF / CKF` `FDIR` `PSO`

**Planning, Vision & Swarms**
`3D RRT*` `Minimum-Snap` `Optical Flow` `TTC` `Consensus Formation` `APF` `PX4 / MAVLink` `Reinforcement Learning`

**Languages & Tools**
`MATLAB` `Simulink` `Python` `NumPy` `Matplotlib` `LaTeX` `Git` `GitHub` `VS Code`

---

## Freelance Services & Consulting

Available for **freelance R&D, simulation, and technical consulting** in UAV flight control and aerial autonomy:

| Service Area | Deliverables | Stack |
| :--- | :--- | :--- |
| **6-DOF UAV Modeling & Control** | Nonlinear dynamics, PID/LQR/MPC/SMC/FTCSMC tuning & Simulink models | `MATLAB` / `Simulink` |
| **Disturbance & State Estimation** | ESO, NLESO, FTESO, Super-Twisting, EKF/UKF sensor fusion | `MATLAB` / `Python` |
| **Path Planning & Autonomy** | 3D RRT\*, minimum-snap trajectories, CBF safety & swarm coordination | `MATLAB` / `Python` |
| **PX4 / Python SITL & RL** | Digital twins, PINN aerodynamics, RL controllers & benchmark datasets | `Python` / `NumPy` |

📩 **For freelance projects or consulting:** [sailajakolluru@gmail.com](mailto:sailajakolluru@gmail.com)

---

## Currently

- Expanding reproducible **UAV flight control, observer, and autonomy** benchmarks in MATLAB and Python
- Exploring **fixed-time disturbance rejection**, **safe CBF control**, and **reinforcement learning** for aerial robotics
- Maintaining the [**UAV Research Roadmap**](https://github.com/users/sailajasyam/projects/1)

---

<div align="center">

*India · UAV & Nonlinear Flight Control Research*

</div>
