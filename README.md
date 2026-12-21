<div align="center">

# Sailaja Kolluru

**UAV Control Researcher · Nonlinear & Optimal Flight Systems · MATLAB, Simulink & Python**

[![GitHub](https://img.shields.io/badge/GitHub-@sailajasyam-181717?style=flat-square&logo=github)](https://github.com/sailajasyam)
[![Roadmap](https://img.shields.io/badge/Project-UAV%20Research%20Roadmap-2ea44f?style=flat-square&logo=github)](https://github.com/users/sailajasyam/projects/1)
[![Email](https://img.shields.io/badge/Email-Contact-EA4335?style=flat-square&logo=gmail&logoColor=white)](mailto:sailajakolluru@gmail.com)

</div>

---

## About

I design and simulate **robust nonlinear flight control, active disturbance rejection, optimal control, and autonomous navigation systems** for quadrotor Unmanned Aerial Vehicles (UAVs) in **MATLAB, Simulink, and Python**.

My work spans the full UAV autonomy stack — from **6-DOF Newton–Euler plant modeling** and **fixed-time disturbance observers (NLESO / FTESO)** to **constrained MPC/LQR**, **3D minimum-snap trajectory planning**, **optical-flow obstacle avoidance**, **fault-tolerant multi-UAV swarms**, and **reinforcement learning**.

---

## Featured Projects

### 1. 6-DOF Quadrotor Control & Disturbance Observer Framework
> `MATLAB` `Simulink` `FTCSMC` `Tanh-NLESO` `FTESO` `ADRC` `RK4`

Modular 6-DOF nonlinear quadrotor flight control and disturbance estimation suite with programmatic Simulink model generation.

- **Full 6-DOF Plant** — Newton–Euler dynamics with $Z\text{–}Y\text{–}X$ rotation and actuator thrust/torque saturation ($T_{\max}, \tau_{\max}$)
- **3 Observer Designs** — Bandwidth Linear ESO, smooth $\phi(e) = e + 0.5\tanh(\gamma e)$ NLESO, and bi-power Fixed-Time ESO
- **4 Flight Controllers** — Cascaded PD, `tanh`-SMC, Fixed-Time Terminal SMC (FTCSMC), and ADRC with $-\hat{d}/m$ feedforward
- **Simulink Builder** — Programmatically generates `quadrotor_control_sim.slx` via `build_simulink_model.m`

[![Repo](https://img.shields.io/badge/GitHub-uav--quadrotor--control-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-quadrotor-control)

---

### 2. Constrained MPC & LQR Optimal Flight Control
> `MATLAB` `LQR` `MPC` `Riccati` `QP` `Wind Gust Benchmark`

Optimal and predictive state-feedback flight control for a 12-state linearized quadrotor under actuator box constraints and external wind gusts.

- **LQR Controller** — Infinite-horizon optimal gain $K$ via CARE or discrete algebraic Riccati iteration fallback
- **Condensed Constrained MPC** — Solves $\min_U \frac{1}{2}U^T H U + f^T U$ subject to $U_{\min} \le U \le U_{\max}$ over horizon $N_p = 15$
- **Gust Rejection Benchmark** — Evaluates position error norm and control effort $\lVert u \rVert_2$ under wind gusts ($3.5\text{s} \le t \le 6.5\text{s}$)

[![Repo](https://img.shields.io/badge/GitHub-uav--mpc--lqr--control-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-mpc-lqr-control)

---

### 3. 3D RRT\* & Minimum-Snap Trajectory Planner
> `MATLAB` `3D RRT*` `Minimum-Snap` `7th-Order Polynomial` `Dynamic Replanning`

Sampling-based 3D obstacle-free path planning paired with $C^3$-smooth minimum-snap trajectory generation and moving-obstacle replanning.

- **3D RRT\*** — Collision-checked sampling with $+0.35\text{m}$ safety margin inflation and neighborhood rewiring
- **Minimum-Snap Polynomials** — Solves 7th-order boundary-value systems per segment for continuous position, velocity, acceleration, and jerk
- **Receding-Horizon Replanning** — Predicts moving-obstacle sweep $p_o + 0.5 T_h v_o$ and triggers local RRT\* replanning

[![Repo](https://img.shields.io/badge/GitHub-uav--trajectory--planner-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-trajectory-planner)

---

### 4. Bio-Inspired 2D & 3D Optical Flow Obstacle Avoidance
> `MATLAB` `Optical Flow` `Time-to-Collision` `Reactive Navigation`

Reactive UAV navigation using synthetic bilateral and 3D vertical/lateral optical flow balancing and time-to-collision ($\text{TTC}$) speed modulation.

- **5-Ray 3D Flow Sensing** — Computes left, right, up, down, and forward range & optical flow $\Phi \propto v\sin(\theta)/d$
- **$\text{TTC}$ Speed Scaling** — Automatically decelerates and steers toward lower-flow corridors when $\text{TTC} < 1.8\text{s}$

[![Repo](https://img.shields.io/badge/GitHub-uav--obstacle--avoidance--optical--flow-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-obstacle-avoidance-optical-flow)

---

### 5. Fault-Tolerant Multi-UAV Swarm Formation
> `MATLAB` `Consensus Control` `APF` `Leader Election` `Multi-Agent`

Decentralized $N$-UAV formation control with Artificial Potential Field (APF) collision avoidance and dynamic leader-loss recovery.

- **Graph Consensus** — Neighbor relative-position/velocity consensus with virtual-leader V-formation tracking
- **APF Collision Avoidance** — Repulsive acceleration activated inside safety radius $d_{\text{safe}} = 1.2\text{m}$
- **Leader-Loss Fault Tolerance** — Detects agent dropout at $t = 6\text{s}$, isolates failed links, re-elects a healthy leader, and shifts formation offsets

[![Repo](https://img.shields.io/badge/GitHub-uav--swarm--formation-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-swarm-formation)

---

### 6. Python 6-DOF Nonlinear Quadrotor Simulator
> `Python` `NumPy` `Matplotlib` `FTCSMC` `Tanh-NLESO` `unittest`

Pure-Python 6-DOF quadrotor dynamics, nonlinear controllers, and extended state observers with automated unit tests.

- **RK4 Nonlinear Plant** — Clean modular `QuadrotorParams`, `quadrotor_dynamics`, and `rk4_step` in `uav_sim/dynamics.py`
- **Controllers & Observers** — `pd_controller`, `smc_controller`, `ftcsmc_controller`, `LinearESO`, and `TanhNLESO`
- **Verified** — `unittest` suite validating closed-loop hover convergence and NLESO disturbance estimation (`2/2` passing)

[![Repo](https://img.shields.io/badge/GitHub-uav--python--sim-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-python-sim)

---

### 7. Reinforcement Learning UAV Hover Control
> `Python` `NumPy` `REINFORCE` `Policy Gradient` `Altitude Control`

Lightweight continuous-action Reinforcement Learning environment and Policy Gradient agent for quadrotor altitude stabilization.

- **Continuous Hover Environment** — `UAVHoverEnv` with quadratic altitude, velocity, and thrust-effort penalty rewards
- **REINFORCE Agent** — Gaussian policy $\pi(a\mid s)=\mathcal{N}(w^T s, \sigma^2)$ with normalized discounted return updates
- **Verified** — Automated `unittest` suite confirming environment stability and statistically significant return improvement (`2/2` passing)

[![Repo](https://img.shields.io/badge/GitHub-uav--rl--hover--control-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-rl-hover-control)

---

### 8. EKF Multi-Sensor Fusion (IMU + GPS + Barometer)
> `Python` `NumPy` `Extended Kalman Filter` `Sensor Fusion` `State Estimation`

6-state Extended Kalman Filter fusing high-rate IMU acceleration with noisy GPS and barometer altitude for 3D UAV state estimation.

- **Predict–Update Pipeline** — Linearized constant-acceleration prediction paired with 10 Hz GPS and 25 Hz barometer updates
- **Verified** — `unittest` suite confirming EKF position RMSE stays well below raw GPS measurement noise

[![Repo](https://img.shields.io/badge/GitHub-uav--ekf--sensor--fusion-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-ekf-sensor-fusion)

---

### 9. Singularity-Free Geometric Tracking Control on SE(3)
> `Python` `NumPy` `SE(3)` `SO(3)` `Geometric Control` `SVD Orthonormalization`

Matrix $SO(3)$ attitude and $\mathbb{R}^3$ position tracking controller avoiding Euler-angle gimbal lock during aggressive 3D maneuvers.

- **Lie Algebra Attitude Error** — Uses $e_R = \frac{1}{2}(R_d^T R - R^T R_d)^\vee$ directly on $SO(3)$
- **Verified** — `unittest` suite validating recovery from $45^\circ$ initial tilt

[![Repo](https://img.shields.io/badge/GitHub-uav--geometric--se3--control-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-geometric-se3-control)

---

### 10. Fault-Tolerant Control & Rotor Allocation (FDIR)
> `MATLAB` `FDIR` `Control Allocation` `Weighted Pseudo-Inverse` `Hexarotor`

Actuator fault detection and reconfigurable control allocation maintaining virtual thrust/moment tracking under partial rotor loss.

- **Health-Weighted Mixer** — Computes $f = W B_w^+ u_{\text{virt}}$ with online adaptive rotor efficiency estimation $\hat{\eta}_i$
- **Rotor Fault Demo** — Compensates $60\%$ thrust loss on Rotor 3 at $t = 4\text{s}$

[![Repo](https://img.shields.io/badge/GitHub-uav--fault--tolerant--control-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-fault-tolerant-control)

---

### 11. Energy-Optimal Precision Landing & Ground Effect
> `MATLAB` `Optimal Trajectory` `Cheeseman-Bennett` `Ground Effect` `Precision Landing`

Minimum-energy descent trajectory generation paired with aerodynamic in-ground-effect (IGE) thrust compensation near touchdown.

- **Optimal Descent Profile** — Solves 3rd-order boundary-value trajectory for smooth zero-velocity touchdown
- **Ground-Effect Compensation** — Models $T_{\text{IGE}}/T_{\text{OGE}} = [1 - (R/4z)^2]^{-1}$ to prevent bounce near ground

[![Repo](https://img.shields.io/badge/GitHub-uav--energy--optimal--landing-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-energy-optimal-landing)

---

### 12. PX4 / MAVLink Offboard Mission Bridge
> `Python` `PX4` `MAVLink` `Offboard Control` `State Machine` `SITL`

PX4-style arming, offboard setpoint streaming, and multi-waypoint mission state machine with a deterministic mock SITL runner.

- **Mission State Machine** — Enforces `DISARMED -> ARMED -> OFFBOARD -> LANDED` transitions with waypoint radius switching
- **Verified** — Automated `unittest` suite validating full multi-waypoint mission completion

[![Repo](https://img.shields.io/badge/GitHub-uav--px4--mavlink--bridge-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-px4-mavlink-bridge)

---

### 13. Unified UAV Disturbance & State Observers Suite (80 Observers)
> `MATLAB` `Python` `Luenberger` `Kalman` `EKF` `UKF` `CKF` `EnKF` `PF` `SMO` `HOSMO` `LESO` `NLESO` `FTESO` `PTESO` `GPIO` `UDE` `H-inf` `RBF-NN` `Wavelet-NN` `ELM`

Unified benchmark suite implementing **80 state and disturbance observers** across linear, stochastic, Kalman/Bayesian, sliding-mode, ESO/FTESO/PTESO, neural/orthogonal-basis, frequency-domain, passivity, and contraction-theory architectures.

- **80 Observer Architectures** — 40 core (`uav_observers/observers.py`) + 40 extended (`uav_observers/advanced_observers.py`) + MATLAB equivalents
- **Verified** — `unittest` suite confirming state and disturbance convergence across all 80 observers (`2/2` passing)

[![Repo](https://img.shields.io/badge/GitHub-uav--disturbance--observers-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-disturbance-observers)

---

### 14. UAV Spatial Wind Field Estimation & Mapping
> `Python` `NumPy` `Wind Triangle` `RBF Kernel` `Gust Mapping`

Online 3D wind vector estimation from the airspeed/ground-speed wind triangle paired with Gaussian-kernel spatial wind field interpolation.

- **Wind Triangle & RBF Map** — Estimates $w = v_g - v_a$ online and predicts spatial wind shear at arbitrary query coordinates
- **Verified** — `unittest` suite validating wind estimation and spatial interpolation accuracy (`1/1` passing)

[![Repo](https://img.shields.io/badge/GitHub-uav--wind--field--estimation-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-wind-field-estimation)

---

### 15. UAV Battery SoC & Energy-Aware Mission Planner
> `Python` `NumPy` `Battery SoC` `Power Model` `RTL Safety`

Aerodynamic hover/cruise power model, Coulomb-counting State-of-Charge (SoC) estimator, and automatic Return-to-Launch (RTL) feasibility planner.

- **Energy-Aware RTL** — Computes remaining energy-to-home plus reserve threshold to trigger safe RTL automatically
- **Verified** — `unittest` suite confirming SoC depletion and RTL safety trigger (`1/1` passing)

[![Repo](https://img.shields.io/badge/GitHub-uav--battery--endurance--planner-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-battery-endurance-planner)

---

### 16. 2-Axis Camera Gimbal Stabilization & Target Tracking
> `MATLAB` `Gimbal Control` `LOS Tracking` `Disturbance Rejection`

2-axis (pitch/yaw) UAV camera gimbal stabilization and moving ground-target Line-of-Sight (LOS) tracking under airframe attitude oscillations.

- **Airframe Rate Cancellation** — Combines proportional LOS tracking with feedforward airframe angular rate rejection

[![Repo](https://img.shields.io/badge/GitHub-uav--gimbal--target--tracking-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-gimbal-target-tracking)

---

### 17. Quadrotor Cable-Suspended Slung Load Control
> `MATLAB` `Slung Load` `Anti-Swing` `Coupled Dynamics`

Coupled quadrotor-plus-pendulum modeling with active payload swing-angle damping during horizontal maneuvers.

[![Repo](https://img.shields.io/badge/GitHub-uav--slung--load--control-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-slung-load-control)

---

### 18. Tilt-Rotor VTOL Transition Control
> `MATLAB` `VTOL` `Tilt-Rotor` `Transition Corridor` `Aerodynamics`

Smooth cosine tilt-angle scheduler ($\alpha \in [0, \pi/2]$) and altitude-hold control across the hover-to-cruise transition corridor.

[![Repo](https://img.shields.io/badge/GitHub-uav--vtol--transition--control-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-vtol-transition-control)

---

### 19. PSO Auto-Tuner for UAV PID Gains
> `MATLAB` `PSO` `ITAE` `Auto-Tuning` `Optimization`

25-particle Particle Swarm Optimization (PSO) automatically tuning quadrotor $(K_p, K_i, K_d)$ gains to minimize ITAE.

[![Repo](https://img.shields.io/badge/GitHub-uav--pid--pso--autotuner-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-pid-pso-autotuner)

---

### 20. UAV Sensor Bias Fault Detection & Isolation (FDI)
> `MATLAB` `Sensor FDI` `EWMA Residual` `Barometer` `IMU`

Observer-based analytical redundancy residual detector isolating barometer and IMU bias faults in real time.

[![Repo](https://img.shields.io/badge/GitHub-uav--sensor--fault--diagnosis-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-sensor-fault-diagnosis)

---

### 21. Control Barrier Function (CBF) Geofence Safety Filter
> `MATLAB` `CBF` `Safety Filter` `Geofence` `Forward Invariance`

Closed-form Control Barrier Function (CBF) projection keeping UAV trajectories strictly inside a 3D geofence and above minimum altitude.

[![Repo](https://img.shields.io/badge/GitHub-uav--geo--fence--safety--filter-181717?style=flat-square&logo=github)](https://github.com/sailajasyam/uav-geo-fence-safety-filter)

---

## Technical Skills

**Flight Control & Estimation**
`PID / PD` `Sliding Mode Control (SMC)` `FTCSMC` `ADRC` `LQR` `MPC` `LESO` `Tanh-NLESO` `FTESO` `LMI Stability`

**Planning, Vision & Swarms**
`3D RRT*` `Minimum-Snap Trajectories` `Dynamic Replanning` `Optical Flow` `Time-to-Collision (TTC)` `Consensus Formation` `APF Avoidance`

**Languages & Simulation**
`MATLAB` `Simulink` `Python` `NumPy` `Matplotlib` `LaTeX`

**Dev Tools**
`Git` `GitHub` `GitHub CLI` `GitHub Projects` `VS Code`

---

## Currently

- Building modular, reproducible **UAV flight control & autonomy** benchmarks in MATLAB and Python
- Exploring **fixed-time disturbance rejection**, **model predictive control**, and **reinforcement learning** for aerial robotics
- Maintaining the [**UAV Research Roadmap**](https://github.com/users/sailajasyam/projects/1)

---

<div align="center">

*India · UAV & Nonlinear Flight Control Research*

</div>
