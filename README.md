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

## Technical Overview (Repositories 1–7)

| # | Repository | Method / Law | Inputs (`in`) | Outputs (`out`) | Stack |
| :-: | :--- | :--- | :--- | :--- | :--- |
| **1** | [**uav-quadrotor-control**](https://github.com/sailajasyam/uav-quadrotor-control) | PD, `tanh`-SMC, FTCSMC, ADRC + LESO / `tanh`-NLESO / FTESO | $x \in \mathbb{R}^{12}$, `ref`, $\hat{d} \in \mathbb{R}^6$ | $u \in \mathbb{R}^4$, $\hat{z}_3$, Simulink `.slx` | `MATLAB` / `Simulink` |
| **2** | [**uav-mpc-lqr-control**](https://github.com/sailajasyam/uav-mpc-lqr-control) | Infinite-horizon LQR & Condensed Constrained MPC ($N_p = 15$) | $x \in \mathbb{R}^{12}$, $(A_d, B_d)$, $[u_{\min}, u_{\max}]$ | $u^* \in \mathbb{R}^4$, $\lVert u \rVert_2$, gust error | `MATLAB` |
| **3** | [**uav-trajectory-planner**](https://github.com/sailajasyam/uav-trajectory-planner) | 3D RRT\* + 7th-Order Min-Snap + Dynamic Replanning | $p_{\text{start}}, p_{\text{goal}}$, moving obstacles | $C^3$-smooth $(p, v, a)$, 3D path | `MATLAB` |
| **4** | [**uav-obstacle-avoidance-optical-flow**](https://github.com/sailajasyam/uav-obstacle-avoidance-optical-flow) | Bilateral & 3D Optical Flow Balance + $\text{TTC}$ | $p, v \in \mathbb{R}^3$, obstacles, $\text{FOV}$ | $\Phi_{\text{lat}}, \Phi_{\text{vert}}, \text{TTC}, v_{\text{cmd}}$ | `MATLAB` |
| **5** | [**uav-swarm-formation**](https://github.com/sailajasyam/uav-swarm-formation) | Consensus Formation + APF + Leader Re-election | $p_i, v_i$, adj $A$, health mask | $a_{\text{cmd}, i} \in \mathbb{R}^3$, `leader_id` | `MATLAB` |
| **6** | [**uav-python-sim**](https://github.com/sailajasyam/uav-python-sim) | 6-DOF RK4 + PD, SMC, FTCSMC + `LinearESO` & `TanhNLESO` | $x \in \mathbb{R}^{12}$, `ref`, $\hat{d}$, $\Delta t$ | $u \in \mathbb{R}^4$, 3D plots, `unittest` | `Python` / `NumPy` |
| **7** | [**uav-rl-hover-control**](https://github.com/sailajasyam/uav-rl-hover-control) | REINFORCE Policy Gradient ($\pi(a\mid s)=\mathcal{N}(w^T s, \sigma^2)$) | $s = [z_{\text{err}}, v_z]^T \in \mathbb{R}^2$ | Thrust action $a \in [-1, 1]$, return $R$ | `Python` / `RL` |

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
