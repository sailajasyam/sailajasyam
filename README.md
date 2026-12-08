<div align="center">

# Hi, I'm Sailaja Kolluru 👋

**UAV & Nonlinear Flight Control Researcher | MATLAB, Simulink & Python**

[![GitHub](https://img.shields.io/badge/GitHub-@sailajasyam-181717?style=flat-square&logo=github)](https://github.com/sailajasyam)
[![Email](https://img.shields.io/badge/Email-sailajakolluru%40gmail.com-EA4335?style=flat-square&logo=gmail&logoColor=white)](mailto:sailajakolluru@gmail.com)
[![Roadmap](https://img.shields.io/badge/Project-UAV%20Research%20Roadmap-2ea44f?style=flat-square&logo=github)](https://github.com/users/sailajasyam/projects/1)

</div>

---

### 🔬 Research Focus & Technical Scope
My repositories implement end-to-end **6-DOF quadrotor modeling, robust nonlinear & optimal flight control, disturbance observer design, 3D trajectory planning, vision-based avoidance, multi-UAV swarm coordination, and reinforcement learning**.

- **Quadrotor State Vector:** $x = [x, y, z, v_x, v_y, v_z, \phi, \theta, \psi, p, q, r]^T \in \mathbb{R}^{12}$
- **Control Input Vector:** $u = [T, \tau_\phi, \tau_\theta, \tau_\psi]^T \in \mathbb{R}^4$ (total thrust & body moments)
- **Disturbance Vector:** $d_{\text{ext}} = [F_x, F_y, F_z, M_x, M_y, M_z]^T \in \mathbb{R}^6$

---

### 📊 Technical Comparison Matrix (Repositories 1–7)

| # | Repository | Core Method / Law | Inputs (`in`) | Outputs (`out`) | Key Technical Feature | Stack |
| :-: | :--- | :--- | :--- | :--- | :--- | :--- |
| **1** | [**uav-quadrotor-control**](https://github.com/sailajasyam/uav-quadrotor-control) | Cascaded PD, `tanh`-SMC, Fixed-Time Terminal SMC (FTCSMC), ADRC + LESO / `tanh`-NLESO / FTESO | $x \in \mathbb{R}^{12}$, $r(t)$, $\hat{d} \in \mathbb{R}^6$ | $u \in \mathbb{R}^4$, $\hat{z}_3$ (disturbance), tracking error plots | Bi-power fixed-time convergence + smooth `tanh` chattering suppression + Simulink `.slx` builder | `MATLAB` / `Simulink` |
| **2** | [**uav-mpc-lqr-control**](https://github.com/sailajasyam/uav-mpc-lqr-control) | Infinite-horizon LQR & Condensed Finite-Horizon Constrained MPC ($N_p = 15$) | $x \in \mathbb{R}^{12}$, $x_{\text{ref}}$, $(A_d, B_d)$, $[u_{\min}, u_{\max}]$ | $u^* \in \mathbb{R}^4$, $\lVert u \rVert_2$, gust error norm | Box-constrained QP via projected gradient + wind gust rejection ($3.5\text{s} \le t \le 6.5\text{s}$) | `MATLAB` |
| **3** | [**uav-trajectory-planner**](https://github.com/sailajasyam/uav-trajectory-planner) | 3D RRT\* + 7th-Order Minimum-Snap Polynomial + Receding-Horizon Replanning | $p_{\text{start}}, p_{\text{goal}} \in \mathbb{R}^3$, moving obstacles $(p_o, v_o, r_o)$ | $C^3$-smooth $(p(t), v(t), a(t))$, 3D path | Rewiring tree search + continuous position/velocity/acceleration/jerk profiles | `MATLAB` |
| **4** | [**uav-obstacle-avoidance-optical-flow**](https://github.com/sailajasyam/uav-obstacle-avoidance-optical-flow) | Bilateral & 3D Optical Flow Balance + Time-to-Collision ($\text{TTC}$) | $p, v \in \mathbb{R}^3$, 3D obstacle field, $\text{FOV}$ | $\Phi_{\text{lat}}, \Phi_{\text{vert}}$, $\text{TTC}_{\text{front}}$, $v_{\text{cmd}}$ | Bio-inspired lateral/vertical flow balancing + $\text{TTC}$ speed scaling | `MATLAB` |
| **5** | [**uav-swarm-formation**](https://github.com/sailajasyam/uav-swarm-formation) | Graph Consensus Formation + Artificial Potential Field (APF) + Leader Re-election | $p_i, v_i$, adjacency $A$, offsets $\delta_i$, health mask | $a_{\text{cmd}, i} \in \mathbb{R}^3$, elected `leader_id` | Decentralized $N$-UAV V-formation + inter-agent repulsion ($d < d_{\text{safe}}$) + fault tolerance | `MATLAB` |
| **6** | [**uav-python-sim**](https://github.com/sailajasyam/uav-python-sim) | 6-DOF RK4 Plant + Cascaded PD, SMC, FTCSMC + `LinearESO` & `TanhNLESO` | $x \in \mathbb{R}^{12}$, ref $(p, v, a)$, $\hat{d}$, $\Delta t$ | $u \in \mathbb{R}^4$, 3D trajectory & error benchmarks | Pure-NumPy modular simulator + automated `unittest` suite | `Python` / `NumPy` |
| **7** | [**uav-rl-hover-control**](https://github.com/sailajasyam/uav-rl-hover-control) | REINFORCE Policy Gradient ($\pi(a \mid s) = \mathcal{N}(w^T s, \sigma^2)$) | $s = [z_{\text{err}}, v_z]^T \in \mathbb{R}^2$ | Thrust action $a \in [-1, 1]$, episode return $R$ | Normalized discounted return updates + automated learning verification tests | `Python` / `RL` |

---

### 🧩 Detailed Technical Architecture (1 to 7)

#### 1. `uav-quadrotor-control` — Robust Nonlinear Control & Disturbance Estimation
- **Plant (`quadrotor_dynamics.m`):** Full 6-DOF Newton–Euler model with $Z\text{–}Y\text{–}X$ rotation matrix $R(\phi,\theta,\psi)$ and actuator saturation ($T_{\max}$, $\tau_{\max}$).
- **Observers (`eso_linear.m`, `nleso_tanh.m`, `fteso_observer.m`):** Estimates lumped disturbance $d = [d_x, d_y, d_z]^T$ via 3rd-order extended state $\hat{z}_3$ using linear gains, smooth $\phi(e) = e + 0.5\tanh(\gamma e)$ feedback, or bi-power fixed-time injection.
- **Controllers (`pid_baseline.m`, `smc_controller.m`, `ftcsmc_controller.m`, `adrc_controller.m`):** Feedforward disturbance cancellation $-\hat{d}/m$ integrated into outer-loop acceleration and inner-loop torque laws.
- **Outputs:** Closed-loop 3D tracking plots (`run_simulation.m`), controller error comparison (`compare_controllers.m`), and generated Simulink model (`build_simulink_model.m`).

#### 2. `uav-mpc-lqr-control` — Optimal & Predictive Flight Control
- **Model (`quadrotor_linear_model.m`):** Hover-linearized $(A, B)$ and Euler-discretized $(A_d, B_d)$ 12-state system.
- **LQR (`lqr_controller.m`):** Computes $u = -K(x - x_{\text{ref}})$ via `lqr` or discrete algebraic Riccati iteration fallback.
- **MPC (`mpc_controller.m`):** Solves $\min_U \frac{1}{2} U^T H U + f^T U$ subject to $U_{\min} \le U \le U_{\max}$ over horizon $N_p = 15$.
- **Outputs:** Step tracking and wind-gust rejection error norm + control effort norm $\lVert u \rVert_2$ (`run_wind_gust_benchmark.m`).

#### 3. `uav-trajectory-planner` — 3D Path & Minimum-Snap Planning
- **3D RRT\* (`rrt_star_3d.m`):** Collision-checked sampling with safety-margin inflation and neighborhood cost rewiring.
- **Minimum-Snap (`min_snap_trajectory.m`):** Solves 8-coefficient 7th-order polynomial boundary-value systems per segment for $C^3$ continuity.
- **Dynamic Replanning (`dynamic_replan_3d.m`):** Predicts moving obstacle sweep $p_o + 0.5 T_h v_o$ and triggers local RRT\* replanning when line-of-sight is blocked.
- **Outputs:** 3D obstacle-free waypoints, smooth trajectories, and dynamic avoidance paths.

#### 4. `uav-obstacle-avoidance-optical-flow` — Bio-Inspired Reactive Navigation
- **2D/3D Flow (`optical_flow_ttc.m`, `optical_flow_3d.m`):** Computes synthetic ray-cast range and lateral/vertical optical flow $\Phi \propto v \sin(\theta)/d$ plus forward $\text{TTC} = d_{\text{front}} / v$.
- **Avoidance (`reactive_avoidance.m`):** Steers away from higher optical flow regions and scales cruise speed down when $\text{TTC} < 1.8\text{s}$.
- **Outputs:** Planar & 3D collision-free trajectories and left/right/vertical optical flow profiles.

#### 5. `uav-swarm-formation` — Multi-UAV Consensus & Fault Tolerance
- **Formation (`formation_controller.m`):** Neighbor relative-position/velocity consensus plus virtual-leader tracking.
- **Collision Avoidance (`apf_avoidance.m`):** Repulsive potential $k_{\text{rep}}(1/d - 1/d_{\text{safe}})/d^2$ activated inside $d_{\text{safe}} = 1.2\text{m}$.
- **Fault Tolerance (`leader_election.m`):** Detects leader dropout, zeros failed communication links, elects lowest healthy ID, and shifts formation offsets.
- **Outputs:** 5-UAV 3D helical V-formation trajectories and live reconfiguration after leader loss at $t = 6\text{s}$.

#### 6. `uav-python-sim` — Pure-Python 6-DOF Control & Observer Suite
- **Modules:** `dynamics.py` (RK4 6-DOF), `controllers.py` (`pd_controller`, `smc_controller`, `ftcsmc_controller`), `observers.py` (`LinearESO`, `TanhNLESO`).
- **Verification:** Automated `unittest` suite (`tests/test_uav_sim.py`) verifying hover convergence and NLESO disturbance estimation accuracy.

#### 7. `uav-rl-hover-control` — Reinforcement Learning Altitude Control
- **Environment (`env.py`):** Continuous thrust-delta control with quadratic altitude, velocity, and effort penalty rewards.
- **Agent (`agent.py`):** REINFORCE policy gradient with advantage normalization.
- **Verification:** `tests/test_uav_rl.py` confirms environment dynamics and statistically significant return improvement over training episodes.

---

### 🛠️ Tools & Stack
![MATLAB](https://img.shields.io/badge/MATLAB-0076A8?style=flat-square&logo=mathworks&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?style=flat-square&logo=python&logoColor=white)
![LaTeX](https://img.shields.io/badge/LaTeX-008080?style=flat-square&logo=latex&logoColor=white)
![Git](https://img.shields.io/badge/Git-F05032?style=flat-square&logo=git&logoColor=white)
