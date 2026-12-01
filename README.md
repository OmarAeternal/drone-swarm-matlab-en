<p align="center">
  <img src="assets/logos/logo_ub.png" alt="Universitas Brawijaya" height="80" />
  &nbsp;&nbsp;&nbsp;&nbsp;
  <img src="assets/logos/logo_matlab.png" alt="MATLAB" height="75" />
  &nbsp;&nbsp;&nbsp;&nbsp;
  <img src="assets/logos/logo_res.png" alt="Robotics and Embedded System Laboratory (RES)" height="85" />
</p>

# Decentralized Drone Swarm Control in MATLAB (Consensus & Formation Control)

![5-Drone Swarm V-Formation Animation](assets/drone_v_formation.gif)

This repository presents a **MATLAB Research Showcase** on **decentralized Drone Swarm coordination** (autonomous quadcopters operating without a central controller). Using *Graph Theory* and the **Laplacian Matrix**, each drone exchanges local state information only with its immediate neighbors to achieve altitude synchronization (*Consensus*) and 2D spatial patterns (*Formation Control*).

All simulations are built with **pure MATLAB** (`ode45`, `interp1`, and standard plotting) with **zero extra toolboxes**, so anyone can run the code out of the box on a base MATLAB installation.

---

## Why Decentralized Control for Drone Swarms?

In a centralized architecture, a single ground-station failure (*single point of failure*) can bring down the entire fleet. In a decentralized swarm:
- Each drone computes its own control input solely from relative state differences with its neighbors over a communication network (*Directed* or *Undirected Graph*).
- The collective behavior of the entire swarm is governed mathematically by the **Laplacian Matrix** $L = D - A$, where $D$ is the *Degree Matrix* and $A$ is the *Adjacency Matrix*.

---

## Repository Structure

```text
drone-swarm-matlab-en/
├── README.md
├── .gitignore
├── assets/                          # Exported high-res figures & animation GIF
│   ├── consensus_1d_comparison.png
│   ├── weak_vs_strong_formation.png
│   ├── drone_v_formation.gif
│   └── drone_v_formation_final.png
├── functions/                       # Reusable control dynamics models
│   ├── consensus_dynamics.m         # xdot = -L * x
│   └── formation_dynamics.m         # xdot = -L * (x - ref)
├── 01_consensus_1d/
│   └── compare_consensus_cases.m    # 1x3 comparison: Disconnected, Connected, & Leader-Follower
└── 02_formation_2d/
    ├── compare_weak_vs_strong.m     # 1x2 comparison: Weak vs. Strong Formation Control (2D)
    └── demo_drone_v_formation.m     # Flagship Demo: 5-Drone V-Formation Animation + Live Error Plot
```

---

## Simulation Modules & Key Results

### 1. 1D Altitude Synchronization (*Consensus Control*)
**Script:** [`01_consensus_1d/compare_consensus_cases.m`](01_consensus_1d/compare_consensus_cases.m)  
**Mathematical Model:** $\dot{x} = -Lx$

Six drones start at different altitudes ($z_0 = [1, 2, 3, 4, 5, 6]^T\text{ m}$) and coordinate across three fundamental communication topologies:

| Topology Case | Graph Characteristics | Convergence Outcome |
| :--- | :--- | :--- |
| **(a) Disconnected Graph** | Split into 2 isolated sub-networks (Drones 1–4 and Drones 5–6) | Fails global consensus; splits into **2.5 m** and **5.5 m** clusters. |
| **(b) Connected Undirected Graph** | All drones linked bidirectionally | Smoothly converges to the initial average altitude (**3.5 m**). |
| **(c) Directed Leader-Follower** | Contains a *Spanning Tree* rooted at Drone 5 (*Leader*) | Entire swarm tracks the *Leader*'s altitude (**5.0 m**). |

![1D Consensus Comparison](assets/consensus_1d_comparison.png)

---

### 2. *Weak* vs. *Strong Formation Control* (2D)
**Script:** [`02_formation_2d/compare_weak_vs_strong.m`](02_formation_2d/compare_weak_vs_strong.m)  
**Mathematical Model:** $e = p - p_{\text{ref}}, \quad \dot{p} = -Le$

Four drones are tasked with assembling a $2\text{ m} \times 2\text{ m}$ square formation at global target coordinates $[8,10] \times [5,7]\text{ m}$:
- **Weak Formation Control (*Undirected Ring*):** No *Leader* anchors the global reference. The exact square geometry is achieved, but the formation shifts toward the average of the initial positions.
- **Strong Formation Control (*Leader-Follower*):** Drone 1 is designated as the *Leader* (`L(1,:) = [1 0 0 0]`) with a directed *Spanning Tree* to Drones 2–4. Both the square geometry and exact global coordinates lock onto the target.

![Weak vs. Strong Formation Control Comparison](assets/weak_vs_strong_formation.png)

---

### 3. Flagship Demo: 5-Drone V-Formation (*Leader-Follower*)
**Script:** [`02_formation_2d/demo_drone_v_formation.m`](02_formation_2d/demo_drone_v_formation.m)

Five drones take off from scattered positions and assemble into an aerodynamic V-formation with **Drone 1 (*Leader*)** at the apex, **Drones 2 & 3** on the inner wings, and **Drones 4 & 5** on the outer wings with lateral wing-to-wing coordination.
- Uses `ode45` for continuous-time integration and `interp1` for smooth, constant-FPS frame interpolation.
- Dual-panel live visualization: 2D airspace with active communication links (left) and real-time *Formation Error* norm $\|e(t)\|_2$ convergence (right).

![5-Drone V-Formation Final Snapshot](assets/drone_v_formation_final.png)

---

## Getting Started

1. **Clone the repository**
   ```bash
   git clone https://github.com/OmarAeternal/drone-swarm-matlab-en.git
   cd drone-swarm-matlab-en
   ```
2. **Open in MATLAB** (R2020a or later, no extra toolboxes required).
3. **Run any script directly** (the `functions/` path is added automatically):
   ```matlab
   run('01_consensus_1d/compare_consensus_cases.m')
   run('02_formation_2d/compare_weak_vs_strong.m')
   run('02_formation_2d/demo_drone_v_formation.m')
   ```
   Each script displays the figure/animation window and automatically exports updated visuals to `assets/`.

---

## Authors & Task Division

**Robotics and Embedded System (RES) Laboratory — Universitas Brawijaya**

| Name | Primary Scope & Contribution | Related Scripts & Functions |
| :--- | :--- | :--- |
| **Syarief Choirul Anwar** | **Consensus Control (1D):** Communication topology design (*Disconnected*, *Connected Undirected*, and *Directed Leader-Follower*), consensus dynamics modeling, and 6-drone altitude convergence analysis. | `01_consensus_1d/compare_consensus_cases.m`, `functions/consensus_dynamics.m` |
| **Keirio Omar Attallah** | **Formation Control (2D):** *Weak* vs. *Strong Formation Control* comparison (4-drone square formation), 5-drone *Leader-Follower* V-formation demo, trajectory animation, and *Formation Error* convergence evaluation. | `02_formation_2d/compare_weak_vs_strong.m`, `02_formation_2d/demo_drone_v_formation.m`, `functions/formation_dynamics.m` |

---

## License

Released for educational, research, and control systems engineering showcase purposes using MATLAB.
