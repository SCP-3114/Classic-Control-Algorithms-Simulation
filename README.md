
# 🎛️ Classic-Control-Algorithms-Simulation
**A pure Python open-source repository for full reproduction, modeling, simulation and visualization of classic and modern control algorithms.**

No MATLAB required, no redundant dependencies. This project focuses on **control theory implementation, closed-loop system modeling, dynamic response simulation and intuitive data visualization**, restoring the core logic and practical effects of mainstream classical and modern control algorithms.

---

## 📌 Project Overview
Control theory is the core foundation of industrial automation, robot motion control, intelligent equipment and system engineering. Most traditional control courses rely on MATLAB/Simulink for simulation, which is not convenient for secondary development, algorithm transplantation and underlying code learning.

This project abandons complex industrial software and **uses pure Python to rebuild the entire control system ecosystem**. It systematically realizes mathematical modeling of controlled objects, design of mainstream controllers, construction of closed-loop negative feedback systems, time-domain and frequency-domain characteristic analysis, and visual curve drawing.

All algorithms are implemented with **clear logic, standard code structure and detailed comments**, which is very suitable for college course practice, control theory learning, algorithm hands-on training and engineering preliminary verification.

---

## ✨ Core Features
- **Pure Python Implementation** — Completely independent of MATLAB/Simulink, cross-platform operation, simple and lightweight deployment.
- **Full Classic Control System Coverage** — Covers all core algorithms of automatic control principle and modern control theory.
- **Closed-loop Simulation & Dynamic Visualization** — Automatic drawing of step response curve, system stability curve and control effect comparison chart.
- **Standard & Highly Portable Code** — Unified code architecture for all algorithms, easy to modify parameters, expand functions and transplant to actual engineering projects.
- **Theory + Code Dual Verification** — Combine theoretical formula derivation with practical code simulation to help understand the essence of control algorithms.
- **Suitable for Learning & Research** — Perfect for undergraduate study, curriculum design, algorithm simulation and academic preliminary exploration.

---

## 📚 Included Control Algorithms & Simulation Modules
### 1. Classical Basic Control Module
- First-order & second-order typical inertial system modeling and open-loop/closed-loop simulation
- System time-domain performance index calculation (overshoot, settling time, steady-state error)
- Frequency domain characteristic analysis and basic system stability verification

### 2. PID Series Core Control
- Basic PID proportional-integral-derivative control algorithm
- Parameter tuning experiment and anti-interference performance simulation
- Comparison of control effects under different PID parameter combinations

### 3. System Correction & Compensation Control
- Lead compensation controller design and simulation
- Lag compensation controller design and simulation
- Lead-lag combined correction system stability optimization experiment

### 4. Modern Control Theory Module
- State-space system modeling and controllability & observability analysis
- Pole placement algorithm and state observer design simulation
- LQR linear quadratic optimal control algorithm implementation and optimal regulation simulation

### 5. Intelligent & Nonlinear Control Expansion
- Sliding Mode Control (SMC) nonlinear robust anti-disturbance control simulation
- Fuzzy Logic Control intelligent rule-based control implementation
- Comparison of control effects of nonlinear systems under different controllers

---

## 🛠️ Tech Stack & Dependencies
- **Core Language**: Python 3.8+
- **Numerical Calculation**: numpy, scipy
- **Data Visualization**: matplotlib
- **Simulation Environment**: Cross-platform, Windows / macOS / Linux all supported

One-click installation of all dependencies:
```bash
pip install numpy scipy matplotlib
```


## 🚀 Quick Start & Run Tutorial
1. **Clone this repository to local**
2. **Install the required running dependencies** with the one-click pip command above
3. **Select the control algorithm module** you need to learn and simulate
4. **Run the corresponding Python script** directly
5. The program will automatically complete system modeling, closed-loop simulation, data calculation and curve drawing
6. View the dynamic response curve and control effect graph to analyze system performance indicators

---

## 📁 Project Architecture
```plain
Classic-Control-Algorithms-Simulation
├── Basic_System_Modeling    # First & second order typical system simulation
├── PID_Control_Simulation  # Full series PID control algorithm implementation
├── Correction_Control      # Lead / Lag / Lead-Lag compensation control
├── State_Space_Control     # Modern control & pole placement & LQR optimal control
├── Nonlinear_Control       # Sliding mode control & fuzzy control simulation
└── README.md               # Project introduction and usage tutorial
```

---

## 🎯 Suitable For
- College students majoring in automation, computer engineering, mechanical engineering and related engineering majors
- Learners who want to get started with control theory and hands-on algorithm simulation
- Developers and researchers who need basic control algorithm verification and engineering pre-simulation
- Github developers who focus on **C&H | Control Algorithm | System Simulation** technology direction

---

## 📄 License
This project is open source under the **MIT License**. You are free to learn, use, modify and expand it for personal study and non-commercial projects. Please indicate the original repository source for secondary distribution.

---
**Star ⭐ Fall for control, code for logic, grow with persistence.**
```
