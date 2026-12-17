# Coincidence-Gated 2-Axis MBT Gun-Turret Stabilization Under Flexible Barrel Whip & Main-Gun Recoil Shock

[![Live 3D Simulator](https://img.shields.io/badge/Live%203D%20Simulator-Launch%20WebGL%20App-00d8ff?style=for-the-badge&logo=three.js&logoColor=white)](https://bishesh-aero.github.io/MBT-2Axis-Turret-Stabilization/)
![MATLAB](https://img.shields.io/badge/MATLAB-R2024b%2B-0076A8?style=for-the-badge&logo=mathworks&logoColor=white)
![Simulink](https://img.shields.io/badge/Simulink-Nonlinear%20Plant-orange?style=for-the-badge)
![Control](https://img.shields.io/badge/Control-RDOB%20%2B%20Modal%20Damping-10b981?style=for-the-badge)

A physics-based **MATLAB, Simulink, and Interactive 3D WebGL** engineering framework for **2-axis (Azimuth + Elevation) Main Battle Tank (MBT) gun-turret stabilization** over rough off-road terrain. Unlike idealized rigid-body turret models, this system couples **ISO 8608 off-road hull dynamics**, **Stribeck bearing friction**, **1st-mode cantilever barrel bending (`11.5 Hz`)**, and **main-gun firing recoil impulses (`520 kN`)** into a closed-loop fire-control testbed.

> **Interactive 3D Fire-Control Simulator:** [**Launch Side-by-Side 3D WebGL Comparison (`Without Code` vs. `With RDOB + Whip Damping`)**](https://bishesh-aero.github.io/MBT-2Axis-Turret-Stabilization/)  
> Test live `1,800 m` APFSDS engagements, `2x Double-Tap` recoil stress tests, gunner MIL-dot sights, and an automated **100-Shot Monte Carlo Benchmark** directly in your browser.

---

## 1. Engineering Motivation & Core Differentiators

Conventional turret-control simulations treat the gun barrel as a rigid beam and test only mild road disturbances. In real armoured fire-control systems, three coupled physical effects degrade firing-on-the-move accuracy:

1. **Breech-Gyro vs. Muzzle-Tip Mismatch (`11.5 Hz` Barrel Whip):** The stabilization gyroscope sits inside the armoured gun cradle near the breech—not at the exposed muzzle tip. Over rough terrain or immediately after firing, a `6.6 m` (`120 mm L/55`) barrel flexes in its first cantilever bending mode, oscillating the muzzle Line-of-Fire (LOF) even when the breech gyro reads near zero.
2. **Main-Gun Recoil Shock & Trunnion-Offset Torque:** Firing an APFSDS round imparts a `~520 kN`, `55 ms` recoil pulse offset from the trunnion and turret-ring axes, injecting an abrupt **`18.20 kN·m` elevation kick** and **`9.36 kN·m` azimuth kick** that saturates conventional PID loops.
3. **Ignition-Delay-Aware Coincidence Firing Gate:** Real tank fire-control computers release the firing pulse only when alignment error enters a tight coincidence window (`±0.25 mrad`). Accounting for the **`32 ms` primer-to-muzzle-exit lead delay**, this controller evaluates a **Predictive Coincidence Firing Gate** using estimated muzzle-tip angle and angular rate.

---

## 2. System & Control Architecture

### Hierarchical Simulink Model (`MBT_Turret_Stabilization.slx`)
![Simulink System Architecture](fig5_simulink_architecture.png)

The closed-loop architecture benchmarks **Controller A (Baseline Cascaded Breech-Gyro PID)** against **Controller B (Proposed Load-Side DOB + Active Barrel-Whip Damping)** across identical terrain and recoil disturbances:

* **Load-Side Disturbance Observer (DOB):** Uses motor phase current $`i_a`$ and inertial gyro rate $`\omega_{\text{meas}}`$ through a 2nd-order low-pass $`Q`$-filter (`18 Hz` azimuth, `16 Hz` elevation) to estimate and cancel lumped nonlinear disturbances (Stribeck friction, dynamic CG unbalance, and recoil torque) via voltage feedforward:

```math
\hat{\tau}_{\text{dist}}(s) = s\,Q(s)\,J_{\text{eq}}\,\omega_{\text{meas}}(s) + Q(s)\left(b_{\text{visc}}\,\omega_{\text{meas}}(s) - K_{\text{eff}}\,i_a(s)\right)
```

* **1st-Mode Barrel-Whip State Observer & Active Modal Damping:** Estimates cantilever tip deflection and rate $`[\hat{\theta}_{\text{whip}}, \hat{\dot{\theta}}_{\text{whip}}]^T`$ driven by estimated cradle acceleration, hull heave $`\ddot{z}_{\text{hull}}`$, and recoil force $`F_{\text{recoil}}`$. Low-pass filtered tip deflection compensates quasi-static droop, while modal velocity feedback ($`K_{\text{vel}} \hat{\dot{\theta}}_{\text{whip}}`$) actively damps the `11.5 Hz` bending resonance.
* **Predictive Coincidence Firing Gate:** Projects azimuth and estimated muzzle-tip pointing errors forward by $`t_{\text{lead}} = 32\text{ ms}`$:

```math
e_{\text{pred}}(t) = e_{\text{est}}(t) - t_{\text{lead}}\,\hat{\omega}(t)
```

  A firing permit (`1 = Valid`) triggers only when $`|e_{\text{az,pred}}| \le 0.25\text{ mrad}`$, $`|e_{\text{el,pred}}| \le 0.25\text{ mrad}`$, and angular rates remain within $`\pm 1.50\text{ mrad/s}`$.

---

## 3. Key Vehicle, Drive & Fire-Control Parameters

| Subsystem | Parameter | Value (SI) | Engineering Notes |
| :--- | :--- | :--- | :--- |
| **MBT Hull** | Combat Mass / Track Geometry | `60,000 kg` / `4.60 m × 2.85 m` | 2nd-order heave/pitch/roll suspension (`1.35–1.55 Hz`) |
| **Azimuth Drive** | Reflected Inertia / Gear Ratio | `43,843.2 kg·m²` / `320:1` | Stribeck friction: `650 N·m` stiction, `420 N·m` Coulomb |
| **Elevation Drive** | Reflected Inertia / Gear Ratio | `3,116.4 kg·m²` / `280:1` | Travel stops: `-9°` to `+20°`; `0.042 m` CG offset |
| **Gun Barrel** | Length / 1st Bending Mode | `6.60 m` / `11.5 Hz` ($`\zeta = 0.025`$) | `120 mm L/55` class cantilever whip dynamics |
| **Main-Gun Recoil** | Peak Force / Impulse Duration | `520 kN` / `55 ms` | Generates `18.20 kN·m` (El) & `9.36 kN·m` (Az) kicks |
| **Servo Motors** | Bus Voltage / Current Limits | `270 V` / `95 A` (Az), `55 A` (El) | Full armature $`R_a, L_a`$ & back-EMF electrical dynamics |
| **Coincidence Gate** | Position / Rate / Lead Delay | `±0.25 mrad` / `±1.50 mrad/s` / `32 ms` | Evaluated at `1 kHz` (`dt = 0.001 s`) |

---

## 4. MATLAB/Simulink Results & Benchmark Comparison

### A. Open-Loop `11.5 Hz` Bending Resonance & Unstabilized Baseline
![Open-Loop Resonance and Unstabilized Drift](fig3_open_loop_resonance.png)
* The Bode magnitude plot exposes a **~40 dB resonance spike at `11.5 Hz`** on the muzzle-tip Line-of-Fire relative to the breech gyro, explaining why high-gain breech PID loops excite barrel oscillation.
* With servo drives unpowered (`0 V`) over ISO Class D terrain plus a `4.0 s` recoil impulse, the gun drifts off target with zero usable coincidence firing windows.

### B. Scenario 3 Close-Up: Rough Terrain + `120 mm` Recoil Shock (`t = 4.0 s`)
![Post-Recoil Recovery and Coincidence Gate](fig4_recoil_zoom_shootout.png)
* **Peak Recoil Excursion:** Reduced from `~25 mrad` (Baseline PID) to `~15 mrad` (`~40%` reduction) via immediate DOB torque feedforward.
* **Post-Recoil Damping:** Active modal damping suppresses `11.5 Hz` barrel ringing within `~0.5 s`, reopening valid predictive firing windows rapidly after firing.

### C. Target Acquisition Slew & Severe Double-Tap Engagement (Scenarios 1 & 4)
![Slew Hold and Double-Tap Recoil](fig2_slew_and_doubletap.png)
* **Scenario 1 (`15°` / `262 mrad` Target Slew):** Tight anti-windup clamping suppresses post-slew limit-cycle hunting against `650 N·m` static friction, settling cleanly to `0.00 mrad`.
* **Scenario 4 (ISO Class E Severe Terrain + Double-Tap at `3.5 s` & `9.5 s`):** Suppresses consecutive recoil transients during high-speed (`45 km/h`) cross-country maneuvers.

### D. 4-Scenario Quantitative Shootout Summary
![4-Scenario Benchmark Shootout](fig1_scenario_shootout.png)

| Test Scenario | Terrain & Speed | Baseline PID Muzzle RMS | Proposed DOB+Whip Muzzle RMS | Error Reduction | Coincidence Gate Availability (PID vs. Proposed) |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **S1: Smooth Slew** | ISO Class B, `30 km/h`, `15°` step | `~0.49 mrad` | `~0.40 mrad` | **~18%** | `~16.4%` vs. `~4.7%` *(asymptotic anti-windup glide)* |
| **S2: Rough Hold** | ISO Class D, `40 km/h`, stationary LOS | `~1.75 mrad` | `~1.62 mrad` | **~7%** | `~0.5%` vs. **`~1.1%`** *(~2.2x gain)* |
| **S3: Rough + Recoil** | ISO Class D, `40 km/h`, shot at `4.0 s` | `~3.75 mrad` | `~2.28 mrad` | **~39%** | `~0.8%` vs. **`~1.3%`** *(~1.6x gain)* |
| **S4: Severe + 2x Shot** | ISO Class E, `45 km/h`, shots at `3.5 s, 9.5 s` | `~5.85 mrad` | `~3.95 mrad` | **~32%** | `~0.0%` vs. **`~0.2%`** |

---

## 5. Interactive 3D WebGL Fire-Control Simulator (`index.html`)

To demonstrate the real-world ballistic impact of active stabilization on the move, the repository includes a self-contained **Three.js 3D WebGL Split-Screen Simulator** ([**Launch Live Demo**](https://bishesh-aero.github.io/MBT-2Axis-Turret-Stabilization/)):

* **Side-by-Side Split-Screen Physics (`1000 Hz`):** Compares an unstabilized/baseline-PID prototype (Left) against the full **Reduced-Order Momentum DOB + `11.5 Hz` Active Barrel-Whip Damping + `32 ms` Coincidence Gate** (Right) across `1,800 m` engagements.
* **100-Shot Monte Carlo Benchmark (`Scenario 3: ISO Class D, 40 km/h + 520 kN Recoil`):**

| 100-Shot Benchmark Metric (`2.4 m × 1.6 m` Target at `1,800 m`) | Without Code (Unstabilized) | With RDOB + Whip + Gate | Improvement |
| :--- | :---: | :---: | :---: |
| **Hit Probability** | `0.0%` (`0 / 100`) | **`87.0%` (`87 / 100`)** | **+87.0% Hit Rate** |
| **RMS Muzzle Elevation Error** | `47.03 mrad` | **`4.38 mrad`** | **-90.7% Error** |
| **Mean Radial Miss Distance** | `101.97 m` | **`0.55 m`** | **99.5% Closer** |
| **Peak Post-Recoil Muzzle Error** | `91.96 mrad` | **`20.77 mrad`** | **-77.4% Peak Kick** |

---

## 6. Repository Structure & Quick Start

```text
MBT-2Axis-Turret-Stabilization/
├── init_mbt_turret.m              # Master vehicle, drive, barrel, recoil & scenario parameters (SI)
├── open_loop_analysis.m           # State-space poles, 11.5 Hz Bode resonance & unstabilized baseline
├── controller_design.m            # Cascaded PID vs. DOB + Active Barrel-Whip Damping synthesis
├── build_mbt_simulink.m           # Programmatic Simulink model generator
├── MBT_Turret_Stabilization.slx   # Full nonlinear 2-axis Simulink closed-loop model
├── run_benchmark.m                # Automated 4-scenario Simulink shootout & figure exporter
├── index.html                     # Interactive 3D WebGL split-screen fire-control simulator
├── fig1_scenario_shootout.png     # 4-scenario bar-chart shootout (300 DPI)
├── fig2_slew_and_doubletap.png    # 15-deg slew hold & double-tap recoil performance (300 DPI)
├── fig3_open_loop_resonance.png   # 11.5 Hz barrel-whip Bode spike & open-loop drift (300 DPI)
├── fig4_recoil_zoom_shootout.png  # Post-recoil recovery zoom & coincidence gate (300 DPI)
└── fig5_simulink_architecture.png # Top-level Simulink block diagram (300 DPI)
```

### Running in MATLAB / Simulink
1. Open the repository folder in **MATLAB** (`R2022b` or newer with Simulink & Control System Toolbox).
2. Execute the workflow in sequence:
   ```matlab
   init_mbt_turret        % Load 60-tonne MBT & scenario parameters
   open_loop_analysis     % Inspect 11.5 Hz barrel resonance & open-loop drift
   controller_design      % Tune PID vs. DOB + Whip Damping & run Scenario 3 check
   build_mbt_simulink     % Build and save MBT_Turret_Stabilization.slx
   run_benchmark          % Run all 4 scenarios in Simulink and export plots
   ```