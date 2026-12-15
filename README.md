# Closed-Loop Needle Valve Flow Controller

An embedded closed-loop volumetric flow control system implemented in C++ for **Arduino (ATmega328P)**. Designed for experimental hydraulic test benches, the firmware regulates liquid flow rate through a continuous-rotation servo-actuated needle valve using interrupt-driven turbine flow sensing, dead-band proportional pulse control, step-response auto-tuning, and actuator anti-saturation protection.

---

## Control Engineering Architecture

### 1. Integrating Actuator & Proportional Pulse Modulation
Unlike standard positional servos, a continuous-rotation servo acts physically as an **integrator** ($\Delta \theta \propto \int \omega \, dt$), where valve stem displacement is proportional to the duration of the drive pulse. The controller computes the instantaneous flow error and maps it into a bounded directional actuation pulse:

$$e(k) = Q_{\text{sp}} - Q(k)$$

$$t_{\text{pulse}}(k) = \min\Big(\big\vert{}K_c \cdot e(k)\big\vert{} \times 1000,\; 1500\text{ ms}\Big)$$

* **Dead-Band Hysteresis (`±0.02 L/min`):** Suppresses limit-cycle oscillations (*hunting*) and unnecessary mechanical wear around the steady-state operating point.
* **Setpoint Clamping:** Restricts user commands to the calibrated linear operating envelope of the bench ($0.05\text{ to }1.10\text{ L/min}$).

### 2. Step-Response System Identification (`Auto-Tuning`)
Sending **`C`** over the serial interface triggers an automated open-loop step test to adapt the controller gain $K_c$ to changes in supply pressure or fluid viscosity:
1. Measures baseline steady-state flow $Q_{\text{initial}}$.
2. Applies a fixed $\Delta u = 1.0\text{ s}$ step pulse to the valve actuator and waits $2.0\text{ s}$ for hydraulic settling.
3. Measures $Q_{\text{final}}$, estimates the static process gain $K = \frac{\vert{}\Delta Q\vert{}}{\Delta u}$, and updates the controller gain via inverse-gain tuning ($K_c = \frac{1}{K}$).

### 3. Anti-Saturation & Mechanical Safety Interlock
If the control error remains outside the dead band while the measured flow changes by less than $0.01\text{ L/min}$ for **3 consecutive cycles** (`MAX_SAT_CYCLES = 3`), the firmware assumes the needle valve has reached a mechanical end-stop or the supply line is starved. It automatically halts motor actuation (`controlActive = false`) to prevent stall-current overheating and mechanical binding until a new valid setpoint or **`R`** (Resume) is received.

---

## Hardware Setup & Pinout (ATmega328P)

| Component | Arduino Pin | Mode / Peripheral | Notes |
| :--- | :---: | :---: | :--- |
| **Hall-Effect Flow Sensor** | `D2` | `INPUT_PULLUP` (`INT0`) | Falling-edge pulse counter ($Q = \frac{f + 4}{360}\text{ L/min}$) |
| **Continuous-Rotation Servo** | `D9` | `PWM` (`Servo.h`) | `0` = Open, `90` = Neutral/Stop, `180` = Close |
| **Telemetry & CLI Interface** | `D0 / D1` | `UART` (`9600 bps`) | Real-time status stream and interactive commands |

---

## Serial Interface & Commands (9600 bps, NL)

| Command | Action |
| :---: | :--- |
| **`0.05` – `1.10`** | Updates the target flow setpoint $Q_{\text{sp}}$ in `L/min` (values outside bounds are clamped) |
| **`C`** | Runs the step-response identification routine and updates $K_c$ automatically |
| **`R`** | Clears a saturation lockout and resumes closed-loop control |

### Sample Telemetry Output
```text
SP: 0.80 | Flow: 0.642 L/min | Error: 0.158 | Kc: 2.00 | Actuator Pulse (ms): +316
SP: 0.80 | Flow: 0.789 L/min | Error: 0.011 | Kc: 2.00 | Actuator Pulse (ms): Steady
```

---

## Context & Acknowledgments

Developed during undergraduate research activities at **GIMSCOP** (Group of Modeling, Simulation, Control and Optimization of Processes) at the **Federal University of Rio Grande do Sul (UFRGS)**.
