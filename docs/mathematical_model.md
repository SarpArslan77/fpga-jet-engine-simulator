# Mathematical Model & Fixed-Point Formulation

[← Back to README](../README.md)

The digital twin models the non-linear thermodynamic and mechanical transient dynamics of a single-spool turbojet engine. The system state is defined by three continuous state variables driven by the commanded fuel flow rate:

$$\mathbf{x}(t) = \begin{bmatrix} N(t) \\ P(t) \\ T(t) \end{bmatrix} \in \mathbb{R}^3, \quad u(t) = W_f(t) \in \mathbb{R}$$

* **$N(t)$:** Rotational Spool Speed [%]
* **$P(t)$:** Compressor Outlet Pressure [kPa]
* **$T(t)$:** Exhaust Gas Temperature (EGT) [°C]
* **$W_f(t)$:** Commanded Fuel Flow Rate [kg/h]

---

## 1. Continuous-Time Thermodynamic Differential Equations

The physical state transitions are governed by first-order non-linear differential equations capturing mechanical inertia, fluid volumetric lag, and thermal dissipation:

### A. Rotational Speed Dynamics (Rotor Mechanical Inertia)
Rotor spool acceleration is constrained by turbine inertia $\tau_N$:

$$\tau_N \frac{dN(t)}{dt} + N(t) = N_{\text{target}}(t) = K_N \cdot W_f(t)$$

$$\frac{dN(t)}{dt} = \frac{1}{\tau_N} \left( K_N \cdot W_f(t) - N(t) \right)$$

### B. Compressor Pressure Dynamics (Pneumatic Volume Lag)
According to Euler's Turbomachinery Equation, pressure buildup depends non-linearly on the square of rotational spool speed:

$$\tau_P \frac{dP(t)}{dt} + P(t) = P_{\text{target}}(t) = P_{\text{amb}} + K_P \cdot N(t)^2$$

$$\frac{dP(t)}{dt} = \frac{1}{\tau_P} \left( P_{\text{target}}(t) - P(t) \right)$$

### C. Exhaust Gas Temperature Dynamics (Brayton-Cycle Linearization)
Exhaust temperature rises proportionally to fuel combustion and cools via compressor mass-airflow. Because a gas turbine only sustains continuous operation above its self-sustaining idle speed ($\approx 40,000\text{ RPM}$), a zero-intercept model anchored at ambient air ($T_{\text{amb}} = 15^\circ\text{C}$) introduces an unphysical geometric tilt across the active flight envelope. 

By applying a **first-order Taylor series linearization** around the active combustion envelope, an FSM-gated combustion flameholding baseline ($T_{\text{comb-base}}$) is incorporated:

$$\tau_T \frac{dT(t)}{dt} + T(t) = T_{\text{target}}(t) = T_{\text{amb}} + T_{\text{comb-base}} + K_{\text{heat}} \cdot W_f(t) - K_{\text{cool}} \cdot N(t)$$

$$\frac{dT(t)}{dt} = \frac{1}{\tau_T} \left( T_{\text{target}}(t) - T(t) \right)$$

*(Note: $T_{\text{comb-base}}$ is active only in `STATE_RUNNING` and is zeroed during `IDLE`, `EMERGENCY`, and `SHUTDOWN` so the engine cools back to $T_{\text{amb}}$.)*

---

## 2. Division-Free Discrete Fixed-Point Transformation ($Q16.16$)

To eliminate multi-cycle latency hardware dividers on FPGA fabric, the differential equations are discretized using **first-order forward Euler accumulation** at a fixed time step $\Delta t = 1\text{ ms}$. Because $\Delta t \ll \min(\tau_N, \tau_P, \tau_T) = 150\text{ ms}$, the forward Euler solver remains strictly within its numerical stability region.

The continuous time factors $(\Delta t / \tau)$ are pre-computed and quantized into 16-bit fractional integration constants:

$$C = \text{round}\left( \frac{\Delta t}{\tau} \cdot 2^{16} \right)$$

The division-free discrete state derivatives evaluated at time step $k$ are:

$$dN[k] = \left( C_N \cdot \left( N_{\text{target}}[k] - N[k] \right) \right) \gg 16 \quad \text{with } C_N = \left\lfloor \frac{0.001}{1.5} \cdot 65536 \right\rceil = 44\text{ LSBs}$$

$$dP[k] = \left( C_P \cdot \left( P_{\text{target}}[k] - P[k] \right) \right) \gg 16 \quad \text{with } C_P = \left\lfloor \frac{0.001}{0.15} \cdot 65536 \right\rceil = 437\text{ LSBs}$$

$$dT[k] = \left( C_T \cdot \left( T_{\text{target}}[k] - T[k] \right) \right) \gg 16 \quad \text{with } C_T = \left\lfloor \frac{0.001}{0.8} \cdot 65536 \right\rceil = 82\text{ LSBs}$$

### Dynamic Range & $Q16.16$ Wordlength Justification
* **Word Length:** 32-bit signed two's-complement (`16` integer bits including sign, `16` fractional bits).
* **Representable Range:** $[-32,768.0, \; +32,767.99998]$ with a resolution of $2^{-16} \approx 1.526 \times 10^{-5}$.
* **Intermediate Products:** Multiplying two $Q16.16$ operands yields a 64-bit $Q32.32$ intermediate result, which is arithmetically right-shifted by 16 bits (`>>> 16`) to realign the binary radix point.
* **Headroom:** Maximum physical magnitudes ($N \le 110\%$, $P \le 300\text{ kPa}$, $T \le 1,100^\circ\text{C}$, $N^2 \le 12,100$) remain well within the $+32,767$ integer ceiling.

---

## 3. Physical Clamping & Safety Trip Thresholds

Hardware saturation logic bounds accumulated state values to prevent arithmetic two's-complement overflow and maintain true physical bounds:

* **Non-Negative Rotational Speed:**
  $$N[k+1] = \max(0, N[k] + dN[k])$$

* **Atmospheric Pressure Lower Bound:**
  $$P[k+1] = \max(P_{\text{amb}}, P[k] + dP[k])$$

* **Ambient Temperature Lower Bound:**
  $$T[k+1] = \max(T_{\text{amb}}, T[k] + dT[k])$$

* **Emergency Cutoff Trip Condition:**
  $$\text{Safety Trip} = (N[k] > 110\text{%}) \;\lor\; (T[k] > 600^\circ\text{C})$$

---

## 4. Physical Parameter Reference Matrix

| Parameter / Coefficient | Symbol | Continuous Value | Engineering Unit | Quantized $Q16.16$ Representation |
| :--- | :---: | :---: | :---: | :---: |
| **Simulation Discrete Time-Step** | $\Delta t$ | $0.001$ | s | - |
| **Ambient Air Pressure** | $P_{\text{amb}}$ | $101.3$ | kPa | `6,638,797` LSBs |
| **Ambient Air Temperature** | $T_{\text{amb}}$ | $15.0$ | °C | `983,040` LSBs |
| **Combustion Base Temperature** | $T_{\text{comb-base}}$ | $295.563$ | °C | `19,369,951` LSBs |
| **Spool Mechanical Inertia** | $\tau_N$ | $1.5$ | s | $C_N = 44$ LSBs |
| **Compressor Volume Lag** | $\tau_P$ | $0.15$ | s | $C_P = 437$ LSBs |
| **Thermal Mass Lag** | $\tau_T$ | $0.8$ | s | $C_T = 82$ LSBs |
| **Speed Gain Coefficient** | $K_N$ | $1.0$ | % / (kg/h) | `65,536` LSBs |
| **Pressure Gain Coefficient** | $K_P$ | $0.0171$ | kPa / %² | `1,119` LSBs |
| **Combustion Heat Gain** | $K_{\text{heat}}$ | $3.4645$ | °C / (kg/h) | `227,052` LSBs |
| **Mass-Airflow Cooling Gain** | $K_{\text{cool}}$ | $1.3858$ | °C / % | `90,821` LSBs |
| **Maximum Safe Spool Speed** | $N_{\text{max}}$ | $110.0$ | % | `7,208,960` LSBs |
| **Maximum Safe EGT Temperature** | $T_{\text{max}}$ | $600.0$ | °C | `39,321,600` LSBs |