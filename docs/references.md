# References & Literature

[← Back to README](../README.md)

The mathematical modeling, calibration constants, and empirical benchmark datasets implemented in this digital twin are grounded in experimental SR-30 micro-turbojet literature:

---

## 1. Dynamic Transfer Function & Time Constants
**M. P. Torres, G. Sosa, L. A. Amezquita-Brooks, E. Liceaga-Castro, and P. del C. Zambrano-Robledo**,  
*"Identification of the Fuel-Thrust Dynamics of a Gas Turbo Engine,"*  
in *52nd IEEE Conference on Decision and Control (CDC)*, Florence, Italy, Dec. 2013, pp. 4535–4540.

* **Relevance to Digital Twin:** Provides the dynamic transfer function identification, physical engine limits at 87,000 RPM, and empirical justification for the dominant rotor mechanical inertia time constant ($\tau_N \approx 0.75\text{--}1.5\text{ s}$).

---

## 2. Empirical Steady-State Calibration Dataset
**S. Bhartu**,  
*"MAS4 – Gas Turbine,"*  
Laboratory Report, School of Mechanical, Industrial & Aeronautical Engineering, University of the Witwatersrand, Johannesburg, Oct. 2017.

* **Relevance to Digital Twin:** Provides the empirical calibration dataset (`data/sr30_benchmark.csv`) consisting of 15 steady-state operating points across 40,000 to 80,000 RPM, recording fuel mass flow, compressor exit pressure ratio (up to 2.82), and exhaust gas temperature ($428^\circ\text{C}\text{--}531^\circ\text{C}$).

---

## 3. Airworthiness Regulations & Engine Operating Limitations

### A. Turbine Operational Limits & OEM Specifications
1. **Turbine Technologies, Ltd.**,  
   *"SR-30 Turbojet Engine System Operator's & Maintenance Manual,"*  
   Chetek, WI, USA, 2012.  
   * **Relevance:** Establishes the official manufacturer operational envelope: Maximum Design Speed of $87,000\text{ RPM}$ ($100\%$ rating) and the Maximum Exhaust Gas Temperature (EGT) redline limit of $720^\circ\text{C}$ ($1,328^\circ\text{F}$).

2. **C. Jensen, H. Lebreton, S. Nielsen, and K. Rasmussen**,  
   *"Modeling and Validation of the SR-30 Turbojet Engine,"*  
   Department of Thermal Energy Technology, Aalborg University, Technical Report, Aalborg, Denmark, Jan. 2012.  
   * **Relevance:** Table 2.1 (*"Specifications on the SR-30 turbojet engine delivered by Turbine Technologies"*) documents the $720^\circ\text{C}$ maximum EGT limit and steady-state pressure ratio ($3.4:1$) under design operation.

3. **T. Witkowski, S. White, C. Ortiz Dueñas, P. Strykowski, and T. Simon**,  
   *"Characterizing the Performance of the SR-30 Turbojet Engine,"*  
   Department of Mechanical Engineering, University of Minnesota, Technical Report, Minneapolis, MN, 2003.  
   * **Relevance:** Confirms gas-path operational temperature profiles, recording turbine exit ($T_{t4}$) and exhaust nozzle exit ($T_{t5}$) states ranging from $700\text{ K}\text{ to }900\text{ K}$ ($\approx 427^\circ\text{C}\text{ to }627^\circ\text{C}$).

### B. Airworthiness Certification Standards (Overspeed Protection)
4. **European Union Aviation Safety Agency (EASA)**,  
   *"Certification Specifications for Engines (CS-E),"*  
   * **CS-E 50 (Engine Control System):** Mandates an independent electronic overspeed protection unit capable of shutting off fuel.  
   * **CS-E 840 (Rotor Integrity):** Establishes the structural rotor burst containment test threshold ($120\%$ of maximum permissible rotor speed).

5. **Federal Aviation Administration (FAA)**,  
   *"Title 14, Code of Federal Regulations (CFR) Part 33: Airworthiness Standards – Aircraft Engines,"*  
   * **14 CFR § 33.28:** Electronic engine control systems and fail-safe overspeed shutoff requirements.  
   * **14 CFR § 33.27:** Turbine rotor overspeed burst containment margins.
