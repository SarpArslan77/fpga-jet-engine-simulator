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