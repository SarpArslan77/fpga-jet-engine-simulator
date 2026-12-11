# Memory-Mapped Register Map (AXI4-Lite CSR)

[← Back to README](../README.md)

The simulator exposes a standard 32-bit **AXI4-Lite Slave** interface (`rtl/axi4_lite.v`) for real-time telemetry readout, actuator fuel command writes, supervisory FSM control, and hardware fault injection.

---

## 1. Control & Status Register (CSR) Address Map

| Offset | Register Name | Access | Reset Value | Description / Bit Assignment |
| :---: | :--- | :---: | :---: | :--- |
| **`0x00`** | `ADDR_CONTROL` | R/W | `0x0000_0000` | **Bit 0:** `start_engine` (1 = Command ignition)<br>**Bit 1:** `restart_engine` (1 = Reset from `SHUTDOWN` to `IDLE`)<br>**Bits [31:2]:** Reserved |
| **`0x04`** | `ADDR_STATUS` | RO | `0x0000_0000` | **Bit 0:** `is_engine_broken` (1 = Emergency trip latched)<br>**Bits [31:1]:** Zero-padded (`0`) |
| **`0x08`** | `ADDR_FUEL_FLOW_COMMAND` | R/W | `0x0000_0000` | Commanded fuel flow rate ($W_f$) in signed $Q16.16$ [kg/h] |
| **`0x0C`** | `ADDR_SPEED` | RO | `0x0000_0000` | Current rotational speed ($N$) in signed $Q16.16$ [%] |
| **`0x10`** | `ADDR_PRESSURE` | RO | `0x0654_CDCD` | Current compressor pressure ($P$) in signed $Q16.16$ [kPa] ($P_{\text{amb}} = 101.3\text{ kPa}$) |
| **`0x14`** | `ADDR_TEMPERATURE` | RO | `0x000F_0000` | Current exhaust gas temperature ($T$) in signed $Q16.16$ [°C] ($T_{\text{amb}} = 15.0^\circ\text{C}$) |
| **`0x18`** | `ADDR_FAULT_INJECTION` | R/W | `0x0000_0000` | **Bit 0:** `fault_compressor_stall` ($K_{\text{cool}} \rightarrow 0$)<br>**Bit 1:** `fault_sensor_corruption` (Telemetry $\rightarrow$ `0xDEAD_BEEF`)<br>**Bits [31:2]:** Reserved |

---

## 2. Bus Protocol & Access Policies

* **Data & Address Width:** 32-bit data bus, 8-bit decoded local byte-offset (`s_axi_awaddr[7:0]` / `s_axi_araddr[7:0]`), 4-byte aligned.
* **Byte-Enable Qualifiers (`s_axi_wstrb[3:0]`):** All R/W registers (`ADDR_CONTROL`, `ADDR_FUEL_FLOW_COMMAND`, `ADDR_FAULT_INJECTION`) support granular byte-lane write masking.
* **Handshake Protocol:** Standard two-way `VALID`/`READY` handshakes on `AW`, `W`, `B`, `AR`, and `R` channels clocked on `s_axi_aclk` with synchronous active-low reset (`s_axi_aresetn`).
* **Bus Response Codes (`bresp` / `rresp`):**
  * **`2'b00` (`OKAY`):** Returned on valid read/write transactions to mapped registers.
  * **`2'b10` (`SLVERR`):** Returned when attempting to write to a read-only/unmapped address, or reading from an unmapped address (returns `0xDEAD_BEEF` on `s_axi_rdata`).

---

## 3. Hardware Fault-Injection Mechanisms

Writing to `ADDR_FAULT_INJECTION` (`0x18`) allows an external ECU or testbench to inject deterministic physical and electrical faults:

1. **Compressor Stall (`Bit 0 = 1`):**  
   Zeroes out the mass-airflow cooling gain ($K_{\text{cool}} \rightarrow 0$) inside `aircraft_engine_simulator_top.v`. Under high fuel flow, this forces rapid thermal runaway until $EGT > 600^\circ\text{C}$, validating the supervisory FSM emergency trip.
2. **Sensor Corruption (`Bit 1 = 1`):**  
   Multiplexes `0xDEAD_BEEF` onto the `ADDR_SPEED`, `ADDR_PRESSURE`, and `ADDR_TEMPERATURE` readback paths in `axi4_lite.v` without altering internal physics, testing ECU fault-detection and plausibility checks.