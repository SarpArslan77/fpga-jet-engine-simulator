//* soc/soc_top.v

//* ======= Included Scripts =======
`include "soc_top_module_params.vh"

`timescale 1 ns / 1 ps

//* ======= System-on-Chip (SOC) Architecture Top Module =======
module soc_top #(
    // ------- Parameters. -------
    // -> Data Representation.
    parameter [31:0] INT_BIT_WIDTH = `INT_BIT_WIDTH,
    parameter [31:0] FRACTIONAL_BIT_WIDTH = `FRACTIONAL_BIT_WIDTH,

    // -> Memory.
    parameter [31:0] MEM_SIZE_BYTES = `MEM_SIZE_BYTES,
    parameter MEM_INIT_HEX_FILE = `MEM_INIT_HEX_FILE,

    // -> Engine.
    // Frequencies.
    parameter [31:0] SYSTEM_CLK_FREQ = `SYSTEM_CLK_FREQ, // [Hz].
    parameter [31:0] TARGET_CLK_FREQ = `TARGET_CLK_FREQ,

    // Ambient Conditions.
    parameter signed [31:0] AMBIENT_PRESSURE = `AMBIENT_PRESSURE, // [kPa].
    parameter signed [31:0] AMBIENT_TEMPERATURE = `AMBIENT_TEMPERATURE, // [*C].

    // Gains.
    parameter signed [31:0] SPEED_GAIN_COEFF = `SPEED_GAIN_COEFF,
    parameter signed [31:0] COMPRESSOR_PRESSURE_GAIN = `COMPRESSOR_PRESSURE_GAIN,
    parameter signed [31:0] COMBUSTION_HEAT_GAIN = `COMBUSTION_HEAT_GAIN,
    parameter signed [31:0] MASS_OVERFLOW_COOLING_GAIN = `MASS_OVERFLOW_COOLING_GAIN,
    parameter signed [31:0] COMBUSTION_BASE_TEMPERATURE = `COMBUSTION_BASE_TEMPERATURE,

    // Time Constants (Inertia).
    parameter signed [31:0] PRE_CALCULATED_ROTOR_INERTIAL_TIME_CONST = `PRE_CALCULATED_ROTOR_INERTIAL_TIME_CONST, // [s].
    parameter signed [31:0] PRE_CALCULATED_PRESSURE_VOLUME_TIME_CONST = `PRE_CALCULATED_PRESSURE_VOLUME_TIME_CONST, // [s].
    parameter signed [31:0] PRE_CALCULATED_THERMAL_TIME_CONST = `PRE_CALCULATED_THERMAL_TIME_CONST, // [s].

    // Engine Limits.
    parameter signed [31:0] MAX_ROTATIONAL_SPEED = `MAX_ROTATIONAL_SPEED, // [%].
    parameter signed [31:0] MAX_EXHAUST_GAS_TEMPERATURE = `MAX_EXHAUST_GAS_TEMPERATURE // [*C].
)(
    // ------- Inputs. -------
    input wire s_axi_aclk, s_axi_aresetn,

    // ------- Outputs. -------
    //? IF firmware (CPU) executes an error, it goes high.
    output wire trap,

    // -> Engine.
    output wire [(INT_BIT_WIDTH + FRACTIONAL_BIT_WIDTH)-1:0] current_fuel_flow,
    output wire [(INT_BIT_WIDTH + FRACTIONAL_BIT_WIDTH)-1:0] current_speed,
    output wire [(INT_BIT_WIDTH + FRACTIONAL_BIT_WIDTH)-1:0] current_pressure,
    output wire [(INT_BIT_WIDTH + FRACTIONAL_BIT_WIDTH)-1:0] current_temperature,
    output wire fault_compressor_stall,
    output wire fault_sensor_corruption,
    output wire is_engine_broken
);
    // ------- Localparameters. -------
    localparam [31:0] TOTAL_BIT_WIDTH = INT_BIT_WIDTH + FRACTIONAL_BIT_WIDTH;

    // ------- Wires. -------
    // -> CPU <-> Interconnect.
    wire [TOTAL_BIT_WIDTH-1:0] cpu_axi_awaddr;
    wire [2:0] cpu_axi_awprot;
    wire cpu_axi_awvalid;
    wire [TOTAL_BIT_WIDTH-1:0] cpu_axi_wdata;
    wire [3:0] cpu_axi_wstrb;
    wire cpu_axi_wvalid;
    wire cpu_axi_bready;
    wire [TOTAL_BIT_WIDTH-1:0] cpu_axi_araddr;
    wire [2:0] cpu_axi_arprot;
    wire cpu_axi_arvalid;
    wire cpu_axi_rready;
    wire cpu_axi_awready;
    wire cpu_axi_wready;
    wire cpu_axi_bvalid;
    wire cpu_axi_arready;
    wire cpu_axi_rvalid;
    wire [TOTAL_BIT_WIDTH-1:0] cpu_axi_rdata;

    // -> CPU -> Slaves (Common).
    wire [TOTAL_BIT_WIDTH-1:0] m_axi_awaddr;
    wire [2:0] m_axi_awprot;
    wire [TOTAL_BIT_WIDTH-1:0] m_axi_wdata;
    wire [3:0] m_axi_wstrb;
    wire [TOTAL_BIT_WIDTH-1:0] m_axi_araddr;
    wire [2:0] m_axi_arprot;

    // -> CPU -> Slave 0 (Memory).
    wire m0_axi_awvalid;
    wire m0_axi_wvalid;
    wire m0_axi_bready;
    wire m0_axi_arvalid;
    wire m0_axi_rready;
    wire m0_axi_awready;
    wire m0_axi_wready;
    wire [1:0] m0_axi_bresp;
    wire m0_axi_bvalid;
    wire m0_axi_arready;
    wire m0_axi_rvalid;
    wire [TOTAL_BIT_WIDTH-1:0] m0_axi_rdata;
    wire [1:0] m0_axi_rresp;

    // -> CPU -> Slave 1 (Engine).
    wire m1_axi_awvalid;
    wire m1_axi_wvalid;
    wire m1_axi_bready;
    wire m1_axi_arvalid;
    wire m1_axi_rready;
    wire m1_axi_awready;
    wire m1_axi_wready;
    wire [1:0] m1_axi_bresp;
    wire m1_axi_bvalid;
    wire m1_axi_arready;
    wire m1_axi_rvalid;
    wire [TOTAL_BIT_WIDTH-1:0] m1_axi_rdata;
    wire [1:0] m1_axi_rresp;

    wire irq;

    // ------- Modules. -------
    // -> AXI4-Lite Interconnect.
    axi4_lite_interconnect #(
        // Parameter.
        .TOTAL_BIT_WIDTH(TOTAL_BIT_WIDTH)
    ) inst_axi4_lite_interconnect (
        // Inputs.
        .s_axi_aclk(s_axi_aclk), .s_axi_aresetn(s_axi_aresetn),

        // ~> CPU.
        .s_axi_awaddr(cpu_axi_awaddr),
        .s_axi_awprot(cpu_axi_awprot),
        .s_axi_awvalid(cpu_axi_awvalid),
        .s_axi_wdata(cpu_axi_wdata),
        .s_axi_wstrb(cpu_axi_wstrb),
        .s_axi_wvalid(cpu_axi_wvalid),
        .s_axi_bready(cpu_axi_bready),
        .s_axi_araddr(cpu_axi_araddr),
        .s_axi_arprot(cpu_axi_arprot),
        .s_axi_arvalid(cpu_axi_arvalid),
        .s_axi_rready(cpu_axi_rready),

        // ~> Slave 0 (Memory).
        .m0_axi_awready(m0_axi_awready),
        .m0_axi_wready(m0_axi_wready),
        .m0_axi_bresp(m0_axi_bresp),
        .m0_axi_bvalid(m0_axi_bvalid),
        .m0_axi_arready(m0_axi_arready),
        .m0_axi_rvalid(m0_axi_rvalid),
        .m0_axi_rdata(m0_axi_rdata),
        .m0_axi_rresp(m0_axi_rresp),

        // ~> Slave 1 (Jet Engine).
        .m1_axi_awready(m1_axi_awready),
        .m1_axi_wready(m1_axi_wready),
        .m1_axi_bresp(m1_axi_bresp),
        .m1_axi_bvalid(m1_axi_bvalid),
        .m1_axi_arready(m1_axi_arready),
        .m1_axi_rvalid(m1_axi_rvalid),
        .m1_axi_rdata(m1_axi_rdata),
        .m1_axi_rresp(m1_axi_rresp),

        // Outputs.
        // ~> CPU.
        .s_axi_awready(cpu_axi_awready),
        .s_axi_wready(cpu_axi_wready),
        .s_axi_bresp(),
        .s_axi_bvalid(cpu_axi_bvalid),
        .s_axi_arready(cpu_axi_arready),
        .s_axi_rvalid(cpu_axi_rvalid),
        .s_axi_rdata(cpu_axi_rdata),
        .s_axi_rresp(),

        // ~> Slaves (Common).
        .m_axi_awaddr(m_axi_awaddr),
        .m_axi_awprot(m_axi_awprot),
        .m_axi_wdata(m_axi_wdata),
        .m_axi_wstrb(m_axi_wstrb),
        .m_axi_araddr(m_axi_araddr),
        .m_axi_arprot(m_axi_arprot),

        // ~> Slave 0 (Memory).
        .m0_axi_awvalid(m0_axi_awvalid),
        .m0_axi_wvalid(m0_axi_wvalid),
        .m0_axi_bready(m0_axi_bready),
        .m0_axi_arvalid(m0_axi_arvalid),
        .m0_axi_rready(m0_axi_rready),

        // ~> Slave 1 (Jet Engine).
        .m1_axi_awvalid(m1_axi_awvalid),
        .m1_axi_wvalid(m1_axi_wvalid),
        .m1_axi_bready(m1_axi_bready),
        .m1_axi_arvalid(m1_axi_arvalid),
        .m1_axi_rready(m1_axi_rready)
    );

    //? ENABLE_COUNTERS: Allows C code to read cycle counters (rdcycle).
    //? ENABLE_COUNTERS64: 64-bit cycle timers.
    //? BARREL_SHIFTER: Enables fast multi-bit shifts in hardware.
    //? ENABLE_MUL / ENABLE_FAST_MUL: Enables hardware multiplication (RV32M).
    //? STACKADDR: Tells the CPU that stacks starts at this address
    //? PROGADDR_RESET: Boots instructions starting at this address.
    // -> CPU (PicoRV32).
    picorv32_axi #(
        .ENABLE_COUNTERS(1),
        .ENABLE_COUNTERS64(1),
        .BARREL_SHIFTER(1),
        .ENABLE_MUL(1),
        .ENABLE_FAST_MUL(1),
        .STACKADDR(32'h0000_3FFC),
        .PROGADDR_RESET(32'h0000_0000)
    ) inst_picorv32_axi (
        // Inputs.
        .clk(s_axi_aclk), .resetn(s_axi_aresetn),

        // ~> AXI4-Lite.
        .mem_axi_awready(cpu_axi_awready),
        .mem_axi_wready(cpu_axi_wready),
        .mem_axi_bvalid(cpu_axi_bvalid),
        .mem_axi_arready(cpu_axi_arready),
        .mem_axi_rvalid(cpu_axi_rvalid),
        .mem_axi_rdata(cpu_axi_rdata),

        // ~> Unuseds.
        .pcpi_wr(1'b0),
        .pcpi_rd(32'b0),
        .pcpi_wait(1'b0),
        .pcpi_ready(1'b0),

        // Output.
        .trap(trap),

        // ~> AXI4-Lite.
        .mem_axi_awaddr(cpu_axi_awaddr),
        .mem_axi_awprot(cpu_axi_awprot),
        .mem_axi_awvalid(cpu_axi_awvalid),
        .mem_axi_wdata(cpu_axi_wdata),
        .mem_axi_wstrb(cpu_axi_wstrb),
        .mem_axi_wvalid(cpu_axi_wvalid),
        .mem_axi_bready(cpu_axi_bready),
        .mem_axi_araddr(cpu_axi_araddr),
        .mem_axi_arprot(cpu_axi_arprot),
        .mem_axi_arvalid(cpu_axi_arvalid),
        .mem_axi_rready(cpu_axi_rready),

        .irq({31'b0, irq}),

        // ~> Unuseds.
        .pcpi_valid(),
        .pcpi_insn(),
        .pcpi_rs1(),
        .pcpi_rs2(),
        .eoi(),
        .trace_valid(),
        .trace_data()
    );

    // -> Memory.
    mem #(
        .TOTAL_BIT_WIDTH(TOTAL_BIT_WIDTH),
        .MEM_SIZE_BYTES(MEM_SIZE_BYTES),
        .IS_MEM_READ_ONLY(0),
        .MEM_INIT_HEX_FILE(MEM_INIT_HEX_FILE)
    ) inst_mem (
        // Inputs.
        .s_axi_aclk(s_axi_aclk), .s_axi_aresetn(s_axi_aresetn),

        // ~> AXI4-Lite Slave Channels.
        .s_axi_awaddr(m_axi_awaddr),
        .s_axi_awprot(m_axi_awprot),
        .s_axi_awvalid(m0_axi_awvalid),
        .s_axi_wdata(m_axi_wdata),
        .s_axi_wstrb(m_axi_wstrb),
        .s_axi_wvalid(m0_axi_wvalid),
        .s_axi_bready(m0_axi_bready),
        .s_axi_araddr(m_axi_araddr),
        .s_axi_arprot(m_axi_arprot),
        .s_axi_arvalid(m0_axi_arvalid),
        .s_axi_rready(m0_axi_rready),

        // Outputs.
        .s_axi_awready(m0_axi_awready),
        .s_axi_wready(m0_axi_wready),
        .s_axi_bresp(m0_axi_bresp),
        .s_axi_bvalid(m0_axi_bvalid),
        .s_axi_arready(m0_axi_arready),
        .s_axi_rvalid(m0_axi_rvalid),
        .s_axi_rdata(m0_axi_rdata),
        .s_axi_rresp(m0_axi_rresp)
    );

    // -> Engine.
    aircraft_engine_simulator_top #(
        .SYSTEM_CLK_FREQ(SYSTEM_CLK_FREQ),
        .TARGET_CLK_FREQ(TARGET_CLK_FREQ),

        .INT_BIT_WIDTH(INT_BIT_WIDTH),
        .FRACTIONAL_BIT_WIDTH(FRACTIONAL_BIT_WIDTH),

        .AMBIENT_PRESSURE(AMBIENT_PRESSURE),
        .AMBIENT_TEMPERATURE(AMBIENT_TEMPERATURE),

        .SPEED_GAIN_COEFF(SPEED_GAIN_COEFF),
        .COMPRESSOR_PRESSURE_GAIN(COMPRESSOR_PRESSURE_GAIN),
        .COMBUSTION_HEAT_GAIN(COMBUSTION_HEAT_GAIN),
        .MASS_OVERFLOW_COOLING_GAIN(MASS_OVERFLOW_COOLING_GAIN),
        .COMBUSTION_BASE_TEMPERATURE(COMBUSTION_BASE_TEMPERATURE),

        .PRE_CALCULATED_ROTOR_INERTIAL_TIME_CONST(PRE_CALCULATED_ROTOR_INERTIAL_TIME_CONST),
        .PRE_CALCULATED_PRESSURE_VOLUME_TIME_CONST(PRE_CALCULATED_PRESSURE_VOLUME_TIME_CONST),
        .PRE_CALCULATED_THERMAL_TIME_CONST(PRE_CALCULATED_THERMAL_TIME_CONST),

        .MAX_ROTATIONAL_SPEED(MAX_ROTATIONAL_SPEED),
        .MAX_EXHAUST_GAS_TEMPERATURE(MAX_EXHAUST_GAS_TEMPERATURE)
    ) inst_aircraft_engine_simulator_top (
        // Inputs.
        .s_axi_aclk(s_axi_aclk), .s_axi_aresetn(s_axi_aresetn),

        // ~> AXI4-Lite Slave Channels.
        .s_axi_awaddr(m_axi_awaddr),
        .s_axi_awprot(m_axi_awprot),
        .s_axi_awvalid(m1_axi_awvalid),
        .s_axi_wdata(m_axi_wdata),
        .s_axi_wstrb(m_axi_wstrb),
        .s_axi_wvalid(m1_axi_wvalid),
        .s_axi_bready(m1_axi_bready),
        .s_axi_araddr(m_axi_araddr),
        .s_axi_arprot(m_axi_arprot),
        .s_axi_arvalid(m1_axi_arvalid),
        .s_axi_rready(m1_axi_rready),

        // Outputs.
        // ~> Currents.
        .current_fuel_flow(current_fuel_flow),
        .current_speed(current_speed),
        .current_pressure(current_pressure),
        .current_temperature(current_temperature),

        // ~> AXI4-Lite Slave Channels.
        .s_axi_awready(m1_axi_awready),
        .s_axi_wready(m1_axi_wready),
        .s_axi_bresp(m1_axi_bresp),
        .s_axi_bvalid(m1_axi_bvalid),
        .s_axi_arready(m1_axi_arready),
        .s_axi_rvalid(m1_axi_rvalid),
        .s_axi_rdata(m1_axi_rdata),
        .s_axi_rresp(m1_axi_rresp),

        // ~> Engine Controls.
        .fault_compressor_stall(fault_compressor_stall),
        .fault_sensor_corruption(fault_sensor_corruption),

        // ~> Flags.
        .is_engine_broken(is_engine_broken),

        // ~> Interrupt Request.
        .irq(irq)
    );

endmodule
