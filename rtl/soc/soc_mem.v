
//* rtl/soc/soc_mem.v

`timescale 1ns / 1ps

//* ======= System-on-Chip Memory Module =======
module soc_mem #(
    // ------- Parameters. -------
    parameter [31:0] TOTAL_BIT_WIDTH = 32,
    parameter [31:0] MEM_SIZE_BYTES = 16384,
    parameter IS_READ_ONLY = 0,
    parameter INIT_HEX_FILE = "" //TODO
)(
    // ------- Inputs. -------
    // -> System Signals.
    input wire s_axi_aclk, s_axi_aresetn,

    // -> AXI4-Lite Slave Channels.
    // i) Write Address (AW): Tells the slave where the master wants to write.
    input wire [TOTAL_BIT_WIDTH-1:0] s_axi_awaddr,
    // Indicates the write address and control signal (awaddr) are valid.
    input wire s_axi_awvalid

    // ii) Write Data (W): Delivers the actual data to be written.
    // Data to be written into the memory.
    input wire [TOTAL_BIT_WIDTH-1:0] s_axi_wdata,
    // Byte-enables qualifiers.
    input wire [3:0] s_axi_wstrb,
    // Indicates 'wdata' and 'wstrb' are valid.
    input wire s_axi_wvalid,

    // ------- Outputs. -------
);
    // ------- Local Parameters. --------
    localparam [TOTAL_BIT_WIDTH-1:0] MEM_WORD_COUNT = MEM_SIZE_BYTES / 4;
    localparam [TOTAL_BIT_WIDTH-1:0] WORD_ADDR_WIDTH = $clog2(MEM_WORD_COUNT);

    // ------- Registers. -------
    reg [TOTAL_BIT_WIDTH-1:0] mem [0:WORD_ADDR_WIDTH-1];

    // Loads the firmware.
    if (INIT_HEX_FILE != "") begin
        initial begin
            $readmemh(
                INIT_HEX_FILE,
                mem
            );
        end
    end
endmodule