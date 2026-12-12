
//* rtl/soc/mem.v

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
    // Write Address (AW).
    input wire [TOTAL_BIT_WIDTH-1:0] s_axi_awaddr,
    input wire s_axi_awvalid,
    input wire s_axi_awready,

    // Write Data (W).
    input wire [TOTAL_BIT_WIDTH-1:0] s_axi_wdata,
    input wire [3:0] s_axi_wstrb,
    input wire s_axi_wvalid,
    input wire s_axi_wready,

    // ------- Outputs. -------
    // Write Response
);
    // ------- Local Parameters. --------
    localparam [TOTAL_BIT_WIDTH-1:0] MEM_WORD_COUNT = MEM_SIZE_BYTES / 4;
    localparam [TOTAL_BIT_WIDTH-1:0] WORD_ADDR_WIDTH = $clog2(MEM_WORD_COUNT);

    // ------- Registers. -------
    reg [TOTAL_BIT_WIDTH-1:0] mem [0:MEM_WORD_COUNT-1];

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