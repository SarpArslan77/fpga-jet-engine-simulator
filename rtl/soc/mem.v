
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

    // Write Response (B).
    input wire s_axi_bready,

    // Read Address (AR).
    input wire [TOTAL_BIT_WIDTH-1:0] s_axi_araddr,
    input wire s_axi_arvalid,

    // Read Data (R).
    input wire s_axi_rready,

    // ------- Outputs. -------
    // -> W.
    output reg s_axi_wready,

    // -> B.
    output reg [1:0] s_axi_bresp,
    output reg s_axi_bvalid,

    // -> AR.
    output reg s_axi_arready,

    // -> R.
    output reg s_axi_rvalid,
    output reg signed [TOTAL_BIT_WIDTH-1:0] s_axi_rdata,
    output reg [1:0] s_axi_rresp
);
    // ------- Local Parameters. --------
    localparam [TOTAL_BIT_WIDTH-1:0] MEM_WORD_COUNT = MEM_SIZE_BYTES / 4;
    localparam [TOTAL_BIT_WIDTH-1:0] WORD_ADDR_WIDTH = $clog2(MEM_WORD_COUNT);

    // ------- Registers. -------
    // -> Memory.
    reg [TOTAL_BIT_WIDTH-1:0] mem [0:MEM_WORD_COUNT-1];

    // -> AXI4-Lite.
    reg aw_received;
    reg [TOTAL_BIT_WIDTH-1:0] latched_awaddr;
    reg w_received;
    reg [TOTAL_BIT_WIDTH-1:0] latched_wdata;
    reg [3:0] latched_wstrb;

    // ------- Wires. -------
    // AXI4-Lite.
    // An address / data is available, if it was already latched or is handshaking right now.
    wire aw_handshake = s_axi_awvalid && s_axi_awready;
    wire w_handshake = s_axi_wvalid && s_axi_wready;

    wire addr_available = aw_received || aw_handshake;
    wire data_available = w_received || w_handshake;

    // Selects live bus, if handshaking right now. Otherwise use stored values.
    wire [TOTAL_BIT_WIDTH-1:0] write_addr = aw_received ? latched_awaddr : s_axi_awaddr;
    wire [TOTAL_BIT_WIDTH-1:0] write_data = w_received ? latched_wdata : s_axi_wdata;
    wire [3:0] write_strb = w_received ? latched_wstrb : s_axi_wstrb;

    // Sinks unreferenced AXI address bits and protection qualifiers.
    //TODO

    // ------- Write Path. -------
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_awvalid <= 0;
            s_axi_awready <= 0;
            s_axi_bvalid <= 0;
            s_axi_bresp <= 2'b00;

            aw_received <= 0;
            latched_awaddr <= {TOTAL_BIT_WIDTH, 1'b0};
            w_received <= 0;
            latched_wdata <= {TOTAL_BIT_WIDTH, 1'b0};
            latched_wstrb <= 4'b0000;
        end
        else begin
            // -> Handshake and Latch Collection.
            if (!s_axi_bvalid) begin
                // Manages address (AW) channel.
                if (!aw_received) begin
                    if (s_axi_awvalid && s_axi_awready) begin
                        latched_awaddr <= s_axi_awaddr;
                        aw_received <= 1;
                        s_axi_awready <= 0;
                    end
                    else s_axi_awready <= 1;
                end
                else s_axi_awready <= 0;

                // Manages data (W) channel.
                    if (!w_received) begin
                        if (s_axi_wvalid && s_axi_wready) begin
                            latched_wdata <= s_axi_wdata;
                            latched_wstrb <= s_axi_wstrb;
                            w_received <= 1;
                            s_axi_wready <= 0;
                        end
                        else s_axi_wready <= 1;
                    end
                    else s_axi_wready <= 0;
            end
            else begin
                s_axi_awready <= 0;
                s_axi_wready <= 0;
            end

            // -> Execution and Response Generation.
            // WHEN both address and data are available, commits the write.
            if (!s_axi_bvalid && addr_available && data_available) begin
                aw_received <= 0;
                w_received = 0;
                s_axi_bvalid <= 1;
                s_axi_bresp <= 2'b00;

                case (write_addr[7:0])
                    
                endcase
            end
        end
    end

    // ------- BOT RAM. -------
    if (INIT_HEX_FILE != "") begin
        initial begin
            $readmemh(
                INIT_HEX_FILE,
                mem
            );
        end
    end
endmodule