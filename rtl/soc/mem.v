//* rtl/soc/mem.v

`timescale 1ns / 1ps

//* ======= System-on-Chip Memory Module =======
module mem #(
    // ------- Parameters. -------
    parameter [31:0] TOTAL_BIT_WIDTH = 32,
    parameter [31:0] MEM_SIZE_BYTES = 16384,
    parameter IS_MEM_READ_ONLY = 0,
    parameter MEM_INIT_HEX_FILE = "boot_ram.mem"
)(
    // ------- Inputs. -------
    input wire s_axi_aclk, s_axi_aresetn,

    // -> AXI4-Lite Slave Channels.
    // Write Address (AW).
    input wire [TOTAL_BIT_WIDTH-1:0] s_axi_awaddr,
    input wire [2:0] s_axi_awprot,
    input wire s_axi_awvalid,

    // Write Data (W).
    input wire [TOTAL_BIT_WIDTH-1:0] s_axi_wdata,
    input wire [3:0] s_axi_wstrb,
    input wire s_axi_wvalid,

    // Write Response (B).
    input wire s_axi_bready,

    // Read Address (AR).
    input wire [TOTAL_BIT_WIDTH-1:0] s_axi_araddr,
    input wire [2:0] s_axi_arprot,
    input wire s_axi_arvalid,

    // Read Data (R).
    input wire s_axi_rready,

    // ------- Outputs. -------
    // -> AW.
    output reg s_axi_awready,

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
    localparam MEM_BYTES_PER_WORD = TOTAL_BIT_WIDTH / 8;
    localparam MEM_WORD_COUNT = MEM_SIZE_BYTES / MEM_BYTES_PER_WORD;
    localparam BYTE_OFFSET_WIDTH = $clog2(MEM_BYTES_PER_WORD);
    localparam WORD_ADDR_WIDTH = $clog2(MEM_WORD_COUNT);

    // ------- Registers. -------
    // -> Memory.
    reg [TOTAL_BIT_WIDTH-1:0] mem [0:MEM_WORD_COUNT-1];

    // -> AXI4-Lite.
    reg aw_received;
    reg [WORD_ADDR_WIDTH-1:0] latched_awaddr;
    reg w_received;
    reg [TOTAL_BIT_WIDTH-1:0] latched_wdata;
    reg [3:0] latched_wstrb;

    // ------- Wires. -------
    // -> AXI4-Lite.
    wire aw_handshake = s_axi_awvalid && s_axi_awready;
    wire w_handshake = s_axi_wvalid && s_axi_wready;

    wire addr_available = aw_received || aw_handshake;
    wire data_available = w_received || w_handshake;

    wire [WORD_ADDR_WIDTH-1:0] write_addr = aw_received
        ? latched_awaddr
        : s_axi_awaddr[(BYTE_OFFSET_WIDTH + WORD_ADDR_WIDTH)-1 : BYTE_OFFSET_WIDTH];
    wire [TOTAL_BIT_WIDTH-1:0] write_data = w_received
        ? latched_wdata
        : s_axi_wdata;
    wire [3:0] write_strb = w_received
        ? latched_wstrb
        : s_axi_wstrb;

    // -> Word Calculation.
    wire [WORD_ADDR_WIDTH-1:0] read_word_idx = s_axi_araddr[(2 + WORD_ADDR_WIDTH)-1:2];

    // Sinks unreferenced AXI address bits and protection qualifiers.
    wire _unused_axi = &{
        1'b0,
        s_axi_awaddr[TOTAL_BIT_WIDTH-1: (2 + WORD_ADDR_WIDTH)],
        s_axi_awaddr[1:0],
        s_axi_awprot,
        s_axi_araddr[TOTAL_BIT_WIDTH-1: (2 + WORD_ADDR_WIDTH)],
        s_axi_araddr[1:0],
        s_axi_arprot
    };

    // ------- Write Path. -------
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_awready <= 0;
            s_axi_wready <= 0;
            s_axi_bresp <= 2'b00;
            s_axi_bvalid <= 0;

            aw_received <= 0;
            latched_awaddr <= {WORD_ADDR_WIDTH{1'b0}};
            w_received <= 0;
            latched_wdata <= {TOTAL_BIT_WIDTH{1'b0}};
            latched_wstrb <= 4'b0000;
        end
        else begin
            // -> Handshake and Latch Collection.
            if (!s_axi_bvalid) begin
                // Manages address (AW) channel.
                if (!aw_received) begin
                    if (s_axi_awvalid && s_axi_awready) begin
                        latched_awaddr <= s_axi_awaddr[(BYTE_OFFSET_WIDTH + WORD_ADDR_WIDTH)-1: BYTE_OFFSET_WIDTH];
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
            if (!s_axi_bvalid && addr_available && data_available) begin
                aw_received <= 0;
                w_received <= 0;
                s_axi_bvalid <= 1;

                if (!IS_MEM_READ_ONLY) begin
                    s_axi_bresp <= 2'b00;

                    if (write_strb[0]) mem[write_addr][7:0] <= write_data[7:0];
                    if (write_strb[1]) mem[write_addr][15:8] <= write_data[15:8];
                    if (write_strb[2]) mem[write_addr][23:16] <= write_data[23:16];
                    if (write_strb[3]) mem[write_addr][31:24] <= write_data[31:24];
                end
                else begin
                    s_axi_bresp <= 2'b10;
                end
            end

            // -> Response Acknowledgment.
            if (s_axi_bvalid && s_axi_bready) s_axi_bvalid <= 0;
        end
    end

    // ------- Read Path. -------
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            s_axi_arready <= 0;
            s_axi_rvalid <= 0;
            s_axi_rdata <= 0;
            s_axi_rresp <= 2'b00;
        end
        else begin
            if (!s_axi_rvalid) begin
                if (s_axi_arvalid) begin
                    s_axi_arready <= 1;
                    s_axi_rresp <= 2'b00;
                    s_axi_rdata <= mem[read_word_idx];
                    s_axi_rvalid <= 1;
                end
                else begin
                    s_axi_arready <= 0;
                end
            end
            else begin
                s_axi_arready <= 0;

                if (s_axi_rready) s_axi_rvalid <= 0;
            end
        end
    end

    // ------- ROM. -------
    if (MEM_INIT_HEX_FILE != "") begin: gen_mem_init
        initial begin
            $readmemh(
                MEM_INIT_HEX_FILE,
                mem
            );
        end
    end
endmodule
