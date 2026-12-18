//* rtl/soc/axi4_lite_interconnect.v

`timescale 1ns / 1ps

//* ======= AXI4-Lite Interconnect Module =======
module axi4_lite_interconnect #(
    parameter [31:0] TOTAL_BIT_WIDTH = 32
)(
    // ------- Inputs. -------
    input wire s_axi_aclk, s_axi_aresetn,

    // -> CPU.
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

    // -> Slave 0 (Memory).
    // AW.
    input wire m0_axi_awready,
    // W.
    input wire m0_axi_wready,
    // B.
    input wire [1:0] m0_axi_bresp,
    input wire m0_axi_bvalid,
    // AR.
    input wire m0_axi_arready,
    // R.
    input wire m0_axi_rvalid,
    input wire [TOTAL_BIT_WIDTH-1:0] m0_axi_rdata,
    input wire [1:0] m0_axi_rresp,

    // -> Slave 1 (Jet Engine).
    // AW.
    input wire m1_axi_awready,
    // W.
    input wire m1_axi_wready,
    // B.
    input wire [1:0] m1_axi_bresp,
    input wire m1_axi_bvalid,
    // AR.
    input wire m1_axi_arready,
    // R.
    input wire m1_axi_rvalid,
    input wire [TOTAL_BIT_WIDTH-1:0] m1_axi_rdata,
    input wire [1:0] m1_axi_rresp,

    // ------- Outputs. -------
    // -> CPU.
    // AW.
    output reg s_axi_awready,
    // W.
    output reg s_axi_wready,
    // B.
    output reg [1:0] s_axi_bresp,
    output reg s_axi_bvalid,
    // AR.
    output reg s_axi_arready,
    // R.
    output reg s_axi_rvalid,
    output reg [TOTAL_BIT_WIDTH-1:0] s_axi_rdata,
    output reg [1:0] s_axi_rresp,

    // -> Slaves (Common).
    // AW.
    output wire [TOTAL_BIT_WIDTH-1:0] m_axi_awaddr,
    output wire [2:0] m_axi_awprot,
    // W.
    output wire [TOTAL_BIT_WIDTH-1:0] m_axi_wdata,
    output wire [3:0] m_axi_wstrb,
    // AR.
    output wire [TOTAL_BIT_WIDTH-1:0] m_axi_araddr,
    output wire [2:0] m_axi_arprot,

    // -> Slave 0 (Memory).
    // Channels: AW, W, B, AR, R.
    output reg m0_axi_awvalid,
    output reg m0_axi_wvalid,
    output reg m0_axi_bready,
    output reg m0_axi_arvalid,
    output reg m0_axi_rready,

    // -> Slave 1 (Jet Engine).
    // Channels: AW, W, B, AR, R.
    output reg m1_axi_awvalid,
    output reg m1_axi_wvalid,
    output reg m1_axi_bready,
    output reg m1_axi_arvalid,
    output reg m1_axi_rready
);
    // ------- Local Parameters. -------
    // -> Address Prefixes.
    localparam [3:0] ADDR_MEM = 4'h0;
    localparam [3:0] ADDR_ENGINE = 4'h4;

    // -> Target Slave Address.
    localparam TOTAL_SLAVE_COUNT = 3;
    localparam SLAVE_COUNT_WIDTH = $clog2(TOTAL_SLAVE_COUNT);

    localparam [SLAVE_COUNT_WIDTH-1:0] SLAVE_MEM = 2'd0;
    localparam [SLAVE_COUNT_WIDTH-1:0] SLAVE_ENGINE = 2'd1;
    localparam [SLAVE_COUNT_WIDTH-1:0] SLAVE_ERR = 2'd2;

    // -> States.
    localparam TOTAL_STATE_COUNT = 4;
    localparam STATE_COUNT_WIDTH = $clog2(TOTAL_STATE_COUNT);

    localparam [STATE_COUNT_WIDTH-1:0] READ_STATE_IDLE = 2'd0;
    localparam [STATE_COUNT_WIDTH-1:0] READ_STATE_MEM = 2'd1;
    localparam [STATE_COUNT_WIDTH-1:0] READ_STATE_ENGINE = 2'd2;
    localparam [STATE_COUNT_WIDTH-1:0] READ_STATE_ERR = 2'd3;

    localparam [STATE_COUNT_WIDTH-1:0] WRITE_STATE_IDLE = 2'd0;
    localparam [STATE_COUNT_WIDTH-1:0] WRITE_STATE_MEM = 2'd1;
    localparam [STATE_COUNT_WIDTH-1:0] WRITE_STATE_ENGINE = 2'd2;
    localparam [STATE_COUNT_WIDTH-1:0] WRITE_STATE_ERR = 2'd3;

    // ------- Wires. -------
    // -> Target Addresses.
    wire [SLAVE_COUNT_WIDTH-1:0] target_write_addr = (s_axi_awaddr[31:28] == ADDR_MEM) ? SLAVE_MEM :
                                   (s_axi_awaddr[31:28] == ADDR_ENGINE) ? SLAVE_ENGINE : SLAVE_ERR;
    wire [SLAVE_COUNT_WIDTH-1:0] target_read_addr = (s_axi_araddr[31:28] == ADDR_MEM) ? SLAVE_MEM :
                                  (s_axi_araddr[31:28] == ADDR_ENGINE) ? SLAVE_ENGINE : SLAVE_ERR;

    // ------- Assign Statements. -------
    assign m_axi_awaddr = s_axi_awaddr;
    assign m_axi_awprot = s_axi_awprot;
    assign m_axi_wdata = s_axi_wdata;
    assign m_axi_wstrb = s_axi_wstrb;
    assign m_axi_araddr = s_axi_araddr;
    assign m_axi_arprot = s_axi_arprot;

    // ------- Register. -------
    reg [STATE_COUNT_WIDTH-1:0] slave_read_state;
    reg [STATE_COUNT_WIDTH-1:0] slave_write_state;

    // ------- Read Path. -------
    // Chooses the active slave.
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            slave_read_state <= 2'd0;
        end
        else begin
            case (slave_read_state[STATE_COUNT_WIDTH-1:0])
                READ_STATE_IDLE: begin
                    // CPU requests a read 'arvalid'.
                    if (s_axi_arvalid) begin
                        if (target_read_addr == SLAVE_MEM) slave_read_state <= READ_STATE_MEM;
                        else if (target_read_addr == SLAVE_ENGINE) slave_read_state <= READ_STATE_ENGINE;
                        else if (target_read_addr == SLAVE_ERR) slave_read_state <= READ_STATE_ERR;
                    end
                end

                READ_STATE_MEM: begin
                    // WHEN the data transfer finishes, goes back to 'IDLE'.
                    if (s_axi_rvalid && s_axi_rready) slave_read_state <= READ_STATE_IDLE;
                end

                READ_STATE_ENGINE: begin
                    if (s_axi_rvalid && s_axi_rready) slave_read_state <= READ_STATE_IDLE;
                end

                READ_STATE_ERR: begin
                    if (s_axi_rvalid && s_axi_rready) slave_read_state <= READ_STATE_IDLE;
                end

                default: slave_read_state <= READ_STATE_IDLE;
            endcase
        end
    end

    // Sends the request to the slave.
    always @(*) begin
        // Prevents latches.
        m0_axi_arvalid = 0;
        m0_axi_rready = 0;
        m1_axi_arvalid = 0;
        m1_axi_rready = 0;

        s_axi_arready = 0;
        s_axi_rvalid = 0;
        s_axi_rdata = 0;
        s_axi_rresp = 2'b00;

        case (slave_read_state[STATE_COUNT_WIDTH-1:0])
            READ_STATE_MEM: begin
                m0_axi_arvalid = s_axi_arvalid;
                m0_axi_rready = s_axi_rready;
                m1_axi_arvalid = 0;
                m1_axi_rready = 0;

                s_axi_arready = m0_axi_arready;
                s_axi_rvalid = m0_axi_rvalid;
                s_axi_rdata = m0_axi_rdata;
                s_axi_rresp = m0_axi_rresp;
            end

            READ_STATE_ENGINE: begin
                m0_axi_arvalid = 0;
                m0_axi_rready = 0;
                m1_axi_arvalid = s_axi_arvalid;
                m1_axi_rready = s_axi_rready;

                s_axi_arready = m1_axi_arready;
                s_axi_rvalid = m1_axi_rvalid;
                s_axi_rdata = m1_axi_rdata;
                s_axi_rresp = m1_axi_rresp;
            end

            READ_STATE_IDLE: begin
                m0_axi_arvalid = 0;
                m0_axi_rready = 0;
                m1_axi_arvalid = 0;
                m1_axi_rready = 0;

                s_axi_arready = 0;
                s_axi_rvalid = 0;
                s_axi_rdata = 0;
                s_axi_rresp = 2'b00;
            end

            READ_STATE_ERR: begin
                s_axi_arready = 1'b1;
                s_axi_rvalid = 1'b1;
                s_axi_rdata = 32'hDEAD_BEEF;
                s_axi_rresp = 2'b11;
            end

            // Safe idle defaults are already assigned above
            default: ;
        endcase
    end

    // ------- Write Path. -------
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            slave_write_state <= 2'd0;
        end
        else begin
            case (slave_write_state[STATE_COUNT_WIDTH-1:0])
                WRITE_STATE_IDLE: begin
                    if (s_axi_awvalid) begin
                        if (target_write_addr == SLAVE_MEM) slave_write_state <= WRITE_STATE_MEM;
                        else if (target_write_addr == SLAVE_ENGINE) slave_write_state <= WRITE_STATE_ENGINE;
                        else if (target_write_addr == SLAVE_ERR) slave_write_state <= WRITE_STATE_ERR;
                    end
                end

                WRITE_STATE_MEM: begin
                    if (s_axi_bvalid && s_axi_bready) slave_write_state <= WRITE_STATE_IDLE;
                end

                WRITE_STATE_ENGINE: begin
                    if (s_axi_bvalid && s_axi_bready) slave_write_state <= WRITE_STATE_IDLE;
                end

                WRITE_STATE_ERR: begin
                    if (s_axi_bvalid && s_axi_bready) slave_write_state <= WRITE_STATE_IDLE;
                end

                default: slave_write_state <= WRITE_STATE_IDLE;
            endcase
        end
    end

    always @(*) begin
        // Forwards defaults (to slaves).
        m0_axi_awvalid = 0;
        m0_axi_wvalid = 0;
        m0_axi_bready = 0;
        m1_axi_awvalid = 0;
        m1_axi_wvalid = 0;
        m1_axi_bready = 0;

        // Backwards defaults (to CPU).
        s_axi_awready = 0;
        s_axi_wready = 0;
        s_axi_bresp = 2'b00;
        s_axi_bvalid = 0;

        case (slave_write_state[STATE_COUNT_WIDTH-1:0])
            WRITE_STATE_MEM: begin
                m0_axi_awvalid = s_axi_awvalid;
                m0_axi_wvalid = s_axi_wvalid;
                m0_axi_bready = s_axi_bready;

                s_axi_awready = m0_axi_awready;
                s_axi_wready = m0_axi_wready;
                s_axi_bresp = m0_axi_bresp;
                s_axi_bvalid = m0_axi_bvalid;
            end

            WRITE_STATE_ENGINE: begin
                m1_axi_awvalid = s_axi_awvalid;
                m1_axi_wvalid = s_axi_wvalid;
                m1_axi_bready = s_axi_bready;

                s_axi_awready = m1_axi_awready;
                s_axi_wready = m1_axi_wready;
                s_axi_bresp = m1_axi_bresp;
                s_axi_bvalid = m1_axi_bvalid;
            end

            WRITE_STATE_IDLE: begin
                m0_axi_awvalid = 0;
                m0_axi_wvalid = 0;
                m0_axi_bready = 0;
                m1_axi_awvalid = 0;
                m1_axi_wvalid = 0;
                m1_axi_bready = 0;

                s_axi_awready = 0;
                s_axi_wready = 0;
                s_axi_bresp = 2'b00;
                s_axi_bvalid = 0;
            end

            WRITE_STATE_ERR: begin
                s_axi_awready = 1'b1;
                s_axi_wready = 1'b1;
                s_axi_bresp = 2'b11;
                s_axi_bvalid = 1'b1;
            end

            // Safe idle defaults are already assigned above
            default: ;
        endcase
    end
endmodule
