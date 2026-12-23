// fir_axi_lite_regs.v
// AXI4-Lite slave exposing NUM_TAPS coefficient registers.
// Register map (word-addressed, 4 bytes apart):
// 0x00 : COEFF0
// 0x04 : COEFF1
// 0x08 : COEFF2
// 0x0C : COEFF3
// 0x10 : COEFF4
// 0x14 : COEFF5
// 0x18 : COEFF6
// 0x1C : COEFF7
// Each register stores a signed coefficient in bits [COEFF_WIDTH-1:0].
// This is a standard, minimal AXI4-Lite slave (single outstanding transaction,
// always OKAY response) - the same template Vivado's "AXI4 Peripheral" wizard
// generates, trimmed down.
// ====================================================================
module fir_axi_lite_regs #(
     parameter integer C_S_AXI_DATA_WIDTH = 32,
     parameter integer C_S_AXI_ADDR_WIDTH = 6,
     parameter integer NUM_TAPS          = 16,
     parameter integer COEFF_WIDTH         =8
)(
     input wire                 S_AXI_ACLK,
     input wire                 S_AXI_ARESETN,
     input wire [C_S_AXI_ADDR_WIDTH-1:0]           S_AXI_AWADDR,
     input wire                 S_AXI_AWVALID,
     output reg                 S_AXI_AWREADY,
     input wire [C_S_AXI_DATA_WIDTH-1:0]          S_AXI_WDATA,
     input wire [(C_S_AXI_DATA_WIDTH/8)-1:0] S_AXI_WSTRB,
     input wire                  S_AXI_WVALID,
     output reg                  S_AXI_WREADY,
     output reg [1:0]              S_AXI_BRESP,
     output reg                  S_AXI_BVALID,
     input wire                  S_AXI_BREADY,
     input wire [C_S_AXI_ADDR_WIDTH-1:0]            S_AXI_ARADDR,
     input wire                  S_AXI_ARVALID,
     output reg                  S_AXI_ARREADY,
     output reg [C_S_AXI_DATA_WIDTH-1:0]            S_AXI_RDATA,
     output reg [1:0]              S_AXI_RRESP,
     output reg                  S_AXI_RVALID,
     input wire                  S_AXI_RREADY,
     // Flat bus carrying all NUM_TAPS coefficients concatenated:
     // bits [COEFF_WIDTH-1:0]            = tap 0
     // bits [2*COEFF_WIDTH-1:COEFF_WIDTH] = tap 1
     // ... etc. (tap i occupies bits [(i+1)*COEFF_WIDTH-1 : i*COEFF_WIDTH])
     output wire [NUM_TAPS*COEFF_WIDTH-1:0] coeff_out_flat
);
     localparam ADDR_LSB = 2; // word-aligned (32-bit regs)
     localparam integer NUM_REGS = NUM_TAPS;
     reg signed [C_S_AXI_DATA_WIDTH-1:0] coeff_regs [0:NUM_REGS-1];
     integer k;
  // -------------------------------------------------------------------
  // Write address / write data channel (simple FSM-less handshake)
  // -------------------------------------------------------------------
  reg [C_S_AXI_ADDR_WIDTH-1:0] awaddr_latched;
  reg                    aw_en;
  always @(posedge S_AXI_ACLK) begin
     if (!S_AXI_ARESETN) begin
        S_AXI_AWREADY <= 1'b0;
        awaddr_latched <= {C_S_AXI_ADDR_WIDTH{1'b0}};
        aw_en          <= 1'b1;
     end else begin
        if (~S_AXI_AWREADY && S_AXI_AWVALID && S_AXI_WVALID && aw_en) begin
           S_AXI_AWREADY <= 1'b1;
           awaddr_latched <= S_AXI_AWADDR;
           aw_en          <= 1'b0;
        end else if (S_AXI_BVALID && S_AXI_BREADY) begin
           aw_en         <= 1'b1;
           S_AXI_AWREADY <= 1'b0;
        end else begin
           S_AXI_AWREADY <= 1'b0;
        end
     end
  end
  always @(posedge S_AXI_ACLK) begin
     if (!S_AXI_ARESETN)
        S_AXI_WREADY <= 1'b0;
    else if (~S_AXI_WREADY && S_AXI_WVALID && S_AXI_AWVALID && aw_en)
        S_AXI_WREADY <= 1'b1;
    else
        S_AXI_WREADY <= 1'b0;
  end
  wire wr_en = S_AXI_WREADY && S_AXI_WVALID && S_AXI_AWREADY && S_AXI_AWVALID;
  wire [$clog2(NUM_REGS)-1:0] wr_index = awaddr_latched[ADDR_LSB +: $clog2(NUM_REGS)];
  always @(posedge S_AXI_ACLK) begin
    if (!S_AXI_ARESETN) begin
        for (k = 0; k < NUM_REGS; k = k + 1)
           coeff_regs[k] <= {C_S_AXI_DATA_WIDTH{1'b0}};
    end else if (wr_en) begin
        if (S_AXI_WSTRB[0]) coeff_regs[wr_index][7:0] <= S_AXI_WDATA[7:0];
        if (S_AXI_WSTRB[1]) coeff_regs[wr_index][15:8] <= S_AXI_WDATA[15:8];
        if (S_AXI_WSTRB[2]) coeff_regs[wr_index][23:16] <= S_AXI_WDATA[23:16];
        if (S_AXI_WSTRB[3]) coeff_regs[wr_index][31:24] <= S_AXI_WDATA[31:24];
    end
  end
  // Write response
  always @(posedge S_AXI_ACLK) begin
    if (!S_AXI_ARESETN) begin
        S_AXI_BVALID <= 1'b0;
        S_AXI_BRESP <= 2'b00;
    end else if (wr_en && ~S_AXI_BVALID) begin
        S_AXI_BVALID <= 1'b1;
        S_AXI_BRESP <= 2'b00; // OKAY
     end else if (S_AXI_BREADY && S_AXI_BVALID) begin
        S_AXI_BVALID <= 1'b0;
     end
  end
  // -------------------------------------------------------------------
  // Read address / read data channel
  // -------------------------------------------------------------------
  reg [C_S_AXI_ADDR_WIDTH-1:0] araddr_latched;
  always @(posedge S_AXI_ACLK) begin
     if (!S_AXI_ARESETN) begin
        S_AXI_ARREADY <= 1'b0;
        araddr_latched <= {C_S_AXI_ADDR_WIDTH{1'b0}};
     end else if (~S_AXI_ARREADY && S_AXI_ARVALID) begin
        S_AXI_ARREADY <= 1'b1;
        araddr_latched <= S_AXI_ARADDR;
     end else begin
        S_AXI_ARREADY <= 1'b0;
     end
  end
  wire [$clog2(NUM_REGS)-1:0] rd_index = araddr_latched[ADDR_LSB +: $clog2(NUM_REGS)];
  always @(posedge S_AXI_ACLK) begin
     if (!S_AXI_ARESETN) begin
        S_AXI_RVALID <= 1'b0;
        S_AXI_RRESP <= 2'b00;
        S_AXI_RDATA <= {C_S_AXI_DATA_WIDTH{1'b0}};
     end else if (S_AXI_ARREADY && S_AXI_ARVALID && ~S_AXI_RVALID) begin
        S_AXI_RVALID <= 1'b1;
        S_AXI_RRESP <= 2'b00;
        S_AXI_RDATA <= coeff_regs[rd_index];
     end else if (S_AXI_RVALID && S_AXI_RREADY) begin
        S_AXI_RVALID <= 1'b0;
     end
  end
  // -------------------------------------------------------------------
  // Expose coefficients to the datapath as a flat packed bus
  // -------------------------------------------------------------------
  genvar g;
  generate
     for (g = 0; g < NUM_TAPS; g = g + 1) begin : COEFF_EXPORT
       assign coeff_out_flat[(g+1)*COEFF_WIDTH-1 -: COEFF_WIDTH] = coeff_regs[g][COEFF_WIDTH-1:0];
     end
  endgenerate
endmodule
