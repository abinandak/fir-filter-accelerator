// fir_filter_top.v
// Parameterized 8/16-tap pipelined FIR filter
// - AXI4-Stream slave (input samples)
// - AXI4-Stream master (filtered output)
// - AXI4-Lite slave (coefficient configuration)
// Data width : 8-bit signed input samples
// Coeff width : 8-bit signed coefficients
// Accum width : 24-bit signed (8 + 8 + log2(NUM_TAPS), with headroom)
// ====================================================================
module fir_filter_top #(
  parameter integer C_S_AXIS_DATA_WIDTH = 32, // AXI-Stream word width (TDATA), sample in LSByte
     parameter integer C_M_AXIS_DATA_WIDTH = 32,
     parameter integer C_S_AXI_DATA_WIDTH = 32, // AXI-Lite data width
     parameter integer C_S_AXI_ADDR_WIDTH = 6, // enough for 16 coeff regs
     parameter integer NUM_TAPS                  = 16,
     parameter integer DATA_WIDTH                  = 8,
     parameter integer COEFF_WIDTH                  = 8,
     parameter integer ACC_WIDTH                  = 24
)(
     // ---------------- Clock / Reset ----------------
     input wire                         s_axi_aclk,
     input wire                         s_axi_aresetn,
     // ---------------- AXI4-Lite Slave (coefficients) ----------------
     input wire [C_S_AXI_ADDR_WIDTH-1:0]                   s_axi_awaddr,
input wire                     s_axi_awvalid,
output wire                    s_axi_awready,
input wire [C_S_AXI_DATA_WIDTH-1:0]              s_axi_wdata,
input wire [(C_S_AXI_DATA_WIDTH/8)-1:0] s_axi_wstrb,
input wire                     s_axi_wvalid,
output wire                    s_axi_wready,
output wire [1:0]                s_axi_bresp,
output wire                    s_axi_bvalid,
input wire                     s_axi_bready,
input wire [C_S_AXI_ADDR_WIDTH-1:0]               s_axi_araddr,
input wire                     s_axi_arvalid,
output wire                    s_axi_arready,
output wire [C_S_AXI_DATA_WIDTH-1:0]              s_axi_rdata,
output wire [1:0]                s_axi_rresp,
output wire                    s_axi_rvalid,
input wire                     s_axi_rready,
// ---------------- AXI4-Stream Slave (sample input, from DMA MM2S) ----------------
input wire [C_S_AXIS_DATA_WIDTH-1:0]              s_axis_tdata,
input wire                     s_axis_tvalid,
output wire                    s_axis_tready,
input wire                     s_axis_tlast,
// ---------------- AXI4-Stream Master (filtered output, to DMA S2MM) ----------------
output wire [C_M_AXIS_DATA_WIDTH-1:0]              m_axis_tdata,
     output wire                      m_axis_tvalid,
     input wire                      m_axis_tready,
     output wire                      m_axis_tlast
);
  // ====================================================================
     // Coefficient register bank (written via AXI-Lite, read by datapath)
  // ====================================================================
     wire [NUM_TAPS*COEFF_WIDTH-1:0] coeff_flat;
     fir_axi_lite_regs #(
       .C_S_AXI_DATA_WIDTH (C_S_AXI_DATA_WIDTH),
       .C_S_AXI_ADDR_WIDTH (C_S_AXI_ADDR_WIDTH),
       .NUM_TAPS             (NUM_TAPS),
       .COEFF_WIDTH             (COEFF_WIDTH)
     ) u_axi_lite_regs (
       .S_AXI_ACLK          (s_axi_aclk),
       .S_AXI_ARESETN (s_axi_aresetn),
       .S_AXI_AWADDR (s_axi_awaddr),
       .S_AXI_AWVALID (s_axi_awvalid),
       .S_AXI_AWREADY (s_axi_awready),
       .S_AXI_WDATA (s_axi_wdata),
       .S_AXI_WSTRB          (s_axi_wstrb),
       .S_AXI_WVALID (s_axi_wvalid),
       .S_AXI_WREADY (s_axi_wready),
       .S_AXI_BRESP (s_axi_bresp),
      .S_AXI_BVALID (s_axi_bvalid),
      .S_AXI_BREADY (s_axi_bready),
      .S_AXI_ARADDR (s_axi_araddr),
      .S_AXI_ARVALID (s_axi_arvalid),
      .S_AXI_ARREADY (s_axi_arready),
      .S_AXI_RDATA (s_axi_rdata),
      .S_AXI_RRESP (s_axi_rresp),
      .S_AXI_RVALID (s_axi_rvalid),
      .S_AXI_RREADY (s_axi_rready),
      .coeff_out_flat (coeff_flat)
 );
  // ====================================================================
 // AXI-Stream <-> datapath handshaking
  // ====================================================================
 // Sample in/out are carried in the LSByte of the 32-bit AXI-Stream word.
 wire signed [DATA_WIDTH-1:0] sample_in = s_axis_tdata[DATA_WIDTH-1:0];
 wire signed [ACC_WIDTH-1:0] sample_out;
 wire                   out_valid;
 wire                   in_fire = s_axis_tvalid & s_axis_tready;
 wire                   out_fire = m_axis_tvalid & m_axis_tready;
 // Output only pushed when datapath has a valid result AND downstream is ready.
 // Input only accepted when we are able to push a result this same cycle OR
 // a slot is free in the pipeline (fully-pipelined: 1 in / 1 out per cycle once primed).
  fir_datapath #(
       .NUM_TAPS         (NUM_TAPS),
       .DATA_WIDTH (DATA_WIDTH),
       .COEFF_WIDTH (COEFF_WIDTH),
       .ACC_WIDTH (ACC_WIDTH)
  ) u_datapath (
       .clk       (s_axi_aclk),
       .rstn      (s_axi_aresetn),
       .coeff_flat (coeff_flat),
       .s_valid    (s_axis_tvalid),
       .s_ready     (s_axis_tready),
       .s_data     (sample_in),
       .s_last    (s_axis_tlast),
       .m_valid     (out_valid),
       .m_ready      (m_axis_tready),
       .m_data      (sample_out),
       .m_last     (m_axis_tlast)
  );
  assign m_axis_tvalid                 = out_valid;
 assign m_axis_tdata    = {{(C_M_AXIS_DATA_WIDTH-ACC_WIDTH){sample_out[ACC_WIDTH-1]}}, sample_out};
endmodule
