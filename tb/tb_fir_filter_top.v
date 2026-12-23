// Self-checking testbench for fir_filter_top.
// Loads random coefficients over AXI4-Lite, streams random samples with random
// input gaps and output back-pressure, and compares against a reference model.
`timescale 1ns/1ns
module tb_fir_filter_top;
  parameter NUM_TAPS = 16;
  localparam N = 512;

  reg clk = 0, rstn = 0;
  always #5 clk = ~clk;

  reg  [5:0]  awaddr = 0;
  reg         awvalid = 0, wvalid = 0;
  reg  [31:0] wdata = 0, s_tdata = 0;
  reg         s_tvalid = 0, s_tlast = 0, m_tready = 0;
  wire        awready, wready, bvalid, arready, rvalid, s_tready, m_tvalid, m_tlast;
  wire [1:0]  bresp, rresp;
  wire [31:0] rdata, m_tdata;

  fir_filter_top #(.NUM_TAPS(NUM_TAPS)) dut (
    .s_axi_aclk(clk), .s_axi_aresetn(rstn),
    .s_axi_awaddr(awaddr), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
    .s_axi_wdata(wdata), .s_axi_wstrb(4'hF), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
    .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(1'b1),
    .s_axi_araddr(6'd0), .s_axi_arvalid(1'b0), .s_axi_arready(arready),
    .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(1'b1),
    .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid), .s_axis_tready(s_tready), .s_axis_tlast(s_tlast),
    .m_axis_tdata(m_tdata), .m_axis_tvalid(m_tvalid), .m_axis_tready(m_tready), .m_axis_tlast(m_tlast));

  integer coeff [0:NUM_TAPS-1];
  integer x [0:N-1];
  integer i, k, acc, sent = 0, got = 0, errors = 0;

  initial begin
    repeat (5) @(negedge clk);
    rstn = 1;
    for (i = 0; i < NUM_TAPS; i = i + 1) begin
      coeff[i] = $signed($random) >>> 24;
      @(negedge clk);
      awaddr = i * 4; wdata = coeff[i]; awvalid = 1; wvalid = 1;
      @(posedge clk); while (!(awready && wready)) @(posedge clk);
      @(negedge clk); awvalid = 0; wvalid = 0;
      @(negedge clk);
    end
    for (i = 0; i < N; i = i + 1) x[i] = $signed($random) >>> 24;

    while (sent < N) begin
      @(negedge clk);
      if (!s_tvalid && ($random & 3) != 0) begin
        s_tvalid = 1; s_tdata = x[sent]; s_tlast = (sent == N - 1);
      end
      @(posedge clk);
      if (s_tvalid && s_tready) begin
        sent = sent + 1;
        @(negedge clk); s_tvalid = 0; s_tlast = 0;
      end
    end
  end

  always @(negedge clk) m_tready <= ($random & 3) != 0;

  always @(posedge clk) if (rstn && m_tvalid && m_tready) begin
    acc = 0;
    for (k = 0; k < NUM_TAPS; k = k + 1)
      if (got - k >= 0) acc = acc + coeff[k] * x[got - k];
    if ($signed(m_tdata) !== acc) errors = errors + 1;
    if (m_tlast !== (got == N - 1)) errors = errors + 1;
    got = got + 1;
    if (got == N) begin
      $display("TAPS=%0d samples=%0d errors=%0d %s", NUM_TAPS, got, errors, errors ? "FAIL" : "PASS");
      $finish;
    end
  end

  initial begin #200000; $display("FAIL: timeout, received %0d of %0d", got, N); $finish; end
endmodule
