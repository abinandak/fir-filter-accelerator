// fir_datapath.v
// Fully pipelined, power-of-2-tap FIR filter core.
// Structure: tapped delay line -> per-tap multiply (pipelined, DSP-inferred)
//         -> GENERIC generated adder tree (pipelined) -> output register
// Throughput: 1 sample in, 1 result out, per clock once the pipeline is full.
// Latency : 2 + log2(NUM_TAPS) pipeline stages (mult stage + tree levels +
//         output register), tracked exactly by PIPE_DEPTH below.
//
// NUM_TAPS must be a power of 2 (8, 16, 32, ...) since the adder tree halves
// the number of partial sums at every level until exactly one remains.
// ====================================================================
module fir_datapath #(
     parameter integer NUM_TAPS       = 16,
     parameter integer DATA_WIDTH = 8,
     parameter integer COEFF_WIDTH = 8,
     parameter integer ACC_WIDTH = 24
)(
     input wire                   clk,
     input wire                   rstn,
     input wire [NUM_TAPS*COEFF_WIDTH-1:0]               coeff_flat,
     // AXI-Stream-like input handshake
     input wire                   s_valid,
     output wire                   s_ready,
     input wire signed [DATA_WIDTH-1:0]           s_data,
     input wire                   s_last,
     // AXI-Stream-like output handshake
     output reg                           m_valid,
     input wire                           m_ready,
     output reg signed [ACC_WIDTH-1:0]                     m_data,
     output reg                           m_last
);
     // We accept a new sample whenever the output stage is not stalled
     // (output stage stalls only if m_valid=1 and m_ready=0).
     wire pipe_en = m_ready | ~m_valid;
     assign s_ready = m_ready | ~m_valid;
     // ---------------------------------------------------------------------
     // Re-slice the flat coefficient bus into an internal array for
     // readability in the MAC stage below.
     // ---------------------------------------------------------------------
     wire signed [COEFF_WIDTH-1:0] coeff [0:NUM_TAPS-1];
     genvar gc;
     generate
        for (gc = 0; gc < NUM_TAPS; gc = gc + 1) begin : COEFF_SLICE
           assign coeff[gc] = coeff_flat[(gc+1)*COEFF_WIDTH-1 -: COEFF_WIDTH];
        end
     endgenerate
     // ---------------------------------------------------------------------
     // Stage 0: Tapped delay line (shift register of input samples)
     // ---------------------------------------------------------------------
     reg signed [DATA_WIDTH-1:0] shift_reg [0:NUM_TAPS-1];
integer i;
always @(posedge clk) begin
   if (!rstn) begin
      for (i = 0; i < NUM_TAPS; i = i + 1)
         shift_reg[i] <= {DATA_WIDTH{1'b0}};
   end else if (s_valid && pipe_en) begin
      shift_reg[0] <= s_data;
      for (i = 1; i < NUM_TAPS; i = i + 1)
         shift_reg[i] <= shift_reg[i-1];
   end
end
// ---------------------------------------------------------------------
// Stage 1: Multiply (registered -> infers DSP48 multiplier register)
// ---------------------------------------------------------------------
reg signed [DATA_WIDTH+COEFF_WIDTH-1:0] mult_stage [0:NUM_TAPS-1];
always @(posedge clk) begin
   if (!rstn) begin
      for (i = 0; i < NUM_TAPS; i = i + 1)
         mult_stage[i] <= {(DATA_WIDTH+COEFF_WIDTH){1'b0}};
   end else if (pipe_en) begin
      for (i = 0; i < NUM_TAPS; i = i + 1)
         mult_stage[i] <= shift_reg[i] * coeff[i];
   end
end
// ---------------------------------------------------------------------
// Stage 2: GENERIC pipelined adder tree.
//
// TREE_LEVELS = log2(NUM_TAPS): for 8 taps -> 3 levels (matches the
// original addA/addB/addC structure exactly); for 16 taps -> 4 levels;
// for 32 taps -> 5 levels. Each level halves the number of partial
// sums, registered every level for pipelining.
//
// tree[0][idx]          = mult_stage[2*idx] + mult_stage[2*idx+1]
// tree[lvl][idx], lvl>0     = tree[lvl-1][2*idx] + tree[lvl-1][2*idx+1]
// Final result          = tree[TREE_LEVELS-1][0]
// ---------------------------------------------------------------------
localparam integer TREE_LEVELS = $clog2(NUM_TAPS);
// tree[lvl] holds (NUM_TAPS >> (lvl+1)) entries; sized generously to
// NUM_TAPS/2 so the same 2D array declaration works for every level
// (unused upper indices at deeper levels are simply never written).
reg signed [ACC_WIDTH-1:0] tree [0:TREE_LEVELS-1][0:(NUM_TAPS/2)-1];
integer j;
genvar lvl, idx;
generate
     for (lvl = 0; lvl < TREE_LEVELS; lvl = lvl + 1) begin : LEVEL
       localparam integer LEVEL_WIDTH = NUM_TAPS >> (lvl + 1);
       always @(posedge clk) begin
         if (!rstn) begin
             for (j = 0; j < LEVEL_WIDTH; j = j + 1)
               tree[lvl][j] <= {ACC_WIDTH{1'b0}};
         end else if (pipe_en) begin
             for (j = 0; j < LEVEL_WIDTH; j = j + 1) begin
                 if (lvl == 0)
                   tree[lvl][j] <= mult_stage[2*j] + mult_stage[2*j+1];
                 else
                   tree[lvl][j] <= tree[lvl-1][2*j] + tree[lvl-1][2*j+1];
             end
           end
       end
     end
endgenerate
wire signed [ACC_WIDTH-1:0] addC = tree[TREE_LEVELS-1][0];
// ---------------------------------------------------------------------
// Output register stage
// ---------------------------------------------------------------------
always @(posedge clk) begin
     if (!rstn) m_data <= {ACC_WIDTH{1'b0}};
     else if (pipe_en) m_data <= addC;
end
// ---------------------------------------------------------------------
// Valid / Last shift chain - tracks s_valid through every pipeline stage
// so m_valid asserts exactly when m_data corresponds to a real input.
//
// PIPE_DEPTH = mult stage (1) + tree levels (TREE_LEVELS) + output reg (1)
// 8 taps -> 1 + 3 + 1 = 5 (matches the original fixed value exactly)
// 16 taps -> 1 + 4 + 1 = 6
// 32 taps -> 1 + 5 + 1 = 7
  // ---------------------------------------------------------------------
  localparam PIPE_DEPTH = 2 + TREE_LEVELS;
  reg [PIPE_DEPTH-1:0] valid_chain;
  reg [PIPE_DEPTH-1:0] last_chain;
  always @(posedge clk) begin
     if (!rstn) begin
        valid_chain <= {PIPE_DEPTH{1'b0}};
        last_chain <= {PIPE_DEPTH{1'b0}};
     end else if (pipe_en) begin
        valid_chain <= {valid_chain[PIPE_DEPTH-2:0], s_valid};
        last_chain <= {last_chain[PIPE_DEPTH-2:0], s_last};
     end
  end
  always @(posedge clk) begin
     if (!rstn) begin
        m_valid <= 1'b0;
        m_last <= 1'b0;
     end else if (pipe_en) begin
        m_valid <= valid_chain[PIPE_DEPTH-1];
        m_last <= last_chain[PIPE_DEPTH-1];
     end
  end
endmodule
