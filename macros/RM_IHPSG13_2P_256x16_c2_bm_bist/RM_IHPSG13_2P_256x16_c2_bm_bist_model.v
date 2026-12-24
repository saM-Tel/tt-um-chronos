// 256 words of 16 bits, with two ports, each with a clock of its own. Written by chip after IHP's own model.
// At a rising edge of A_CLK with A_MEN = 1:
//   A_WEN = 1 writes A_DIN to A_ADDR, but only the bits where A_BM is 1.
//   A_REN = 1 reads A_ADDR. A_DOUT shows it after the edge, and keeps it until the next read.
//   With both at 1, A_DOUT shows the word as it is after the write.
// A_DLY has to be 1. All A_BIST pins have to be 0.
// After power-up every word is unknown, and there is no reset for them.
// Port B is the same with B_. If both ports use one address and one of them writes, the other one must not read it.
module RM_IHPSG13_2P_256x16_c2_bm_bist (
    input [15:0] A_DIN,
    input [15:0] A_BIST_DIN,
    input [15:0] A_BM,
    input [15:0] A_BIST_BM,
    output [15:0] A_DOUT,
    input [15:0] B_DIN,
    input [15:0] B_BIST_DIN,
    input [15:0] B_BM,
    input [15:0] B_BIST_BM,
    output [15:0] B_DOUT,
    input [7:0] A_ADDR,
    input [7:0] A_BIST_ADDR,
    input [7:0] B_ADDR,
    input [7:0] B_BIST_ADDR,
    input A_CLK,
    input A_REN,
    input A_WEN,
    input A_MEN,
    input A_DLY,
    input B_CLK,
    input B_REN,
    input B_WEN,
    input B_MEN,
    input B_DLY,
    input A_BIST_EN,
    input A_BIST_CLK,
    input A_BIST_REN,
    input A_BIST_WEN,
    input A_BIST_MEN,
    input B_BIST_EN,
    input B_BIST_CLK,
    input B_BIST_REN,
    input B_BIST_WEN,
    input B_BIST_MEN
);
  reg [15:0] mem [0:255];

  reg [15:0] A_out;
  wire [15:0] A_new = (mem[A_ADDR] & ~A_BM) | (A_DIN & A_BM);
  assign A_DOUT = A_out;
  always @(posedge A_CLK) if (A_MEN) begin
    if (A_WEN) mem[A_ADDR] <= A_new;
    if (A_REN) A_out <= A_WEN ? A_new : mem[A_ADDR];
  end
`ifndef SYNTHESIS
  always @(posedge A_CLK) if (A_MEN && A_DLY !== 1'b1) $display("ERROR A_DLY of a memory has to be 1");
`endif

  reg [15:0] B_out;
  wire [15:0] B_new = (mem[B_ADDR] & ~B_BM) | (B_DIN & B_BM);
  assign B_DOUT = B_out;
  always @(posedge B_CLK) if (B_MEN) begin
    if (B_WEN) mem[B_ADDR] <= B_new;
    if (B_REN) B_out <= B_WEN ? B_new : mem[B_ADDR];
  end
`ifndef SYNTHESIS
  always @(posedge B_CLK) if (B_MEN && B_DLY !== 1'b1) $display("ERROR B_DLY of a memory has to be 1");
`endif
endmodule
