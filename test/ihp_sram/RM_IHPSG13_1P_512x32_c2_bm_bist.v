/*
 * Behavioral simulation model for IHP RM_IHPSG13_1P_512x32_c2_bm_bist.
 * Models synchronous 1-port 512x32 read/write with bit-write mask A_BM.
 * SPDX-License-Identifier: Apache-2.0
 */

`timescale 1ns / 1ps

module RM_IHPSG13_1P_512x32_c2_bm_bist (
    input  wire        A_CLK,
    input  wire        A_MEN,
    input  wire        A_WEN,
    input  wire        A_REN,
    input  wire [ 8:0] A_ADDR,
    input  wire [31:0] A_DIN,
    input  wire        A_DLY,
    output reg  [31:0] A_DOUT,
    input  wire [31:0] A_BM,
    input  wire        A_BIST_CLK,
    input  wire        A_BIST_EN,
    input  wire        A_BIST_MEN,
    input  wire        A_BIST_WEN,
    input  wire        A_BIST_REN,
    input  wire [ 8:0] A_BIST_ADDR,
    input  wire [31:0] A_BIST_DIN,
    input  wire [31:0] A_BIST_BM
);

  reg [31:0] mem [0:511];
  integer idx;
  initial begin
    A_DOUT = 32'd0;
    for (idx = 0; idx < 512; idx = idx + 1) begin
      mem[idx] = 32'd0;
    end
  end

  always @(posedge A_CLK) begin
    if (A_MEN) begin
      if (A_WEN) begin
        mem[A_ADDR] <= (mem[A_ADDR] & ~A_BM) | (A_DIN & A_BM);
      end
      if (A_REN) begin
        A_DOUT <= mem[A_ADDR];
      end
    end
  end

endmodule
