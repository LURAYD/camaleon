/*
 * Wrapper for 1x IHP RM_IHPSG13_1P_512x32_c2_bm_bist single-port 512x32 SRAM.
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module iscpe_sram (
    input  wire        clk,
    input  wire        men,
    input  wire        wen,
    input  wire        ren,
    input  wire [ 8:0] addr,
    input  wire [31:0] din,
    output wire [31:0] dout
);

  RM_IHPSG13_1P_512x32_c2_bm_bist ram_a (
      .A_CLK      (clk),
      .A_MEN      (men),
      .A_WEN      (wen),
      .A_REN      (ren),
      .A_ADDR     (addr),
      .A_DIN      (din),
      .A_DLY      (1'b1),
      .A_DOUT     (dout),
      .A_BM       (32'hFFFF_FFFF),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(9'd0),
      .A_BIST_DIN (32'd0),
      .A_BIST_BM  (32'd0)
  );

endmodule

`default_nettype wire
