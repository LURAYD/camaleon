/*
 * Programmable 1-to-32-bit nibble-serial (4 bits/cycle) MSB-aligned CRC / LFSR engine.
 * Eliminates dynamic bit-reversal crossbars and variable-index taps for O(W) gate count.
 * Matches model/crc_unit.py cycle-for-cycle.
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module iscpe_crc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,

    // CSR write interface
    input  wire        csr_wr,
    input  wire [ 1:0] csr_id,     // 0: width_flags, 1: poly, 2: init, 3: xor_out
    input  wire        csr_hi,     // 1 = write upper 16 bits, 0 = lower 16 bits
    input  wire        csr_full32, // 1 = write full 32 bits from csr_wdata32
    input  wire [15:0] csr_imm16,
    input  wire [31:0] csr_wdata32,

    // Feed trigger
    input  wire        feed_start,
    input  wire [31:0] feed_data,
    input  wire [ 5:0] feed_nbits,

    output reg         busy,
    output wire [31:0] crc_out
);

  reg [ 5:0] width;
  reg [31:0] poly;
  reg [31:0] init;
  reg [31:0] xor_out;
  reg        ref_in;
  reg        ref_out;
  reg [31:0] crc_reg;  // MSB-aligned to bit 31

  reg [ 5:0] bits_left;
  reg [31:0] feed_buf;

  wire [ 5:0] sh_up      = 6'd32 - width;
  wire [31:0] width_mask = (width >= 6'd32) ? 32'hFFFF_FFFF :
                           (width == 6'd0)  ? 32'h0000_0001 :
                           ((32'h1 << width) - 32'h1);
  wire [31:0] poly_al    = poly << sh_up;

  // Zero-gate wire reversal: since crc_reg is MSB-aligned to bit 31 with
  // lower sh_up bits guaranteed zero, reversing all 32 wires places the
  // reflected W-bit CRC directly in bits [width-1:0]!
  wire [31:0] rev_crc;
  genvar gi;
  generate
    for (gi = 0; gi < 32; gi = gi + 1) begin : gen_rev
      assign rev_crc[gi] = crc_reg[31 - gi];
    end
  endgenerate

  wire [31:0] shifted_crc = ref_out ? rev_crc : (crc_reg >> sh_up);
  assign crc_out = (shifted_crc ^ xor_out) & width_mask;

  // Combinational 4-bit nibble step (fixed bit-31 MSB tap, zero dynamic muxes)
  reg [31:0] next_crc;
  reg [31:0] next_buf;
  reg [ 2:0] step_n;
  integer k;
  reg        in_bit;
  reg        msb;

  always @(*) begin
    next_crc = crc_reg;
    next_buf = feed_buf;
    step_n   = (bits_left >= 6'd4) ? 3'd4 : bits_left[2:0];
    in_bit   = 1'b0;
    msb      = 1'b0;
    for (k = 0; k < 4; k = k + 1) begin
      if (k[2:0] < step_n) begin
        if (ref_in) begin
          in_bit   = next_buf[0];
          next_buf = {1'b0, next_buf[31:1]};
        end else begin
          in_bit   = next_buf[31];
          next_buf = {next_buf[30:0], 1'b0};
        end
        msb      = next_crc[31];
        next_crc = {next_crc[30:0], 1'b0};
        if (msb ^ in_bit) begin
          next_crc = next_crc ^ poly_al;
        end
      end
    end
  end

  wire [31:0] wr32_val = csr_full32 ? csr_wdata32 :
                         (csr_hi ? {csr_imm16, (csr_id == 2'd1 ? poly[15:0] :
                                                csr_id == 2'd2 ? init[15:0] :
                                                                 xor_out[15:0])}
                                 : {16'd0, csr_imm16});

  wire [ 5:0] cfg_w  = (wr32_val[5:0] == 6'd0)  ? 6'd1  :
                       (wr32_val[5:0] >  6'd32) ? 6'd32 : wr32_val[5:0];
  wire [ 5:0] cfg_sh = 6'd32 - cfg_w;
  wire [ 5:0] cap_nb = (feed_nbits > 6'd32) ? 6'd32 : feed_nbits;

  always @(posedge clk) begin
    if (!rst_n || soft_rst) begin
      width     <= 6'd16;
      poly      <= 32'h0000_1021;
      init      <= 32'h0000_FFFF;
      xor_out   <= 32'h0000_0000;
      ref_in    <= 1'b0;
      ref_out   <= 1'b0;
      crc_reg   <= 32'hFFFF_0000;
      busy      <= 1'b0;
      bits_left <= 6'd0;
      feed_buf  <= 32'd0;
    end else begin
      if (csr_wr) begin
        case (csr_id)
          2'd0: begin
            width     <= cfg_w;
            ref_in    <= wr32_val[6];
            ref_out   <= wr32_val[7];
            crc_reg   <= init << cfg_sh;
            busy      <= 1'b0;
            bits_left <= 6'd0;
          end
          2'd1: poly <= wr32_val;
          2'd2: begin
            init      <= wr32_val;
            crc_reg   <= wr32_val << sh_up;
            busy      <= 1'b0;
            bits_left <= 6'd0;
          end
          2'd3: xor_out <= wr32_val;
        endcase
      end else if (feed_start) begin
        if (feed_nbits == 6'd0) begin
          busy      <= 1'b0;
          bits_left <= 6'd0;
        end else begin
          busy      <= 1'b1;
          bits_left <= cap_nb;
          feed_buf  <= ref_in ? feed_data : (feed_data << (6'd32 - cap_nb));
        end
      end else if (busy) begin
        crc_reg   <= next_crc;
        feed_buf  <= next_buf;
        bits_left <= bits_left - {3'd0, step_n};
        if (bits_left <= 6'd4) begin
          busy <= 1'b0;
        end
      end
    end
  end

endmodule

`default_nettype wire
