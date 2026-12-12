/*
 * Programmable 1-to-32-bit nibble-serial (4 bits/cycle) CRC / LFSR engine.
 * Matches model/crc_unit.py cycle-for-cycle.
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module iscpe_crc (
    input  wire        clk,
    input  wire        rst_n,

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
  reg [31:0] crc_reg;

  reg [ 5:0] bits_left;
  reg [31:0] feed_buf;

  wire [ 5:0] width_m1   = width - 6'd1;
  wire [ 4:0] msb_idx    = width_m1[4:0];
  wire [31:0] width_mask = (width == 6'd32) ? 32'hFFFF_FFFF :
                           (width == 6'd0)  ? 32'h0000_0001 :
                           ((32'h1 << width) - 32'h1);

  // Reflect crc_reg if ref_out
  reg [31:0] refl_reg;
  integer r_i;
  always @(*) begin
    refl_reg = 32'd0;
    for (r_i = 0; r_i < 32; r_i = r_i + 1) begin
      if (r_i[5:0] < width) begin
        if (crc_reg[r_i[4:0]]) begin
          refl_reg[msb_idx - r_i[4:0]] = 1'b1;
        end
      end
    end
  end

  wire [31:0] masked_val = (ref_out ? refl_reg : crc_reg) & width_mask;
  assign crc_out = (masked_val ^ xor_out) & width_mask;

  // Combinational 4-bit nibble step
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
        msb      = next_crc[msb_idx];
        next_crc = {next_crc[30:0], 1'b0} & width_mask;
        if (msb ^ in_bit) begin
          next_crc = next_crc ^ (poly & width_mask);
        end
      end
    end
  end

  wire [31:0] wr32_val = csr_full32 ? csr_wdata32 :
                         (csr_hi ? {csr_imm16, (csr_id == 2'd1 ? poly[15:0] :
                                                csr_id == 2'd2 ? init[15:0] :
                                                                 xor_out[15:0])}
                                 : {16'd0, csr_imm16});

  always @(posedge clk) begin
    if (!rst_n) begin
      width     <= 6'd16;
      poly      <= 32'h0000_1021;
      init      <= 32'h0000_FFFF;
      xor_out   <= 32'h0000_0000;
      ref_in    <= 1'b0;
      ref_out   <= 1'b0;
      crc_reg   <= 32'h0000_FFFF;
      busy      <= 1'b0;
      bits_left <= 6'd0;
      feed_buf  <= 32'd0;
    end else begin
      if (csr_wr) begin
        case (csr_id)
          2'd0: begin
            width   <= (csr_imm16[5:0] == 6'd0) ? 6'd1 :
                       (csr_imm16[5:0] > 6'd32) ? 6'd32 : csr_imm16[5:0];
            ref_in  <= csr_imm16[6];
            ref_out <= csr_imm16[7];
            crc_reg <= init & ((csr_imm16[5:0] >= 6'd32) ? 32'hFFFF_FFFF :
                               ((32'h1 << ((csr_imm16[5:0] == 6'd0) ? 6'd1 : csr_imm16[5:0])) - 32'h1));
            busy    <= 1'b0;
          end
          2'd1: poly    <= wr32_val;
          2'd2: begin
            init    <= wr32_val;
            crc_reg <= wr32_val & width_mask;
            busy    <= 1'b0;
          end
          2'd3: xor_out <= wr32_val;
        endcase
      end else if (feed_start) begin
        if (feed_nbits == 6'd0) begin
          busy      <= 1'b0;
          bits_left <= 6'd0;
        end else begin
          busy      <= 1'b1;
          bits_left <= (feed_nbits > 6'd32) ? 6'd32 : feed_nbits;
          feed_buf  <= ref_in ? feed_data : (feed_data << (6'd32 - ((feed_nbits > 6'd32) ? 6'd32 : feed_nbits)));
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
