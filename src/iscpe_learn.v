/*
 * Pure-hardware In-Situ Protocol Inference Engine (LEARN).
 * Matches model/learn_unit.py cycle-for-cycle (0 dividers, 0 multipliers, 100% posedge).
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module iscpe_learn (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,

    input  wire [18:0] pins_in_sync,

    // CSR write interface (unit == 4)
    input  wire        csr_wr,
    input  wire [ 2:0] csr_id,
    input  wire [15:0] csr_imm16,

    // START_LEARN strobe
    input  wire        start_learn,
    input  wire [ 4:0] start_pin1,
    input  wire [ 4:0] start_pin2,
    input  wire [ 3:0] start_nframes,

    // Inferred outputs
    output wire        learn_done_lvl,
    output reg         ev_learn_done,
    output reg  [15:0] t_min,
    output reg         idle_lvl,
    output reg  [ 5:0] learned_len,
    output wire [31:0] static_mask,
    output wire [31:0] static_val,
    output reg  [15:0] resp_delay
);

  localparam [1:0] ST_IDLE    = 2'd0;
  localparam [1:0] ST_CAL     = 2'd1;
  localparam [1:0] ST_CAPTURE = 2'd2;
  localparam [1:0] ST_DONE    = 2'd3;

  localparam [4:0] PIN_NONE = 5'd31;

  // Config registers
  reg [ 4:0] pin_primary;
  reg [ 4:0] pin_secondary;
  reg [ 3:0] glitch_min;
  reg [ 5:0] cal_edges_target;
  reg [ 3:0] eop_mult;
  reg [ 3:0] target_frames;
  reg [ 1:0] trailing_idle_bits;

  // State
  reg [ 1:0] state;
  reg [15:0] bin_w [0:3];
  reg [ 3:0] bin_c [0:3];

  reg [31:0] acc_and;
  reg [31:0] acc_or;
  reg [ 3:0] frames_captured;

  reg [ 2:0] deglitch_sr;
  reg        clean_sig;
  reg [ 2:0] deglitch_sr2;
  reg        clean_sig2;
  reg        prev_in;
  reg        prev_in2;
  // CAL and CAPTURE share one timer. Maximum idle gap is 65535 << 4.
  // Count from one so the current pulse width is available directly at Q.
  reg [19:0] elapsed;
  reg [ 5:0] valid_pulses;

  reg        in_frame;
  reg [15:0] sample_timer;
  reg [ 5:0] bit_idx;
  reg [ 5:0] last_active_bit;
  reg [31:0] cur_frame;
  reg [ 2:0] maj_buf;

  assign learn_done_lvl = (state == ST_DONE);

  wire [31:0] fmask = (learned_len == 6'd0)  ? 32'd0 :
                      (learned_len >= 6'd32) ? 32'hFFFF_FFFF :
                      ((32'h1 << learned_len) - 32'h1);
  assign static_mask = (~(acc_and ^ acc_or)) & fmask;
  assign static_val  = acc_and & fmask;

  wire raw_sig  = (pin_primary   < 5'd19) ? pins_in_sync[pin_primary]   : 1'b1;
  wire raw_sig2 = (pin_secondary < 5'd19) ? pins_in_sync[pin_secondary] : 1'b1;

  wire [2:0] next_deg1 = {deglitch_sr[1:0], raw_sig};
  wire [2:0] next_deg2 = {deglitch_sr2[1:0], raw_sig2};
  wire sig1 = (next_deg1 == 3'b111) ? 1'b1 : (next_deg1 == 3'b000) ? 1'b0 : clean_sig;
  wire sig2 = (next_deg2 == 3'b111) ? 1'b1 : (next_deg2 == 3'b000) ? 1'b0 : clean_sig2;
  wire edge1 = (sig1 != prev_in);
  wire edge2 = (sig2 != prev_in2);

  // Best confirmed t_min from 4 bins
  reg [15:0] cand_t_min;
  integer bi;
  always @(*) begin
    cand_t_min = 16'd0;
    for (bi = 0; bi < 4; bi = bi + 1) begin
      if (bin_c[bi] >= 4'd2) begin
        if ((cand_t_min == 16'd0) || (bin_w[bi] < cand_t_min)) begin
          cand_t_min = bin_w[bi];
        end
      end
    end
  end

  wire [19:0] elapsed_next = (&elapsed) ? elapsed : elapsed + 20'd1;
  wire [15:0] pulse_w_now = elapsed[15:0];

  // 4-bin histogram insertion combinational helper
  reg [1:0]  ins_action; // 0=none, 1=update, 2=insert_empty, 3=replace_worst
  reg [1:0]  ins_idx;
  reg [15:0] tol_i;
  reg [15:0] diff_i;
  reg [15:0] worst_w;
  reg        found_match;
  reg        found_empty;
  reg        found_worst;
  integer    hi;

  always @(*) begin
    ins_action  = 2'd0;
    ins_idx     = 2'd0;
    found_match = 1'b0;
    found_empty = 1'b0;
    found_worst = 1'b0;
    worst_w     = 16'd0;
    tol_i       = 16'd0;
    diff_i      = 16'd0;

    for (hi = 0; hi < 4; hi = hi + 1) begin
      if (!found_match && (bin_c[hi] > 4'd0)) begin
        tol_i  = (bin_w[hi][15:3] == 13'd0) ? 16'd1 : {3'd0, bin_w[hi][15:3]};
        diff_i = (pulse_w_now >= bin_w[hi]) ? (pulse_w_now - bin_w[hi]) : (bin_w[hi] - pulse_w_now);
        if (diff_i <= tol_i) begin
          found_match = 1'b1;
          ins_action  = 2'd1;
          ins_idx     = hi[1:0];
        end
      end
    end
    if (!found_match) begin
      for (hi = 0; hi < 4; hi = hi + 1) begin
        if (!found_empty && (bin_c[hi] == 4'd0)) begin
          found_empty = 1'b1;
          ins_action  = 2'd2;
          ins_idx     = hi[1:0];
        end
      end
    end
    if (!found_match && !found_empty) begin
      for (hi = 0; hi < 4; hi = hi + 1) begin
        if ((bin_c[hi] == 4'd1) && (bin_w[hi] > pulse_w_now)) begin
          if (!found_worst || (bin_w[hi] > worst_w)) begin
            found_worst = 1'b1;
            worst_w     = bin_w[hi];
            ins_action  = 2'd3;
            ins_idx     = hi[1:0];
          end
        end
      end
    end
  end

  // Multiplier-free power-of-2 shift for EOP gap detection
  wire [ 2:0] eop_sh      = (eop_mult <= 4'd2) ? 3'd1 :
                            (eop_mult <= 4'd4) ? 3'd2 :
                            (eop_mult <= 4'd8) ? 3'd3 : 3'd4;
  wire [19:0] eop_gap_cal = {4'd0, cand_t_min} << eop_sh;
  wire [19:0] eop_gap_cap = {4'd0, t_min} << eop_sh;
  wire [15:0] half_t      = (t_min[15:1] == 15'd0) ? 16'd1 : {1'b0, t_min[15:1]};
  wire [ 2:0] next_maj    = {maj_buf[1:0], sig1};
  wire        maj_bit     = (next_maj[0] & next_maj[1]) | (next_maj[0] & next_maj[2]) | (next_maj[1] & next_maj[2]);

  wire        do_sample   = (sample_timer == half_t) && (bit_idx < 6'd32);
  wire [ 5:0] bit_idx_p1  = do_sample ? (bit_idx + 6'd1) : bit_idx;
  wire [ 5:0] last_act_nx = (do_sample && (maj_bit != idle_lvl)) ? bit_idx : last_active_bit;
  wire [19:0] since_nx    = edge1 ? 20'd0 : elapsed;
  wire        eof_now     = ((sig1 == idle_lvl) && (since_nx >= eop_gap_cap)) || (bit_idx >= 6'd32);

  wire [ 6:0] eff_raw     = {1'b0, last_act_nx} + 7'd1 + {5'd0, trailing_idle_bits};
  wire [ 5:0] eff_cap32   = (eff_raw > 7'd32) ? 6'd32 : eff_raw[5:0];
  wire [ 5:0] eff_len     = (eff_cap32 > bit_idx_p1) ? bit_idx_p1 : eff_cap32;

  // Compute the averages while the histogram selects the matching bin.
  wire [16:0] avg_sum [0:3];
  genvar b;
  generate
    for (b = 0; b < 4; b = b + 1) begin : gen_avg
      assign avg_sum[b] = {1'b0, bin_w[b]} + {1'b0, pulse_w_now};
    end
  endgenerate

  wire        s_init1     = (start_pin1 < 5'd19) ? pins_in_sync[start_pin1] : 1'b1;
  wire        s_init2     = (start_pin2 < 5'd19) ? pins_in_sync[start_pin2] : 1'b1;

  integer k;
  always @(posedge clk) begin
    if (!rst_n || soft_rst) begin
      pin_primary        <= 5'd8;
      pin_secondary      <= PIN_NONE;
      glitch_min         <= 4'd3;
      cal_edges_target   <= 6'd16;
      eop_mult           <= 4'd4;
      target_frames      <= 4'd4;
      trailing_idle_bits <= 2'd1;

      state              <= ST_IDLE;
      for (k = 0; k < 4; k = k + 1) begin
        bin_w[k] <= 16'd0;
        bin_c[k] <= 4'd0;
      end
      t_min              <= 16'd0;
      idle_lvl           <= 1'b1;
      learned_len        <= 6'd0;
      acc_and            <= 32'hFFFF_FFFF;
      acc_or             <= 32'd0;
      resp_delay         <= 16'd0;
      frames_captured    <= 4'd0;

      deglitch_sr        <= 3'b111;
      clean_sig          <= 1'b1;
      deglitch_sr2       <= 3'b111;
      clean_sig2         <= 1'b1;
      prev_in            <= 1'b1;
      prev_in2           <= 1'b1;
      valid_pulses       <= 6'd0;

      in_frame           <= 1'b0;
      sample_timer       <= 16'd0;
      elapsed            <= 20'd1;
      bit_idx            <= 6'd0;
      last_active_bit    <= 6'd0;
      cur_frame          <= 32'd0;
      maj_buf            <= 3'd0;
      ev_learn_done      <= 1'b0;
    end else begin
      ev_learn_done <= 1'b0;

      if (csr_wr) begin
        case (csr_id)
          3'd0: pin_primary        <= csr_imm16[4:0];
          3'd1: pin_secondary      <= csr_imm16[4:0];
          3'd2: glitch_min         <= csr_imm16[3:0];
          3'd3: cal_edges_target   <= csr_imm16[5:0];
          3'd4: eop_mult           <= csr_imm16[3:0];
          3'd5: target_frames      <= csr_imm16[3:0];
          3'd6: trailing_idle_bits <= csr_imm16[1:0];
          default: ;
        endcase
      end else if (start_learn) begin
        pin_primary     <= start_pin1;
        pin_secondary   <= start_pin2;
        target_frames   <= start_nframes;
        state           <= ST_CAL;
        for (k = 0; k < 4; k = k + 1) begin
          bin_w[k] <= 16'd0;
          bin_c[k] <= 4'd0;
        end
        t_min           <= 16'd0;
        idle_lvl        <= s_init1;
        deglitch_sr     <= s_init1 ? 3'b111 : 3'b000;
        clean_sig       <= s_init1;
        deglitch_sr2    <= s_init2 ? 3'b111 : 3'b000;
        clean_sig2      <= s_init2;
        learned_len     <= 6'd0;
        acc_and         <= 32'hFFFF_FFFF;
        acc_or          <= 32'd0;
        resp_delay      <= 16'd0;
        frames_captured <= 4'd0;
        prev_in         <= s_init1;
        prev_in2        <= s_init2;
        valid_pulses    <= 6'd0;
        in_frame        <= 1'b0;
        sample_timer    <= 16'd0;
        elapsed         <= 20'd1;
        bit_idx         <= 6'd0;
        last_active_bit <= 6'd0;
        cur_frame       <= 32'd0;
        maj_buf         <= 3'd0;
      end else if ((state == ST_CAL) || (state == ST_CAPTURE)) begin
        deglitch_sr  <= next_deg1;
        clean_sig    <= sig1;
        deglitch_sr2 <= next_deg2;
        clean_sig2   <= sig2;
        prev_in      <= sig1;
        prev_in2     <= sig2;

        if ((state == ST_CAPTURE) && (pin_secondary != PIN_NONE) && (resp_delay == 16'd0)) begin
          if (edge2 && in_frame && (sig1 == idle_lvl) && (elapsed > 20'd1)) begin
            resp_delay <= (|elapsed[19:16]) ? 16'hffff : elapsed[15:0];
          end
        end

        if (state == ST_CAL) begin
          if (edge1) begin
            elapsed <= 20'd1;
            // Longer pulses cannot be represented in a histogram bin.
            if (!(|elapsed[19:16]) && (pulse_w_now >= {12'd0, glitch_min})) begin
              if (valid_pulses < 6'd63) begin
                valid_pulses <= valid_pulses + 6'd1;
              end
              if (ins_action == 2'd1) begin
                for (k = 0; k < 4; k = k + 1) begin
                  if (ins_idx == k[1:0]) bin_w[k] <= avg_sum[k][16:1];
                end
                if (bin_c[ins_idx] < 4'd15) begin
                  bin_c[ins_idx] <= bin_c[ins_idx] + 4'd1;
                end
              end else if ((ins_action == 2'd2) || (ins_action == 2'd3)) begin
                bin_w[ins_idx] <= pulse_w_now;
                bin_c[ins_idx] <= 4'd1;
              end
            end
          end else begin
            if ((cand_t_min > 16'd0) && (valid_pulses >= cal_edges_target) && (elapsed >= eop_gap_cal)) begin
              t_min      <= cand_t_min;
              idle_lvl   <= sig1;
              state      <= ST_CAPTURE;
              in_frame   <= 1'b0;
              elapsed    <= 20'd1;
            end else begin
              elapsed <= elapsed_next;
            end
          end
        end else begin
          // ST_CAPTURE
          maj_buf <= next_maj;
          if (!in_frame) begin
            if (edge1 && (sig1 != idle_lvl)) begin
              in_frame        <= 1'b1;
              sample_timer    <= 16'd0;
              elapsed         <= 20'd1;
              bit_idx         <= 6'd0;
              last_active_bit <= 6'd0;
              cur_frame       <= idle_lvl ? 32'hFFFF_FFFF : 32'd0;
            end
          end else begin
            elapsed <= edge1 ? 20'd1 : elapsed_next;
            if (do_sample) begin
              cur_frame[bit_idx[4:0]] <= maj_bit;
              last_active_bit         <= last_act_nx;
              bit_idx                 <= bit_idx_p1;
            end

            if ((sample_timer + 16'd1) >= t_min) begin
              sample_timer <= 16'd0;
            end else begin
              sample_timer <= sample_timer + 16'd1;
            end

            if (eof_now) begin
              in_frame <= 1'b0;
              if (eff_len > 6'd0) begin
                if (eff_len > learned_len) begin
                  learned_len <= eff_len;
                end
                acc_and         <= acc_and & cur_frame;
                acc_or          <= acc_or  | cur_frame;
                frames_captured <= frames_captured + 4'd1;
                if ((frames_captured + 4'd1) >= target_frames) begin
                  state         <= ST_DONE;
                  ev_learn_done <= 1'b1;
                end
              end
            end
          end
        end
      end
    end
  end

endmodule

`default_nettype wire
