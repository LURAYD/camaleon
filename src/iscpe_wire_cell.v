/*
 * Parameterized Structured Spatial Wire Cell (WC0/1: 32b+FUZZ+SHADOW, WC2/3: 16b).
 * 100% single-clock posedge synchronous. Matches model/wire_cell.py cycle-for-cycle:
 * - Combinational drive outputs registered once at top-level pads (zero last-bit truncation)
 * - Zero-dead-cycle double-buffered packet streaming via tx_shadow (HAS_SHADOW=1)
 * - Hardware Manchester IEEE 802.3 RX (+ mid-bit CDR phase lock) & USB NRZI RX (rx_enc)
 * - Bit stuffing (CSR 30): after N counted bits TX inserts, and RX removes and checks, a complement bit
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module iscpe_wire_cell #(
    parameter MAX_BITS   = 32,
    parameter HAS_FUZZ   = 1,
    parameter HAS_SHADOW = 1
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,

    // Synchronized 19 protocol input pins
    input  wire [18:0] pins_in_sync,

    // CSR write interface
    input  wire        csr_wr,
    input  wire [ 4:0] csr_id,
    input  wire        csr_hi,
    input  wire        csr_full32,
    input  wire [15:0] csr_imm16,
    input  wire [31:0] csr_wdata32,

    // 1-cycle APPLY_LEARN auto-configuration
    input  wire        apply_learn,
    input  wire [ 4:0] learn_tx_pin,
    input  wire [ 2:0] learn_mode,
    input  wire [15:0] learn_t_min,
    input  wire [ 5:0] learn_len,
    input  wire        learn_idle_lvl,
    input  wire [31:0] learn_static_val,
    input  wire [31:0] learn_static_mask,

    // Control strobes from Micro-FSM / Hardware Reflex Controller
    input  wire        cmd_start,
    input  wire        cmd_stop,
    input  wire        load_tx,
    input  wire [31:0] load_tx_data,

    // Streaming shadow backpressure status
    output wire        shadow_full,
    output wire        tx_ready,
    output wire        byte_match,
    output wire        affine_tx,
    input  wire        rx_consume,
    input  wire        rx_read_raw,
    output wire        rx_lost,

    // Combinational pin ownership & drive outputs (registered at top-level pad FFs)
    output wire        owns_data,
    output wire [ 4:0] out_data_pin,
    output reg         out_data,
    output reg         oe_data,

    output wire        owns_clk,
    output wire [ 4:0] out_clk_pin,
    output reg         out_clk,
    output reg         oe_clk,

    // Readback & event flags
    output wire [31:0] rx_raw,
    output wire [31:0] rx_payload,
    output reg  [ 5:0] mismatch_cnt,
    output reg         match_ok,
    output reg         ev_done,
    output reg         ev_match,
    output reg         ev_err,
    output reg         ev_edge
);

  localparam [2:0] WC_IDLE     = 3'd0;
  localparam [2:0] WC_TX       = 3'd1;
  localparam [2:0] WC_RX       = 3'd2;
  localparam [2:0] WC_DUPLEX   = 3'd3;
  localparam [2:0] WC_TX_MIMIC = 3'd4;
  localparam [2:0] WC_RX_MATCH = 3'd5;

  localparam [1:0] CLK_INTERNAL         = 2'd0;
  localparam [1:0] CLK_EXT_RISING       = 2'd1;
  localparam [1:0] CLK_EXT_FALLING      = 2'd2;
  localparam [1:0] CLK_INTERNAL_STRETCH = 2'd3;

  localparam [1:0] RX_START_IMMEDIATE = 2'd0;
  localparam [1:0] RX_START_FALLING   = 2'd1;
  localparam [1:0] RX_START_RISING    = 2'd2;

  localparam [1:0] RX_ENC_NRZ        = 2'd0;
  localparam [1:0] RX_ENC_MANCHESTER = 2'd1;
  localparam [1:0] RX_ENC_NRZI       = 2'd2;

  localparam [4:0] PIN_NONE = 5'd31;
  localparam IDX_W = (MAX_BITS > 16) ? 5 : 4;
  localparam [5:0] MAX_BITS_6 = MAX_BITS[5:0];
  localparam [MAX_BITS-1:0] BIT_ONE = {{(MAX_BITS-1){1'b0}}, 1'b1};

  // Keep the ISA read port at 32 bits and store only implemented bits.
  reg [MAX_BITS-1:0] rx_raw_q, rx_payload_q;
  assign rx_raw     = {{(32-MAX_BITS){1'b0}}, rx_raw_q};
  assign rx_payload = {{(32-MAX_BITS){1'b0}}, rx_payload_q};

  // Configuration registers
  reg [ 4:0] data_pin;
  reg [ 4:0] rx_pin;
  reg [ 4:0] clk_pin;
  reg        open_drain;
  reg        clk_open_drain;
  reg        clk_idle;
  reg        cpha;
  reg [ 2:0] mode;
  reg        bit_order;
  reg [15:0] period;
  reg [15:0] t_split0;
  reg [15:0] t_split1;
  reg [15:0] sample_offset;
  reg [ 1:0] clk_src;
  reg [ 1:0] rx_start_edge;
  reg [15:0] lut4;
  reg [ 5:0] frame_len;
  reg        idle_out;
  reg        drive_when_idle;

  reg [MAX_BITS-1:0] static_val;
  reg [MAX_BITS-1:0] static_mask;
  reg [ 5:0] err_tol;
  reg        fuzz_en;
  reg [ 4:0] fuzz_bit;
  reg        fuzz_invert;
  reg signed [7:0] fuzz_delta;
  reg        rx_maj_en;
  reg        rx_pwm_mode;
  reg        rx_pwm_inv;
  reg [ 1:0] rx_enc;
  reg [ 2:0] stuff_len;   // 0 = off, else run length that triggers a stuff bit
  reg        stuff_ones;  // 1 = count ones (USB, HDLC), 0 = count equal bits (CAN)

  // Runtime state
  reg        active;
  reg        armed;
  reg [MAX_BITS-1:0] tx_data;
  reg [MAX_BITS-1:0] tx_shadow;
  reg        tx_shadow_valid;
  reg [ 5:0] bit_idx;
  reg [ 4:0] payload_idx;
  reg [ 4:0] rx_pay_idx;
  reg [15:0] timer;
  reg        prev_bit;
  reg        state_ff;
  reg [ 1:0] rx_hist;
  reg        prev_rx_in;
  reg        prev_clk_in;
  reg        first_half_rx;
  reg        sampled_this_bit;
  reg        resynced_this_bit;
  reg        in_pulse;
  reg [ 1:0] stretch_wait_cnt;
  reg [ 2:0] run_cnt;
  reg        run_bit;
  reg        stuff_slot;   // current bit slot carries a stuff bit
  reg        slot_rx_q;    // last decoded RX bit of the slot

  wire _unused_wc = &{load_tx_data, learn_static_val, learn_static_mask, csr_wdata32, tx_shadow, tx_shadow_valid, 1'b0};

  assign out_data_pin = data_pin;
  assign out_clk_pin  = clk_pin;
  assign shadow_full  = (HAS_SHADOW != 0) ? (active && (tx_shadow_valid || load_tx)) : 1'b0;

  wire is_tx_mode = (mode == WC_TX) || (mode == WC_DUPLEX) || (mode == WC_TX_MIMIC);
  wire is_rx_mode = (mode == WC_RX) || (mode == WC_DUPLEX) || (mode == WC_RX_MATCH);
  wire is_rx_only = (mode == WC_RX) || (mode == WC_RX_MATCH);

  assign owns_data = (data_pin != PIN_NONE) && (active || drive_when_idle) && is_tx_mode;
  assign owns_clk  = (clk_pin  != PIN_NONE) && (active || drive_when_idle) &&
                     ((clk_src == CLK_INTERNAL) || (clk_src == CLK_INTERNAL_STRETCH));

  // Pin input selection + optional 3-FF majority filter
  wire raw_rx_in = (rx_pin  < 5'd19) ? pins_in_sync[rx_pin]  : 1'b1;
  wire clk_in    = (clk_pin < 5'd19) ? pins_in_sync[clk_pin] : 1'b0;
  wire maj3      = (raw_rx_in & rx_hist[0]) | (raw_rx_in & rx_hist[1]) | (rx_hist[0] & rx_hist[1]);
  wire rx_in     = rx_maj_en ? maj3 : raw_rx_in;

  wire rx_rising   = (!prev_rx_in) && rx_in;
  wire rx_falling  = prev_rx_in && (!rx_in);
  wire clk_rising  = (!prev_clk_in) && clk_in;
  wire clk_falling = prev_clk_in && (!clk_in);

  // Keep the address in step with bit_idx, including live CSR changes.
  // This keeps a subtractor off the TX / stuffing / shadow reload path.
  reg [5:0] logical_idx;
  wire [5:0] first_idx = bit_order ? (frame_len - 6'd1) : 6'd0;
  wire [4:0] lidx5 = logical_idx[4:0];
  wire [IDX_W-1:0] lidx_n = logical_idx[IDX_W-1:0];
  wire [IDX_W-1:0] pay_idx_n = payload_idx[IDX_W-1:0];

  // TX bit selection + FUZZ
  wire stat_mask_bit = (logical_idx < MAX_BITS_6) ? static_mask[lidx_n] : 1'b0;
  wire stat_val_bit  = (logical_idx < MAX_BITS_6) ? static_val[lidx_n]  : 1'b0;
  wire tx_data_bit   = (logical_idx < MAX_BITS_6) ? tx_data[lidx_n]     : 1'b0;
  wire tx_pay_bit    = ({1'b0, payload_idx} < MAX_BITS_6) ? tx_data[pay_idx_n] : 1'b0;

  wire raw_tx_base   = (mode == WC_TX_MIMIC) ? (stat_mask_bit ? stat_val_bit : tx_pay_bit) : tx_data_bit;
  wire stuff_val     = stuff_ones ? 1'b0 : ~run_bit;
  wire fuzz_hit      = (HAS_FUZZ != 0) && fuzz_en && (lidx5 == fuzz_bit) && !stuff_slot;
  wire raw_tx_bit    = stuff_slot ? stuff_val :
                       (fuzz_hit && fuzz_invert) ? ~raw_tx_base : raw_tx_base;

  // 65535 + 127 requires 18 signed bits before clipping to the timer range.
  wire signed [17:0] period_sum = $signed({2'b00, period}) + $signed({{10{fuzz_delta[7]}}, fuzz_delta});
  wire [15:0] eff_period = !fuzz_hit ? period :
                           (period_sum < 18'sd2) ? 16'd2 :
                           (period_sum > 18'sd65535) ? 16'hffff : period_sum[15:0];

  wire        cur_phase    = raw_tx_bit ? (timer >= t_split1) : (timer >= t_split0);
  wire [ 3:0] lut_idx_int  = {raw_tx_bit, prev_bit, cur_phase, state_ff};
  wire [ 3:0] lut_idx_ext  = {raw_tx_bit, prev_bit, 1'b0, state_ff};
  wire        line_val_int = lut4[lut_idx_int];
  wire        line_val_ext = lut4[lut_idx_ext];

  wire [15:0] cfg16    = csr_full32 ? csr_wdata32[15:0] : csr_imm16;
  wire [5:0] cfg_len   = (cfg16[5:0] == 6'd0) ? 6'd1 :
                         (cfg16[5:0] > MAX_BITS_6) ? MAX_BITS_6 : cfg16[5:0];
  wire [31:0] wr32_val = csr_full32 ? csr_wdata32 :
                         (csr_hi ? {csr_imm16, (csr_id == 5'd19 ? static_val[15:0] : static_mask[15:0])}
                                 : {16'd0, csr_imm16});
  wire _unused_wr32 = &{wr32_val, 1'b0};

  // Idle drive helper signals
  wire idle_out_data = open_drain ? 1'b0 : idle_out;
  wire idle_oe_data  = (drive_when_idle && is_tx_mode) ? (open_drain ? ~idle_out : 1'b1) : 1'b0;
  wire idle_out_clk  = clk_open_drain ? 1'b0 : clk_idle;
  wire idle_oe_clk   = (drive_when_idle && (clk_pin != PIN_NONE) &&
                        ((clk_src == CLK_INTERNAL) || (clk_src == CLK_INTERNAL_STRETCH)))
                       ? (clk_open_drain ? ~clk_idle : 1'b1) : 1'b0;

  wire clk_want_int = clk_idle ^ cur_phase;
  wire sample_edge  = (clk_src == CLK_EXT_RISING) ? clk_rising : clk_falling;
  wire shift_edge   = (clk_src == CLK_EXT_RISING) ? clk_falling : clk_rising;

  // Clock stretch stall detection
  wire stretch_check = (clk_src == CLK_INTERNAL_STRETCH) && (clk_pin != PIN_NONE) && clk_open_drain && clk_want_int;
  wire stalled_now   = stretch_check && (stretch_wait_cnt >= 2'd3) && (!clk_in);

  // Mid-bit Manchester CDR phase re-centering (±1 tick tolerance around t_split0)
  wire [15:0] cdr_diff   = (timer >= t_split0) ? (timer - t_split0) : (t_split0 - timer);
  wire        cdr_hit    = (rx_enc == RX_ENC_MANCHESTER) && is_rx_only && (rx_rising || rx_falling) &&
                           (!resynced_this_bit) && (t_split0 >= 16'd2) && (cdr_diff <= 16'd1);
  wire [15:0] next_timer = cdr_hit ? (t_split0 + 16'd1) : (timer + 16'd1);

  // Combinational pin drive (registered once in project.v pad_out/pad_oe)
  always @(*) begin
    if (!active) begin
      out_data = idle_out_data;
      oe_data  = idle_oe_data;
      out_clk  = idle_out_clk;
      oe_clk   = idle_oe_clk;
    end else if (is_rx_only && rx_pwm_mode) begin
      out_data = 1'b0;
      oe_data  = 1'b0;
      out_clk  = 1'b0;
      oe_clk   = 1'b0;
    end else if ((clk_src == CLK_EXT_RISING) || (clk_src == CLK_EXT_FALLING)) begin
      if (is_tx_mode) begin
        out_data = open_drain ? 1'b0 : line_val_ext;
        oe_data  = open_drain ? ~line_val_ext : 1'b1;
      end else begin
        out_data = 1'b0;
        oe_data  = 1'b0;
      end
      out_clk = 1'b0;
      oe_clk  = 1'b0;
    end else begin
      if (is_tx_mode) begin
        out_data = open_drain ? 1'b0 : line_val_int;
        oe_data  = open_drain ? ~line_val_int : 1'b1;
      end else begin
        out_data = 1'b0;
        oe_data  = 1'b0;
      end
      if (clk_pin != PIN_NONE) begin
        out_clk = clk_open_drain ? 1'b0 : clk_want_int;
        oe_clk  = clk_open_drain ? ~clk_want_int : 1'b1;
      end else begin
        out_clk = 1'b0;
        oe_clk  = 1'b0;
      end
    end
  end

  // Combinational next-state for RX recording & bit advance
  reg sample_due;
  reg rec_bit;
  reg rec_extra_err;
  reg rec_update_nrzi;
  reg adv_en;
  reg adv_last_line;

  always @(*) begin
    sample_due      = 1'b0;
    rec_bit         = 1'b0;
    rec_extra_err   = 1'b0;
    rec_update_nrzi = 1'b0;
    adv_en          = 1'b0;
    adv_last_line   = 1'b0;

    if (active) begin
      if (is_rx_only && rx_pwm_mode) begin
        if (in_pulse && ((rx_in == idle_out) || (timer >= period))) begin
          sample_due = 1'b1;
          rec_bit = (timer >= sample_offset) ^ rx_pwm_inv;
          adv_en  = 1'b1;
        end
      end else if ((clk_src == CLK_EXT_RISING) || (clk_src == CLK_EXT_FALLING)) begin
        adv_last_line = line_val_ext;
        if (!cpha) begin
          if (sample_edge && is_rx_mode) begin
            sample_due = 1'b1;
            rec_bit = rx_in;
          end
          if ((shift_edge && sampled_this_bit) ||
              (sampled_this_bit && (bit_idx == (frame_len - 6'd1)) && is_rx_only)) begin
            adv_en = 1'b1;
          end
        end else begin
          if (sample_edge) begin
            if (is_rx_mode) begin
              sample_due = 1'b1;
              rec_bit = rx_in;
            end
            adv_en = 1'b1;
          end
        end
      end else begin
        adv_last_line = line_val_int;
        if (is_rx_mode && !sampled_this_bit && (timer >= sample_offset)) begin
          sample_due = 1'b1;
          if (rx_enc == RX_ENC_MANCHESTER) begin
            rec_bit       = rx_in;
            rec_extra_err = (first_half_rx == rx_in);
          end else if (rx_enc == RX_ENC_NRZI) begin
            rec_bit         = (rx_in == prev_bit);
            rec_update_nrzi = 1'b1;
          end else begin
            rec_bit = rx_in;
          end
        end
        if (!stalled_now && (next_timer >= eff_period)) begin
          adv_en = 1'b1;
        end
      end
    end
  end

  // Bit stuffing: the run is counted at the end of each data slot.
  // Internal-clock stretching blocks both recording and advance. Compute
  // the candidate run without waiting for the TX-dependent stretch check.
  // PWM capture has its own edge timing and ignores clock stretching.
  wire       rec_en        = sample_due && (!stalled_now || (is_rx_only && rx_pwm_mode));
  wire       stuff_en      = (stuff_len != 3'd0);
  wire       rec_data      = rec_en && !stuff_slot;
  wire       slot_bit      = is_rx_only ? (sample_due ? rec_bit : slot_rx_q) : raw_tx_bit;
  wire       run_same      = stuff_ones ? slot_bit : (slot_bit == run_bit);
  wire [2:0] run_inc       = run_cnt + 3'd1;
  wire [2:0] run_restart   = stuff_ones ? 3'd0 : 3'd1;
  wire [2:0] run_next      = run_same ? run_inc : run_restart;
  wire       stuff_trig    = stuff_en && !stuff_slot &&
                             (run_same ? (run_inc == stuff_len) : (run_restart == stuff_len));

  wire [5:0] next_bit_idx  = bit_idx + 6'd1;
  wire       finishing     = adv_en && ((stuff_en && stuff_slot) ? (bit_idx >= frame_len)
                                                                 : ((next_bit_idx >= frame_len) && !stuff_trig));
  wire       shadow_reload = finishing && (HAS_SHADOW != 0) && is_tx_mode && (tx_shadow_valid || load_tx);
  assign tx_ready = is_tx_mode && !active && !armed;
  // Unit 7 only consumes eight extracted LSB-first payload bits.
  assign byte_match = (mode == WC_RX_MATCH) && !bit_order && (rx_pay_idx == 8);
  assign affine_tx = tx_ready && (data_pin == 0) && (clk_pin == PIN_NONE) &&
                     (clk_src == CLK_INTERNAL) && (period >= 2) &&
                     ((mode == WC_TX_MIMIC) || ((mode == WC_TX) && frame_len == 8));

  // Single completed result. A read at a replacement edge consumes the
  // previous result, and the new one remains unread.
  reg rx_unread;
  wire rx_replace = !csr_wr && (apply_learn || cmd_start ||
                               (!cmd_stop && finishing));
  // With a shadow frame active, raw already belongs to the next frame.
  wire rx_ack = rx_consume || (rx_read_raw && !active);
  assign rx_lost = rx_unread && !rx_ack && rx_replace;
  always @(posedge clk) begin
    if (!rst_n || soft_rst) rx_unread <= 1'b0;
    else if (rx_replace) rx_unread <= !apply_learn && !cmd_start && is_rx_mode;
    else if (rx_ack) rx_unread <= 1'b0;
  end

  wire       bit_err_now   = rec_en && (rec_extra_err ||
                               (stuff_slot ? (rec_bit != stuff_val)
                                           : ((mode == WC_RX_MATCH) && stat_mask_bit && (rec_bit != stat_val_bit))));
  wire [5:0] final_err_cnt = (bit_err_now && (mismatch_cnt < 6'd63)) ? (mismatch_cnt + 6'd1) : mismatch_cnt;

  always @(posedge clk) begin
    if (!rst_n || soft_rst) begin
      data_pin          <= 5'd0;
      rx_pin            <= 5'd0;
      clk_pin           <= PIN_NONE;
      open_drain        <= 1'b0;
      clk_open_drain    <= 1'b0;
      clk_idle          <= 1'b0;
      cpha              <= 1'b0;
      mode              <= WC_IDLE;
      bit_order         <= 1'b0;
      period            <= 16'd20;
      t_split0          <= 16'd10;
      t_split1          <= 16'd10;
      sample_offset     <= 16'd10;
      clk_src           <= CLK_INTERNAL;
      rx_start_edge     <= RX_START_IMMEDIATE;
      lut4              <= 16'hFF00;
      frame_len         <= 6'd8;
      idle_out          <= 1'b1;
      drive_when_idle   <= 1'b0;
      static_val        <= {MAX_BITS{1'b0}};
      static_mask       <= {MAX_BITS{1'b0}};
      err_tol           <= 6'd0;
      fuzz_en           <= 1'b0;
      fuzz_bit          <= 5'd0;
      fuzz_invert       <= 1'b0;
      fuzz_delta        <= 8'sd0;
      rx_maj_en         <= 1'b0;
      rx_pwm_mode       <= 1'b0;
      rx_pwm_inv        <= 1'b0;
      rx_enc            <= RX_ENC_NRZ;
      stuff_len         <= 3'd0;
      stuff_ones        <= 1'b0;
      run_cnt           <= 3'd0;
      run_bit           <= 1'b0;
      stuff_slot        <= 1'b0;
      slot_rx_q         <= 1'b0;

      active            <= 1'b0;
      armed             <= 1'b0;
      tx_data           <= {MAX_BITS{1'b0}};
      tx_shadow         <= {MAX_BITS{1'b0}};
      tx_shadow_valid   <= 1'b0;
      rx_raw_q <= {MAX_BITS{1'b0}};
      rx_payload_q <= {MAX_BITS{1'b0}};
      mismatch_cnt      <= 6'd0;
      match_ok          <= 1'b0;
      bit_idx           <= 6'd0;
      logical_idx       <= 6'd0;
      payload_idx       <= 5'd0;
      rx_pay_idx        <= 5'd0;
      timer             <= 16'd0;
      prev_bit          <= 1'b1;
      state_ff          <= 1'b0;
      rx_hist           <= 2'b11;
      prev_rx_in        <= 1'b1;
      prev_clk_in       <= 1'b0;
      first_half_rx     <= 1'b0;
      sampled_this_bit  <= 1'b0;
      resynced_this_bit <= 1'b0;
      in_pulse          <= 1'b0;
      stretch_wait_cnt  <= 2'd0;
      ev_done           <= 1'b0;
      ev_match          <= 1'b0;
      ev_err            <= 1'b0;
      ev_edge           <= 1'b0;
    end else begin
      ev_done  <= 1'b0;
      ev_match <= 1'b0;
      ev_err   <= 1'b0;
      ev_edge  <= (rx_rising || rx_falling);
      rx_hist  <= {rx_hist[0], raw_rx_in};

      if (csr_wr) begin
        if (load_tx) tx_data <= load_tx_data[MAX_BITS-1:0];
        case (csr_id)
          5'd0:  data_pin        <= cfg16[4:0];
          5'd1:  rx_pin          <= cfg16[4:0];
          5'd2:  clk_pin         <= cfg16[4:0];
          5'd3:  open_drain      <= cfg16[0];
          5'd4:  clk_open_drain  <= cfg16[0];
          5'd5:  clk_idle        <= cfg16[0];
          5'd6:  cpha            <= cfg16[0];
          5'd7:  mode            <= cfg16[2:0];
          5'd8: begin
            bit_order   <= cfg16[0];
            logical_idx <= cfg16[0] ? frame_len - 6'd1 - bit_idx : bit_idx;
          end
          5'd9:  period          <= cfg16;
          5'd10: t_split0        <= cfg16;
          5'd11: t_split1        <= cfg16;
          5'd12: sample_offset   <= cfg16;
          5'd13: clk_src         <= cfg16[1:0];
          5'd14: rx_start_edge   <= cfg16[1:0];
          5'd15: lut4            <= cfg16;
          5'd16: begin
            frame_len   <= cfg_len;
            logical_idx <= bit_order ? cfg_len - 6'd1 - bit_idx : bit_idx;
          end
          5'd17: idle_out        <= cfg16[0];
          5'd18: drive_when_idle <= cfg16[0];
          5'd19: static_val      <= wr32_val[MAX_BITS-1:0];
          5'd20: static_mask     <= wr32_val[MAX_BITS-1:0];
          5'd21: err_tol         <= cfg16[5:0];
          5'd22: if (HAS_FUZZ != 0) fuzz_en     <= cfg16[0];
          5'd23: if (HAS_FUZZ != 0) fuzz_bit    <= cfg16[4:0];
          5'd24: if (HAS_FUZZ != 0) fuzz_invert <= cfg16[0];
          5'd25: if (HAS_FUZZ != 0) fuzz_delta  <= cfg16[7:0];
          5'd26: rx_maj_en       <= cfg16[0];
          5'd27: rx_pwm_mode     <= cfg16[0];
          5'd28: rx_pwm_inv      <= cfg16[0];
          5'd29: rx_enc          <= cfg16[1:0];
          5'd30: begin
            stuff_len  <= cfg16[2:0];
            stuff_ones <= cfg16[3];
          end
          default: ;
        endcase
      end else if (apply_learn) begin
        if (load_tx) tx_data <= load_tx_data[MAX_BITS-1:0];
        data_pin          <= learn_tx_pin;
        rx_pin            <= learn_tx_pin;
        clk_pin           <= PIN_NONE;
        clk_src           <= CLK_INTERNAL;
        mode              <= learn_mode;
        bit_order         <= 1'b0;
        period            <= learn_t_min;
        t_split0          <= {1'b0, learn_t_min[15:1]};
        t_split1          <= {1'b0, learn_t_min[15:1]};
        sample_offset     <= {1'b0, learn_t_min[15:1]};
        rx_start_edge     <= learn_idle_lvl ? RX_START_FALLING : RX_START_RISING;
        lut4              <= 16'hFF00;
        frame_len         <= (learn_len > MAX_BITS[5:0]) ? MAX_BITS[5:0] : learn_len;
        idle_out          <= learn_idle_lvl;
        drive_when_idle   <= (learn_mode == WC_TX_MIMIC);
        static_val        <= learn_static_val[MAX_BITS-1:0];
        static_mask       <= learn_static_mask[MAX_BITS-1:0];
        err_tol           <= 6'd0;
        rx_pwm_mode       <= 1'b0;
        rx_enc            <= RX_ENC_NRZ;
        stuff_len         <= 3'd0;
        run_cnt           <= 3'd0;
        run_bit           <= 1'b0;
        stuff_slot        <= 1'b0;
        slot_rx_q         <= 1'b0;
        active            <= 1'b0;
        armed             <= 1'b0;
        tx_shadow_valid   <= 1'b0;
        bit_idx           <= 6'd0;
        logical_idx       <= 6'd0;
        payload_idx       <= 5'd0;
        rx_pay_idx        <= 5'd0;
        timer             <= 16'd0;
        prev_bit          <= learn_idle_lvl;
        state_ff          <= 1'b0;
        first_half_rx     <= 1'b0;
        sampled_this_bit  <= 1'b0;
        resynced_this_bit <= 1'b0;
        in_pulse          <= 1'b0;
        stretch_wait_cnt  <= 2'd0;
        rx_raw_q <= {MAX_BITS{1'b0}};
        rx_payload_q <= {MAX_BITS{1'b0}};
        mismatch_cnt      <= 6'd0;
        match_ok          <= 1'b0;
      end else if (cmd_stop) begin
        if (load_tx) tx_data <= load_tx_data[MAX_BITS-1:0];
        active          <= 1'b0;
        armed           <= 1'b0;
        tx_shadow_valid <= 1'b0;
      end else if (cmd_start) begin
        if (load_tx) tx_data <= load_tx_data[MAX_BITS-1:0];
        tx_shadow_valid   <= 1'b0;
        rx_raw_q <= {MAX_BITS{1'b0}};
        rx_payload_q <= {MAX_BITS{1'b0}};
        mismatch_cnt      <= 6'd0;
        match_ok          <= 1'b0;
        bit_idx           <= 6'd0;
        logical_idx       <= first_idx;
        payload_idx       <= 5'd0;
        rx_pay_idx        <= 5'd0;
        timer             <= 16'd0;
        first_half_rx     <= raw_rx_in;
        sampled_this_bit  <= 1'b0;
        resynced_this_bit <= 1'b0;
        in_pulse          <= 1'b0;
        stretch_wait_cnt  <= 2'd0;
        rx_hist           <= raw_rx_in ? 2'b11 : 2'b00;
        run_cnt           <= 3'd0;
        run_bit           <= 1'b0;
        stuff_slot        <= 1'b0;
        slot_rx_q         <= 1'b0;
        prev_rx_in        <= raw_rx_in;
        prev_clk_in       <= clk_in;
        prev_bit          <= idle_out;
        if (is_rx_only && (rx_start_edge != RX_START_IMMEDIATE)) begin
          armed  <= 1'b1;
          active <= 1'b0;
        end else begin
          armed  <= 1'b0;
          active <= 1'b1;
        end
      end else begin
        prev_rx_in  <= rx_in;
        prev_clk_in <= clk_in;

        if (!active) begin
          if (load_tx) begin
            tx_data         <= load_tx_data[MAX_BITS-1:0];
            tx_shadow_valid <= 1'b0;
          end
          if (armed) begin
            if (((rx_start_edge == RX_START_FALLING) && rx_falling) ||
                ((rx_start_edge == RX_START_RISING)  && rx_rising)) begin
              armed             <= 1'b0;
              active            <= 1'b1;
              bit_idx           <= 6'd0;
              logical_idx       <= first_idx;
              sampled_this_bit  <= 1'b0;
              resynced_this_bit <= 1'b0;
              first_half_rx     <= rx_in;
              if (rx_pwm_mode) begin
                in_pulse <= 1'b1;
                timer    <= 16'd1;
              end else begin
                timer    <= 16'd0;
              end
            end
          end
        end else begin
          // Active datapath: handle incoming load_tx when not doing a shadow_reload
          if (load_tx && !shadow_reload) begin
            if (HAS_SHADOW != 0) begin
              tx_shadow       <= load_tx_data[MAX_BITS-1:0];
              tx_shadow_valid <= 1'b1;
            end else begin
              tx_data         <= load_tx_data[MAX_BITS-1:0];
            end
          end

          if (is_rx_only && rx_pwm_mode) begin
            if (!in_pulse) begin
              if ((rx_in != idle_out) && (prev_rx_in == idle_out)) begin
                in_pulse <= 1'b1;
                timer    <= 16'd1;
              end
            end else if ((rx_in == idle_out) || (timer >= period)) begin
              in_pulse <= 1'b0;
            end else begin
              timer <= timer + 16'd1;
            end
          end else if ((clk_src == CLK_EXT_RISING) || (clk_src == CLK_EXT_FALLING)) begin
            if (!cpha && sample_edge) begin
              sampled_this_bit <= 1'b1;
            end
          end else begin
            // Internal timer mode
            if (stretch_check) begin
              if (stretch_wait_cnt < 2'd3) begin
                stretch_wait_cnt <= stretch_wait_cnt + 2'd1;
              end
            end else begin
              stretch_wait_cnt <= 2'd0;
            end

            if (!stalled_now) begin
              if (timer == {1'b0, t_split0[15:1]}) begin
                first_half_rx <= rx_in;
              end
              if (is_rx_mode && !sampled_this_bit && (timer >= sample_offset)) begin
                sampled_this_bit <= 1'b1;
              end
              if (cdr_hit) begin
                resynced_this_bit <= 1'b1;
              end
              timer <= next_timer;
            end
          end

          // Record RX bit on the fly
          if (rec_en) begin
            slot_rx_q <= rec_bit;
            if (rec_update_nrzi) begin
              prev_bit <= rx_in;
            end
            if (bit_err_now && (mismatch_cnt < 6'd63)) begin
              mismatch_cnt <= mismatch_cnt + 6'd1;
            end
          end
          if (rec_data) begin
            if (rec_bit && (logical_idx < MAX_BITS_6)) begin
              rx_raw_q[lidx_n] <= 1'b1;
            end
            if ((mode == WC_RX_MATCH) && !stat_mask_bit) begin
              if (!bit_order) begin
                if (rec_bit && ({1'b0, rx_pay_idx} < MAX_BITS_6)) begin
                  rx_payload_q[rx_pay_idx[IDX_W-1:0]] <= 1'b1;
                end
                if (rx_pay_idx < 5'd31) begin
                  rx_pay_idx <= rx_pay_idx + 5'd1;
                end
              end else begin
                rx_payload_q <= {rx_payload_q[MAX_BITS-2:0], rec_bit};
              end
            end
          end

          // Advance bit index & handle frame completion / 0-dead-cycle shadow reload
          if (adv_en) begin
            if (stuff_en && stuff_slot) begin
              // The stuff bit starts the next run (equal bits) or breaks the run of ones.
              stuff_slot <= 1'b0;
              run_bit    <= stuff_val;
              run_cnt    <= stuff_ones ? 3'd0 : 3'd1;
            end else begin
              if (stuff_en) begin
                run_bit    <= slot_bit;
                run_cnt    <= run_next;
                stuff_slot <= stuff_trig;
              end
              if ((mode == WC_TX_MIMIC) && !stat_mask_bit) begin
                payload_idx <= payload_idx + 5'd1;
              end
              bit_idx <= next_bit_idx;
              logical_idx <= bit_order ? logical_idx - 6'd1 : next_bit_idx;
            end
            if (!(is_rx_only && (rx_enc == RX_ENC_NRZI))) begin
              prev_bit <= adv_last_line;
            end
            timer             <= 16'd0;
            sampled_this_bit  <= 1'b0;
            resynced_this_bit <= 1'b0;
            stretch_wait_cnt  <= 2'd0;

            if (finishing) begin
              ev_done <= 1'b1;
              if (mode == WC_RX_MATCH) begin
                match_ok <= (final_err_cnt <= err_tol);
                ev_match <= (final_err_cnt <= err_tol);
                ev_err   <= (final_err_cnt >  err_tol);
              end else begin
                // A simultaneous sample and frame close can be a trailing stuff slot.
                rx_payload_q <= (rec_data && rec_bit && (logical_idx < MAX_BITS_6)) ? (rx_raw_q | (BIT_ONE << lidx_n)) : rx_raw_q;
              end

              if (shadow_reload) begin
                if (tx_shadow_valid) begin
                  tx_data <= tx_shadow;
                  if (load_tx) begin
                    tx_shadow       <= load_tx_data[MAX_BITS-1:0];
                    tx_shadow_valid <= 1'b1;
                  end else begin
                    tx_shadow_valid <= 1'b0;
                  end
                end else begin
                  tx_data         <= load_tx_data[MAX_BITS-1:0];
                  tx_shadow_valid <= 1'b0;
                end
                // Preserve the completed duplex payload for the ev_done reader.
                rx_raw_q <= {MAX_BITS{1'b0}};
                mismatch_cnt      <= 6'd0;
                match_ok          <= 1'b0;
                bit_idx           <= 6'd0;
                logical_idx       <= first_idx;
                payload_idx       <= 5'd0;
                rx_pay_idx        <= 5'd0;
                timer             <= 16'd0;
                sampled_this_bit  <= 1'b0;
                resynced_this_bit <= 1'b0;
                stretch_wait_cnt  <= 2'd0;
                active            <= 1'b1;
              end else begin
                active          <= 1'b0;
                tx_shadow_valid <= 1'b0;
              end
            end
          end
        end
      end
    end
  end

endmodule

`default_nettype wire
