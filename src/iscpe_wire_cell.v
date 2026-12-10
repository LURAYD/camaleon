/*
 * Parameterized Structured Spatial Wire Cell (WC0/1: 32b+FUZZ, WC2/3: 16b).
 * 100% single-clock posedge synchronous. Matches model/wire_cell.py cycle-for-cycle.
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module iscpe_wire_cell #(
    parameter MAX_BITS = 32,
    parameter HAS_FUZZ = 1
) (
    input  wire        clk,
    input  wire        rst_n,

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

    // Control strobes from Micro-FSM
    input  wire        cmd_start,
    input  wire        cmd_stop,
    input  wire        load_tx,
    input  wire [31:0] load_tx_data,

    // Pin ownership & drive outputs
    output wire        owns_data,
    output wire [ 4:0] out_data_pin,
    output reg         out_data,
    output reg         oe_data,

    output wire        owns_clk,
    output wire [ 4:0] out_clk_pin,
    output reg         out_clk,
    output reg         oe_clk,

    // Readback & event flags
    output reg  [31:0] rx_raw,
    output reg  [31:0] rx_payload,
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

  localparam [4:0] PIN_NONE = 5'd31;
  localparam IDX_W = (MAX_BITS > 16) ? 5 : 4;
  localparam [5:0] MAX_BITS_6 = MAX_BITS[5:0];
  localparam [31:0] DATA_MASK32 = (MAX_BITS == 32) ? 32'hFFFF_FFFF : ((32'h1 << MAX_BITS) - 32'h1);

  wire _unused_wc = &{load_tx_data, learn_static_val, learn_static_mask, csr_wdata32, 1'b0};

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

  // Runtime state
  reg        active;
  reg        armed;
  reg [MAX_BITS-1:0] tx_data;
  reg [ 5:0] bit_idx;
  reg [ 4:0] payload_idx;
  reg [ 4:0] rx_pay_idx;
  reg [15:0] timer;
  reg        prev_bit;
  reg        state_ff;
  reg [ 1:0] rx_hist;
  reg        prev_rx_in;
  reg        prev_clk_in;
  reg        sampled_this_bit;
  reg        in_pulse;
  reg [ 1:0] stretch_wait_cnt;

  assign out_data_pin = data_pin;
  assign out_clk_pin  = clk_pin;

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

  // Current logical bit index
  wire [5:0] logical_idx = bit_order ? (frame_len - 6'd1 - bit_idx) : bit_idx;
  wire [4:0] lidx5 = logical_idx[4:0];
  wire [IDX_W-1:0] lidx_n = logical_idx[IDX_W-1:0];
  wire [IDX_W-1:0] pay_idx_n = payload_idx[IDX_W-1:0];

  // TX bit selection + FUZZ
  wire stat_mask_bit = (logical_idx < MAX_BITS_6) ? static_mask[lidx_n] : 1'b0;
  wire stat_val_bit  = (logical_idx < MAX_BITS_6) ? static_val[lidx_n]  : 1'b0;
  wire tx_data_bit   = (logical_idx < MAX_BITS_6) ? tx_data[lidx_n]     : 1'b0;
  wire tx_pay_bit    = ({1'b0, payload_idx} < MAX_BITS_6) ? tx_data[pay_idx_n] : 1'b0;

  wire raw_tx_base   = (mode == WC_TX_MIMIC) ? (stat_mask_bit ? stat_val_bit : tx_pay_bit) : tx_data_bit;
  wire fuzz_hit      = (HAS_FUZZ != 0) && fuzz_en && (lidx5 == fuzz_bit);
  wire raw_tx_bit    = (fuzz_hit && fuzz_invert) ? ~raw_tx_base : raw_tx_base;

  wire signed [16:0] period_sum = $signed({1'b0, period}) + $signed({{9{fuzz_delta[7]}}, fuzz_delta});
  wire [15:0] eff_period = fuzz_hit ? ((period_sum < 17'sd2) ? 16'd2 : period_sum[15:0]) : period;

  wire [15:0] cur_split = raw_tx_bit ? t_split1 : t_split0;
  wire        cur_phase = (timer >= cur_split);
  wire [ 3:0] lut_idx_int = {raw_tx_bit, prev_bit, cur_phase, state_ff};
  wire [ 3:0] lut_idx_ext = {raw_tx_bit, prev_bit, 1'b0, state_ff};
  wire        line_val_int = lut4[lut_idx_int];
  wire        line_val_ext = lut4[lut_idx_ext];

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

  // Task-like combinational helpers for RX recording & frame finish
  reg        rec_en;
  reg        rec_bit;
  reg        adv_en;
  reg        adv_last_line;

  wire       clk_want_int = clk_idle ^ cur_phase;
  wire       sample_edge  = (clk_src == CLK_EXT_RISING) ? clk_rising : clk_falling;
  wire       shift_edge   = (clk_src == CLK_EXT_RISING) ? clk_falling : clk_rising;

  // Clock stretch stall detection
  wire stretch_check = (clk_src == CLK_INTERNAL_STRETCH) && (clk_pin != PIN_NONE) && clk_open_drain && clk_want_int;
  wire stalled_now   = stretch_check && (stretch_wait_cnt >= 2'd3) && (!clk_in);

  // Combinational next-state for RX & bit advance
  always @(*) begin
    rec_en        = 1'b0;
    rec_bit       = 1'b0;
    adv_en        = 1'b0;
    adv_last_line = 1'b0;

    if (active) begin
      if (is_rx_only && rx_pwm_mode) begin
        if (in_pulse && ((rx_in == idle_out) || (timer >= period))) begin
          rec_en  = 1'b1;
          rec_bit = (timer >= sample_offset) ^ rx_pwm_inv;
          adv_en  = 1'b1;
        end
      end else if ((clk_src == CLK_EXT_RISING) || (clk_src == CLK_EXT_FALLING)) begin
        adv_last_line = line_val_ext;
        if (!cpha) begin
          if (sample_edge && is_rx_mode) begin
            rec_en  = 1'b1;
            rec_bit = rx_in;
          end
          if ((shift_edge && sampled_this_bit) ||
              (sampled_this_bit && (bit_idx == (frame_len - 6'd1)) && is_rx_only)) begin
            adv_en = 1'b1;
          end
        end else begin
          if (sample_edge) begin
            if (is_rx_mode) begin
              rec_en  = 1'b1;
              rec_bit = rx_in;
            end
            adv_en = 1'b1;
          end
        end
      end else begin
        adv_last_line = line_val_int;
        if (!stalled_now && is_rx_mode && !sampled_this_bit && (timer >= sample_offset)) begin
          rec_en  = 1'b1;
          rec_bit = rx_in;
        end
        if (!stalled_now && ((timer + 16'd1) >= eff_period)) begin
          adv_en = 1'b1;
        end
      end
    end
  end

  wire [5:0] next_bit_idx = bit_idx + 6'd1;
  wire       finishing    = adv_en && (next_bit_idx >= frame_len);

  always @(posedge clk) begin
    if (!rst_n) begin
      data_pin        <= 5'd0;
      rx_pin          <= 5'd0;
      clk_pin         <= PIN_NONE;
      open_drain      <= 1'b0;
      clk_open_drain  <= 1'b0;
      clk_idle        <= 1'b0;
      cpha            <= 1'b0;
      mode            <= WC_IDLE;
      bit_order       <= 1'b0;
      period          <= 16'd20;
      t_split0        <= 16'd10;
      t_split1        <= 16'd10;
      sample_offset   <= 16'd10;
      clk_src         <= CLK_INTERNAL;
      rx_start_edge   <= RX_START_IMMEDIATE;
      lut4            <= 16'hFF00;
      frame_len       <= 6'd8;
      idle_out        <= 1'b1;
      drive_when_idle <= 1'b0;
      static_val      <= {MAX_BITS{1'b0}};
      static_mask     <= {MAX_BITS{1'b0}};
      err_tol         <= 6'd0;
      fuzz_en         <= 1'b0;
      fuzz_bit        <= 5'd0;
      fuzz_invert     <= 1'b0;
      fuzz_delta      <= 8'sd0;
      rx_maj_en       <= 1'b0;
      rx_pwm_mode     <= 1'b0;
      rx_pwm_inv      <= 1'b0;

      active          <= 1'b0;
      armed           <= 1'b0;
      tx_data         <= {MAX_BITS{1'b0}};
      rx_raw          <= 32'd0;
      rx_payload      <= 32'd0;
      mismatch_cnt    <= 6'd0;
      match_ok        <= 1'b0;
      bit_idx         <= 6'd0;
      payload_idx     <= 5'd0;
      rx_pay_idx      <= 5'd0;
      timer           <= 16'd0;
      prev_bit        <= 1'b1;
      state_ff        <= 1'b0;
      rx_hist         <= 2'b11;
      prev_rx_in      <= 1'b1;
      prev_clk_in     <= 1'b0;
      sampled_this_bit<= 1'b0;
      in_pulse        <= 1'b0;
      stretch_wait_cnt<= 2'd0;
      out_data        <= 1'b1;
      oe_data         <= 1'b0;
      out_clk         <= 1'b0;
      oe_clk          <= 1'b0;
      ev_done         <= 1'b0;
      ev_match        <= 1'b0;
      ev_err          <= 1'b0;
      ev_edge         <= 1'b0;
    end else begin
      ev_done  <= 1'b0;
      ev_match <= 1'b0;
      ev_err   <= 1'b0;
      ev_edge  <= (rx_rising || rx_falling);
      rx_hist  <= {rx_hist[0], raw_rx_in};

      if (load_tx) begin
        tx_data <= load_tx_data[MAX_BITS-1:0];
      end

      if (csr_wr) begin
        case (csr_id)
          5'd0:  data_pin        <= csr_imm16[4:0];
          5'd1:  rx_pin          <= csr_imm16[4:0];
          5'd2:  clk_pin         <= csr_imm16[4:0];
          5'd3:  open_drain      <= csr_imm16[0];
          5'd4:  clk_open_drain  <= csr_imm16[0];
          5'd5:  clk_idle        <= csr_imm16[0];
          5'd6:  cpha            <= csr_imm16[0];
          5'd7:  mode            <= csr_imm16[2:0];
          5'd8:  bit_order       <= csr_imm16[0];
          5'd9:  period          <= csr_imm16;
          5'd10: t_split0        <= csr_imm16;
          5'd11: t_split1        <= csr_imm16;
          5'd12: sample_offset   <= csr_imm16;
          5'd13: clk_src         <= csr_imm16[1:0];
          5'd14: rx_start_edge   <= csr_imm16[1:0];
          5'd15: lut4            <= csr_imm16;
          5'd16: frame_len       <= (csr_imm16[5:0] == 6'd0) ? 6'd1 :
                                    (csr_imm16[5:0] > MAX_BITS[5:0]) ? MAX_BITS[5:0] : csr_imm16[5:0];
          5'd17: idle_out        <= csr_imm16[0];
          5'd18: drive_when_idle <= csr_imm16[0];
          5'd19: static_val      <= wr32_val[MAX_BITS-1:0];
          5'd20: static_mask     <= wr32_val[MAX_BITS-1:0];
          5'd21: err_tol         <= csr_imm16[5:0];
          5'd22: if (HAS_FUZZ != 0) fuzz_en     <= csr_imm16[0];
          5'd23: if (HAS_FUZZ != 0) fuzz_bit    <= csr_imm16[4:0];
          5'd24: if (HAS_FUZZ != 0) fuzz_invert <= csr_imm16[0];
          5'd25: if (HAS_FUZZ != 0) fuzz_delta  <= csr_imm16[7:0];
          5'd26: rx_maj_en       <= csr_imm16[0];
          5'd27: rx_pwm_mode     <= csr_imm16[0];
          5'd28: rx_pwm_inv      <= csr_imm16[0];
          default: ;
        endcase
      end else if (apply_learn) begin
        data_pin        <= learn_tx_pin;
        rx_pin          <= learn_tx_pin;
        clk_pin         <= PIN_NONE;
        clk_src         <= CLK_INTERNAL;
        mode            <= learn_mode;
        bit_order       <= 1'b0;
        period          <= learn_t_min;
        t_split0        <= {1'b0, learn_t_min[15:1]};
        t_split1        <= {1'b0, learn_t_min[15:1]};
        sample_offset   <= {1'b0, learn_t_min[15:1]};
        rx_start_edge   <= learn_idle_lvl ? RX_START_FALLING : RX_START_RISING;
        lut4            <= 16'hFF00;
        frame_len       <= (learn_len > MAX_BITS[5:0]) ? MAX_BITS[5:0] : learn_len;
        idle_out        <= learn_idle_lvl;
        drive_when_idle <= (learn_mode == WC_TX_MIMIC);
        static_val      <= learn_static_val[MAX_BITS-1:0];
        static_mask     <= learn_static_mask[MAX_BITS-1:0];
        err_tol         <= 6'd0;
        rx_pwm_mode     <= 1'b0;
        active          <= 1'b0;
        armed           <= 1'b0;
        bit_idx         <= 6'd0;
        payload_idx     <= 5'd0;
        rx_pay_idx      <= 5'd0;
        timer           <= 16'd0;
        prev_bit        <= learn_idle_lvl;
        state_ff        <= 1'b0;
        sampled_this_bit<= 1'b0;
        in_pulse        <= 1'b0;
        stretch_wait_cnt<= 2'd0;
        rx_raw          <= 32'd0;
        rx_payload      <= 32'd0;
        mismatch_cnt    <= 6'd0;
        match_ok        <= 1'b0;
      end else if (cmd_stop) begin
        active   <= 1'b0;
        armed    <= 1'b0;
        out_data <= idle_out_data;
        oe_data  <= idle_oe_data;
        out_clk  <= idle_out_clk;
        oe_clk   <= idle_oe_clk;
      end else if (cmd_start) begin
        rx_raw          <= 32'd0;
        rx_payload      <= 32'd0;
        mismatch_cnt    <= 6'd0;
        match_ok        <= 1'b0;
        bit_idx         <= 6'd0;
        payload_idx     <= 5'd0;
        rx_pay_idx      <= 5'd0;
        timer           <= 16'd0;
        sampled_this_bit<= 1'b0;
        in_pulse        <= 1'b0;
        stretch_wait_cnt<= 2'd0;
        rx_hist         <= raw_rx_in ? 2'b11 : 2'b00;
        prev_rx_in      <= raw_rx_in;
        prev_clk_in     <= clk_in;
        prev_bit        <= idle_out;
        if (is_rx_only && (rx_start_edge != RX_START_IMMEDIATE)) begin
          armed    <= 1'b1;
          active   <= 1'b0;
          out_data <= idle_out_data;
          oe_data  <= idle_oe_data;
          out_clk  <= idle_out_clk;
          oe_clk   <= idle_oe_clk;
        end else begin
          armed    <= 1'b0;
          active   <= 1'b1;
          if (is_tx_mode) begin
            out_data <= open_drain ? 1'b0 : idle_out;
            oe_data  <= open_drain ? ~idle_out : 1'b1;
          end else begin
            out_data <= 1'b0;
            oe_data  <= 1'b0;
          end
          if ((clk_pin != PIN_NONE) && ((clk_src == CLK_INTERNAL) || (clk_src == CLK_INTERNAL_STRETCH))) begin
            out_clk <= clk_open_drain ? 1'b0 : clk_idle;
            oe_clk  <= clk_open_drain ? ~clk_idle : 1'b1;
          end else begin
            out_clk <= 1'b0;
            oe_clk  <= 1'b0;
          end
        end
      end else begin
        prev_rx_in  <= rx_in;
        prev_clk_in <= clk_in;

        if (armed) begin
          out_data <= idle_out_data;
          oe_data  <= idle_oe_data;
          out_clk  <= idle_out_clk;
          oe_clk   <= idle_oe_clk;
          if (((rx_start_edge == RX_START_FALLING) && rx_falling) ||
              ((rx_start_edge == RX_START_RISING)  && rx_rising)) begin
            armed           <= 1'b0;
            active          <= 1'b1;
            bit_idx         <= 6'd0;
            sampled_this_bit<= 1'b0;
            if (rx_pwm_mode) begin
              in_pulse <= 1'b1;
              timer    <= 16'd1;
            end else begin
              timer    <= 16'd0;
            end
          end
        end else if (!active) begin
          out_data <= idle_out_data;
          oe_data  <= idle_oe_data;
          out_clk  <= idle_out_clk;
          oe_clk   <= idle_oe_clk;
        end else begin
          // Active datapath
          if (is_rx_only && rx_pwm_mode) begin
            out_data <= 1'b0;
            oe_data  <= 1'b0;
            out_clk  <= 1'b0;
            oe_clk   <= 1'b0;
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
            if (is_tx_mode) begin
              out_data <= open_drain ? 1'b0 : line_val_ext;
              oe_data  <= open_drain ? ~line_val_ext : 1'b1;
            end else begin
              out_data <= 1'b0;
              oe_data  <= 1'b0;
            end
            out_clk <= 1'b0;
            oe_clk  <= 1'b0;
            if (!cpha && sample_edge) begin
              sampled_this_bit <= 1'b1;
            end
          end else begin
            // Internal timer mode
            if (is_tx_mode) begin
              out_data <= open_drain ? 1'b0 : line_val_int;
              oe_data  <= open_drain ? ~line_val_int : 1'b1;
            end else begin
              out_data <= 1'b0;
              oe_data  <= 1'b0;
            end
            if (clk_pin != PIN_NONE) begin
              out_clk <= clk_open_drain ? 1'b0 : clk_want_int;
              oe_clk  <= clk_open_drain ? ~clk_want_int : 1'b1;
            end else begin
              out_clk <= 1'b0;
              oe_clk  <= 1'b0;
            end

            if (stretch_check) begin
              if (stretch_wait_cnt < 2'd3) begin
                stretch_wait_cnt <= stretch_wait_cnt + 2'd1;
              end
            end else begin
              stretch_wait_cnt <= 2'd0;
            end

            if (!stalled_now) begin
              if (is_rx_mode && !sampled_this_bit && (timer >= sample_offset)) begin
                sampled_this_bit <= 1'b1;
              end
              timer <= timer + 16'd1;
            end
          end

          // Record RX bit on the fly
          if (rec_en) begin
            if (rec_bit && (logical_idx < MAX_BITS_6)) begin
              rx_raw[lidx5] <= 1'b1;
            end
            if (mode == WC_RX_MATCH) begin
              if (stat_mask_bit) begin
                if (rec_bit != stat_val_bit) begin
                  if (mismatch_cnt < 6'd63) begin
                    mismatch_cnt <= mismatch_cnt + 6'd1;
                  end
                end
              end else begin
                if (!bit_order) begin
                  if (rec_bit && ({1'b0, rx_pay_idx} < MAX_BITS_6)) begin
                    rx_payload[rx_pay_idx] <= 1'b1;
                  end
                  if (rx_pay_idx < 5'd31) begin
                    rx_pay_idx <= rx_pay_idx + 5'd1;
                  end
                end else begin
                  rx_payload <= {rx_payload[30:0], rec_bit} & DATA_MASK32;
                end
              end
            end
          end

          // Advance bit index & handle frame completion
          if (adv_en) begin
            if ((mode == WC_TX_MIMIC) && !stat_mask_bit) begin
              payload_idx <= payload_idx + 5'd1;
            end
            prev_bit         <= adv_last_line;
            bit_idx          <= next_bit_idx;
            timer            <= 16'd0;
            sampled_this_bit <= 1'b0;
            stretch_wait_cnt <= 2'd0;

            if (finishing) begin
              active   <= 1'b0;
              ev_done  <= 1'b1;
              out_data <= idle_out_data;
              oe_data  <= idle_oe_data;
              out_clk  <= idle_out_clk;
              oe_clk   <= idle_oe_clk;
              if (mode == WC_RX_MATCH) begin
                // Account for any mismatch on the very last bit just recorded
                if (rec_en && stat_mask_bit && (rec_bit != stat_val_bit)) begin
                  match_ok <= ((mismatch_cnt + 6'd1) <= err_tol);
                  ev_match <= ((mismatch_cnt + 6'd1) <= err_tol);
                  ev_err   <= ((mismatch_cnt + 6'd1) > err_tol);
                end else begin
                  match_ok <= (mismatch_cnt <= err_tol);
                  ev_match <= (mismatch_cnt <= err_tol);
                  ev_err   <= (mismatch_cnt > err_tol);
                end
              end else begin
                // Non-match RX: rx_payload mirrors rx_raw (including current last bit)
                rx_payload <= (rec_en && rec_bit && (logical_idx < MAX_BITS_6)) ? (rx_raw | (32'h1 << lidx5)) : rx_raw;
              end
            end
          end
        end
      end
    end
  end

endmodule

`default_nettype wire
