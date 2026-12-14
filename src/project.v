/*
 * Top-level Tiny Tapeout module: tt_um_lurayd_camaleon (Camaleon v2)
 * Target: IHP 130nm CMOS5L (ihp-sg13cmos5l), 8x4 tiles, 50 MHz.
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_lurayd_camaleon (
    input  wire [7:0] ui_in,    // [0]=SPI_SCK, [1]=SPI_MOSI, [2]=SPI_CS_N, [7:3]=P8..P12
    output wire [7:0] uo_out,   // [0]=SPI_MISO, [1]=HOST_IRQ, [7:2]=P13..P18
    input  wire [7:0] uio_in,   // P0..P7 in
    output wire [7:0] uio_out,  // P0..P7 out
    output wire [7:0] uio_oe,   // P0..P7 oe
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

  // Registered pad outputs for P0..P7 and P13..P18
  reg [18:0] pad_out;
  reg [18:0] pad_oe;

  // 2-FF input synchronizers for 19 protocol pins:
  // [7:0]=uio_in, [12:8]=ui_in[7:3], [18:13]=pad_out[18:13] (internal loopback readback)
  reg [18:0] sync1;
  reg [18:0] sync2;
  wire [18:0] pins_raw = {pad_out[18:13], ui_in[7:3], uio_in};

  // Host SPI <-> System signals
  wire        spi_miso;
  wire        fsm_run;
  wire        fsm_start_pulse;
  wire        soft_rst_all;
  wire        irq_en;
  wire        fsm_halted;
  wire [ 8:0] fsm_pc;
  wire        host_sram_wen;
  wire        host_sram_ren;
  wire [ 8:0] host_sram_addr;
  wire [31:0] host_sram_wdata;

  // SRAM mux (FSM owns when fsm_run==1, Host SPI owns when fsm_run==0)
  wire [ 8:0] fsm_sram_addr;
  wire        fsm_sram_ren;
  wire [31:0] sram_rdata;

  wire        sram_wen  = fsm_run ? 1'b0          : host_sram_wen;
  wire        sram_ren  = fsm_run ? fsm_sram_ren  : host_sram_ren;
  wire [ 8:0] sram_addr = fsm_run ? fsm_sram_addr : host_sram_addr;
  wire        sram_men  = sram_wen | sram_ren;

  iscpe_sram u_sram (
      .clk (clk),
      .men (sram_men),
      .wen (sram_wen),
      .ren (sram_ren),
      .addr(sram_addr),
      .din (host_sram_wdata),
      .dout(sram_rdata)
  );

  // FIFOs
  wire        fifo0_push_spi, fifo0_pop_fsm, fifo0_empty, fifo0_full;
  wire [31:0] fifo0_din_spi, fifo0_dout;
  iscpe_fifo #(.DEPTH(8), .WIDTH(32), .ADDR_W(3)) u_fifo0 (
      .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst_all),
      .push(fifo0_push_spi), .din(fifo0_din_spi),
      .pop(fifo0_pop_fsm), .dout(fifo0_dout),
      .empty(fifo0_empty), .full(fifo0_full)
  );

  wire        fifo1_push_fsm, fifo1_pop_spi, fifo1_empty, fifo1_full;
  wire [31:0] fifo1_din_fsm, fifo1_dout;
  iscpe_fifo #(.DEPTH(8), .WIDTH(32), .ADDR_W(3), .REGISTERED_PRODUCER(1)) u_fifo1 (
      .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst_all),
      .push(fifo1_push_fsm), .din(fifo1_din_fsm),
      .pop(fifo1_pop_spi), .dout(fifo1_dout),
      .empty(fifo1_empty), .full(fifo1_full)
  );

  wire        fifo2_push_fsm, fifo2_pop_spi, fifo2_empty, fifo2_full;
  wire [31:0] fifo2_din_fsm, fifo2_dout;
  iscpe_fifo #(.DEPTH(8), .WIDTH(32), .ADDR_W(3), .REGISTERED_PRODUCER(1)) u_fifo2 (
      .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst_all),
      .push(fifo2_push_fsm), .din(fifo2_din_fsm),
      .pop(fifo2_pop_spi), .dout(fifo2_dout),
      .empty(fifo2_empty), .full(fifo2_full)
  );

  wire        fifo3_push_spi, fifo3_pop_fsm, fifo3_empty, fifo3_full;
  wire [31:0] fifo3_din_spi, fifo3_dout;
  iscpe_fifo #(.DEPTH(4), .WIDTH(32), .ADDR_W(2)) u_fifo3 (
      .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst_all),
      .push(fifo3_push_spi), .din(fifo3_din_spi),
      .pop(fifo3_pop_fsm), .dout(fifo3_dout),
      .empty(fifo3_empty), .full(fifo3_full)
  );

  // CSR bus
  wire        csr_wr;
  wire [ 2:0] csr_unit;
  wire [ 5:0] csr_id;
  wire        csr_hi;
  wire        csr_full32;
  wire [15:0] csr_imm16;
  wire [31:0] csr_wdata32;
  wire [15:0] csr_cfg16 = csr_full32 ? csr_wdata32[15:0] : csr_imm16;

  // CRC
  wire        crc_feed_start;
  wire [31:0] crc_feed_data;
  wire [ 5:0] crc_feed_nbits;
  wire        crc_busy;
  wire [31:0] crc_out;

  iscpe_crc u_crc (
      .clk        (clk),
      .rst_n      (rst_n),
      .soft_rst   (soft_rst_all),
      .csr_wr     (csr_wr && (csr_unit == 3'd5)),
      .csr_id     (csr_id[1:0]),
      .csr_hi     (csr_hi),
      .csr_full32 (csr_full32),
      .csr_imm16  (csr_imm16),
      .csr_wdata32(csr_wdata32),
      .feed_start (crc_feed_start),
      .feed_data  (crc_feed_data),
      .feed_nbits (crc_feed_nbits),
      .busy       (crc_busy),
      .crc_out    (crc_out)
  );

  // LEARN
  wire        start_learn;
  wire [ 4:0] learn_pin1, learn_pin2;
  wire [ 3:0] learn_nframes;
  wire        learn_done_lvl, ev_learn_done;
  wire [15:0] learn_t_min, learn_resp_delay;
  wire        learn_idle_lvl;
  wire [ 5:0] learn_len;
  wire [31:0] learn_static_mask, learn_static_val;

  iscpe_learn u_learn (
      .clk           (clk),
      .rst_n         (rst_n),
      .soft_rst      (soft_rst_all),
      .pins_in_sync  (sync2),
      .csr_wr        (csr_wr && (csr_unit == 3'd4)),
      .csr_id        (csr_id[2:0]),
      .csr_imm16     (csr_cfg16),
      .start_learn   (start_learn),
      .start_pin1    (learn_pin1),
      .start_pin2    (learn_pin2),
      .start_nframes (learn_nframes),
      .learn_done_lvl(learn_done_lvl),
      .ev_learn_done (ev_learn_done),
      .t_min         (learn_t_min),
      .idle_lvl      (learn_idle_lvl),
      .learned_len   (learn_len),
      .static_mask   (learn_static_mask),
      .static_val    (learn_static_val),
      .resp_delay    (learn_resp_delay)
  );

  // 4 Spatial Wire Cells (WC0/1: 32b+FUZZ+SHADOW, WC2/3: 16b)
  wire [ 3:0] wc_start_mask, wc_stop_mask, wc_load_mask, apply_learn_mask, wc_shadow_full;
  wire [31:0] wc_load_data;
  wire [ 4:0] apply_tx_pin;
  wire [ 2:0] apply_mode;

  wire [ 3:0] wc_owns_data, wc_owns_clk;
  wire [ 4:0] wc_data_pin [0:3];
  wire [ 4:0] wc_clk_pin  [0:3];
  wire [ 3:0] wc_out_data, wc_oe_data, wc_out_clk, wc_oe_clk;
  wire [31:0] wc_rx_raw [0:3];
  wire [31:0] wc_rx_pay [0:3];
  wire [ 5:0] wc_err    [0:3];
  wire [ 3:0] wc_match_ok, wc_ev_done, wc_ev_match, wc_ev_err, wc_ev_edge;

  wire [3:0] wc_tx_ready, wc_rx_lost, wc_rx_read;
  wire wc_read_raw;
  wire [3:0] wc_byte_match, wc_affine_tx;
  wire aff_enabled, aff_reserve, aff_tx, aff_fire, aff_result, aff_error;
  wire [7:0] aff_payload;
  wire [31:0] aff_status;
  wire aff_cfg = csr_wr && (csr_unit == 3'd7);
  wire aff_control = aff_cfg && (csr_id == 0);

  // Autonomous Reflex Transponder (UNIT_REFLEX: WC0 -> WC1)
  reg        reflex_en;
  reg        reflex_on_match;
  reg        reflex_fwd_pay;
  reg [15:0] reflex_delay;
  reg        reflex_pending;
  reg [15:0] reflex_timer;
  reg [31:0] reflex_latched_pay;

  // A registered WC1 command already in flight wins. A newly accepted
  // request reserves WC1 before the FSM can issue the next command.
  reg reflex_tx;
  reg reflex_rejected;
  reg rx_overrun;
  wire reflex_cfg = csr_wr && (csr_unit == 3'd6);
  wire reflex_ctrl_wr = reflex_cfg && !csr_id[0];
  wire wc1_cmd = wc_start_mask[1] || wc_stop_mask[1] || wc_load_mask[1] ||
                 apply_learn_mask[1] || (csr_wr && (csr_unit == 3'd1));
  wire reflex_trig = !aff_enabled && !aff_control && reflex_en && (reflex_on_match ? wc_ev_match[0] : wc_ev_done[0]);
  wire reflex_active = reflex_tx && !wc_ev_done[1];
  wire reflex_accept = reflex_trig && !reflex_ctrl_wr && !reflex_pending &&
                       !reflex_active && wc_tx_ready[1] && !wc1_cmd;
  wire wc1_reserved = reflex_accept || reflex_pending || reflex_active || aff_reserve;
  wire reflex_due = reflex_pending && (reflex_timer == 16'd1);
  wire reflex_fire = !reflex_ctrl_wr && (reflex_due || (reflex_accept && (reflex_delay == 0)));
  wire [31:0] reflex_pay_mux = reflex_pending ? reflex_latched_pay : wc_rx_pay[0];

  always @(posedge clk) begin
    if (!rst_n || soft_rst_all) begin
      reflex_en          <= 1'b0;
      reflex_on_match    <= 1'b1;
      reflex_fwd_pay     <= 1'b0;
      reflex_delay       <= 16'd0;
      reflex_pending     <= 1'b0;
      reflex_timer       <= 16'd0;
      reflex_latched_pay <= 32'd0;
      reflex_tx          <= 1'b0;
      reflex_rejected    <= 1'b0;
      rx_overrun         <= 1'b0;
    end else begin
      reflex_tx <= reflex_fire || reflex_active;
      if ((reflex_trig && !reflex_accept) || (reflex_ctrl_wr && reflex_pending))
        reflex_rejected <= 1'b1;
      if (|wc_rx_lost) rx_overrun <= 1'b1;

      // A delay write only affects future accepts. CTRL explicitly cancels
      // a pending reply, including on its deadline, and leaves live TX intact.
      if (reflex_cfg && csr_id[0]) reflex_delay <= csr_cfg16;
      if (reflex_ctrl_wr) begin
        reflex_en       <= csr_cfg16[0];
        reflex_on_match <= csr_cfg16[1];
        reflex_fwd_pay  <= csr_cfg16[2];
        reflex_pending  <= 1'b0;
        reflex_timer    <= 16'd0;
      end else if (reflex_pending) begin
        reflex_timer <= reflex_timer - 16'd1;
        if (reflex_due) reflex_pending <= 1'b0;
      end else if (reflex_accept && (reflex_delay != 0)) begin
        reflex_pending     <= 1'b1;
        reflex_timer       <= reflex_delay;
        reflex_latched_pay <= wc_rx_pay[0];
      end
    end
  end

  iscpe_affine u_affine (
      .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst_all),
      .cfg(aff_cfg), .id(csr_id), .value(csr_cfg16),
      .req(wc_ev_done[0]), .ans(wc_ev_done[2]),
      .req_ok(wc_ev_match[0] && wc_byte_match[0]),
      .ans_ok(wc_ev_match[2] && wc_byte_match[2]),
      .x(wc_rx_pay[0][7:0]), .y(wc_rx_pay[2][7:0]),
      .direct_busy(reflex_pending || reflex_active),
      .tx_ready(wc_affine_tx[1] && !wc1_cmd), .tx_done(wc_ev_done[1]),
      .enabled(aff_enabled), .reserve(aff_reserve), .tx(aff_tx),
      .fire(aff_fire), .payload(aff_payload), .status(aff_status),
      .result(aff_result), .error(aff_error)
  );

  genvar g;
  generate
    for (g = 0; g < 4; g = g + 1) begin : gen_wc
      localparam W_MAX_BITS   = (g < 2) ? 32 : 16;
      localparam W_HAS_FUZZ   = (g < 2) ? 1  : 0;
      localparam W_HAS_SHADOW = (g < 2) ? 1  : 0;

      wire wc_g_start = wc_start_mask[g] || ((g == 1) && (reflex_fire || aff_fire));
      wire wc_g_load = wc_load_mask[g] || ((g == 1) && (aff_fire || (reflex_fire && reflex_fwd_pay)));
      wire [31:0] wc_g_ldata = ((g == 1) && aff_fire) ? {24'd0, aff_payload} :
                               ((g == 1) && reflex_fire && reflex_fwd_pay) ? reflex_pay_mux : wc_load_data;
      wire aff_consume = aff_enabled && ((g == 0) || (g == 2)) && wc_ev_done[g];

      iscpe_wire_cell #(
          .MAX_BITS  (W_MAX_BITS),
          .HAS_FUZZ  (W_HAS_FUZZ),
          .HAS_SHADOW(W_HAS_SHADOW)
      ) u_wc (
          .clk              (clk),
          .rst_n            (rst_n),
          .soft_rst         (soft_rst_all),
          .pins_in_sync     (sync2),
          .csr_wr           (csr_wr && (csr_unit == g[2:0])),
          .csr_id           (csr_id[4:0]),
          .csr_hi           (csr_hi),
          .csr_full32       (csr_full32),
          .csr_imm16        (csr_imm16),
          .csr_wdata32      (csr_wdata32),
          .apply_learn      (apply_learn_mask[g]),
          .learn_tx_pin     (apply_tx_pin),
          .learn_mode       (apply_mode),
          .learn_t_min      (learn_t_min),
          .learn_len        (learn_len),
          .learn_idle_lvl   (learn_idle_lvl),
          .learn_static_val (learn_static_val),
          .learn_static_mask(learn_static_mask),
          .cmd_start        (wc_g_start),
          .cmd_stop         (wc_stop_mask[g]),
          .load_tx          (wc_g_load),
          .load_tx_data     (wc_g_ldata),
          .shadow_full      (wc_shadow_full[g]),
          .tx_ready         (wc_tx_ready[g]),
          .byte_match       (wc_byte_match[g]),
          .affine_tx        (wc_affine_tx[g]),
          .rx_consume       (aff_consume || (wc_rx_read[g] && !wc_read_raw) || ((g == 0) && reflex_accept && reflex_fwd_pay)),
          .rx_read_raw      (wc_rx_read[g] && wc_read_raw),
          .rx_lost          (wc_rx_lost[g]),
          .owns_data        (wc_owns_data[g]),
          .out_data_pin     (wc_data_pin[g]),
          .out_data         (wc_out_data[g]),
          .oe_data          (wc_oe_data[g]),
          .owns_clk         (wc_owns_clk[g]),
          .out_clk_pin      (wc_clk_pin[g]),
          .out_clk          (wc_out_clk[g]),
          .oe_clk           (wc_oe_clk[g]),
          .rx_raw           (wc_rx_raw[g]),
          .rx_payload       (wc_rx_pay[g]),
          .mismatch_cnt     (wc_err[g]),
          .match_ok         (wc_match_ok[g]),
          .ev_done          (wc_ev_done[g]),
          .ev_match         (wc_ev_match[g]),
          .ev_err           (wc_ev_err[g]),
          .ev_edge          (wc_ev_edge[g])
      );
    end
  endgenerate

  wire [11:0] ev_bits = {
      aff_error, aff_result,
      !fifo0_empty,
      ev_learn_done,
      wc_ev_edge[1],
      wc_ev_edge[0],
      wc_ev_match[1],
      wc_ev_match[0],
      wc_ev_done[3],
      wc_ev_done[2],
      wc_ev_done[1],
      wc_ev_done[0]
  };

  wire [18:0] pin_out_ovr, pin_oe_ovr;

  iscpe_micro_fsm u_fsm (
      .clk             (clk),
      .rst_n           (rst_n),
      .soft_rst        (soft_rst_all),
      .host_run        (fsm_run),
      .host_start_pulse(fsm_start_pulse),
      .halted          (fsm_halted),
      .pc              (fsm_pc),
      .sram_addr       (fsm_sram_addr),
      .sram_ren        (fsm_sram_ren),
      .sram_rdata      (sram_rdata),
      .pins_in_sync    (sync2),
      .ev_bits         (ev_bits),
      .pin_out_ovr     (pin_out_ovr),
      .pin_oe_ovr      (pin_oe_ovr),
      .csr_wr          (csr_wr),
      .csr_unit        (csr_unit),
      .csr_id          (csr_id),
      .csr_hi          (csr_hi),
      .csr_full32      (csr_full32),
      .csr_imm16       (csr_imm16),
      .csr_wdata32     (csr_wdata32),
      .wc_shadow_full  (wc_shadow_full),
      .wc1_reserved     (wc1_reserved),
      .wc_rx_read       (wc_rx_read),
      .wc_read_raw      (wc_read_raw),
      .wc_start_mask   (wc_start_mask),
      .wc_stop_mask    (wc_stop_mask),
      .wc_load_mask    (wc_load_mask),
      .wc_load_data    (wc_load_data),
      .wc0_payload(wc_rx_pay[0]), .wc0_raw(wc_rx_raw[0]), .wc0_match(wc_match_ok[0]), .wc0_err(wc_err[0]),
      .wc1_payload(wc_rx_pay[1]), .wc1_raw(wc_rx_raw[1]), .wc1_match(wc_match_ok[1]), .wc1_err(wc_err[1]),
      .wc2_payload(wc_rx_pay[2]), .wc2_raw(wc_rx_raw[2]), .wc2_match(wc_match_ok[2]), .wc2_err(wc_err[2]),
      .wc3_payload(wc_rx_pay[3]), .wc3_raw(wc_rx_raw[3]), .wc3_match(wc_match_ok[3]), .wc3_err(wc_err[3]),
      .start_learn     (start_learn),
      .learn_pin1      (learn_pin1),
      .learn_pin2      (learn_pin2),
      .learn_nframes   (learn_nframes),
      .apply_learn_mask(apply_learn_mask),
      .apply_tx_pin    (apply_tx_pin),
      .apply_mode      (apply_mode),
      .learn_resp_delay(learn_resp_delay),
      .observe_data    ({aff_error, aff_status[31:28], learn_idle_lvl, learn_t_min}),
      .crc_feed_start  (crc_feed_start),
      .crc_feed_data   (crc_feed_data),
      .crc_feed_nbits  (crc_feed_nbits),
      .crc_busy        (crc_busy),
      .crc_out         (crc_out),
      .fifo0_dout      (fifo0_dout),
      .fifo0_empty     (fifo0_empty),
      .fifo0_pop       (fifo0_pop_fsm),
      .fifo3_dout      (fifo3_dout),
      .fifo3_empty     (fifo3_empty),
      .fifo3_pop       (fifo3_pop_fsm),
      .fifo1_full      (fifo1_full),
      .fifo1_push      (fifo1_push_fsm),
      .fifo1_din       (fifo1_din_fsm),
      .fifo2_full      (fifo2_full),
      .fifo2_push      (fifo2_push_fsm),
      .fifo2_din       (fifo2_din_fsm)
  );

  iscpe_host_spi u_spi (
      .clk              (clk),
      .rst_n            (rst_n),
      .spi_sck          (ui_in[0]),
      .spi_mosi         (ui_in[1]),
      .spi_cs_n         (ui_in[2]),
      .spi_miso         (spi_miso),
      .fsm_run          (fsm_run),
      .fsm_start_pulse  (fsm_start_pulse),
      .soft_rst_all     (soft_rst_all),
      .irq_en           (irq_en),
      .fsm_halted       (fsm_halted),
      .fsm_pc           (fsm_pc),
      .learn_done       (learn_done_lvl),
      .aff_status       (aff_status),
      .status_flags     ({wc1_reserved, rx_overrun, reflex_rejected}),
      .fifo0_full       (fifo0_full),
      .fifo1_empty      (fifo1_empty),
      .fifo2_empty      (fifo2_empty),
      .host_sram_wen    (host_sram_wen),
      .host_sram_ren    (host_sram_ren),
      .host_sram_addr   (host_sram_addr),
      .host_sram_wdata  (host_sram_wdata),
      .sram_rdata       (sram_rdata),
      .fifo0_push       (fifo0_push_spi),
      .fifo0_din        (fifo0_din_spi),
      .fifo3_push       (fifo3_push_spi),
      .fifo3_din        (fifo3_din_spi),
      .fifo1_pop        (fifo1_pop_spi),
      .fifo1_dout       (fifo1_dout),
      .fifo2_pop        (fifo2_pop_spi),
      .fifo2_dout       (fifo2_dout),
      .learn_t_min      (learn_t_min),
      .learn_idle_lvl   (learn_idle_lvl),
      .learn_len        (learn_len),
      .learn_static_mask(learn_static_mask),
      .learn_static_val (learn_static_val)
  );

  // Flat parallel per-pin ownership mux (constant index comparators per pin)
  reg [18:0] next_out;
  reg [18:0] next_oe;
  integer p, wci;
  always @(*) begin
    for (p = 0; p < 19; p = p + 1) begin
      next_out[p] = pin_out_ovr[p];
      next_oe[p]  = pin_oe_ovr[p];
      for (wci = 0; wci < 4; wci = wci + 1) begin
        if (wc_owns_data[wci] && (wc_data_pin[wci] == p[4:0])) begin
          next_out[p] = wc_out_data[wci];
          next_oe[p]  = wc_oe_data[wci];
        end
        if (wc_owns_clk[wci] && (wc_clk_pin[wci] == p[4:0])) begin
          next_out[p] = wc_out_clk[wci];
          next_oe[p]  = wc_oe_clk[wci];
        end
      end
    end
    // Unit 7 owns P0 exclusively, including while learning or abstaining.
    // Mask idle drive, firmware pin overrides and all other cell outputs.
    if (aff_enabled || (aff_control && csr_cfg16[1:0] != 0 && !reflex_active && !reflex_pending)) begin
      next_out[0] = wc_out_data[1];
      next_oe[0] = aff_tx && !wc_ev_done[1] && wc_oe_data[1] && !soft_rst_all;
    end
    next_oe[12:8]  = 5'b00000;
    next_oe[18:13] = 6'b111111;
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      sync1   <= 19'h7FFFF;
      sync2   <= 19'h7FFFF;
      pad_out <= 19'd0;
      pad_oe  <= 19'd0;
    end else begin
      sync1   <= pins_raw;
      sync2   <= sync1;
      pad_out <= next_out;
      pad_oe  <= next_oe;
    end
  end

  wire host_irq = irq_en && (fsm_halted || !fifo1_empty || !fifo2_empty || learn_done_lvl);
  wire _unused  = &{ena, wc_byte_match[3], wc_byte_match[1], wc_affine_tx[3:2], wc_affine_tx[0], wc_tx_ready[3:2], wc_tx_ready[0], fifo3_full, wc_ev_err, wc_ev_match[3:2], wc_ev_edge[3:2], pad_oe[18:8], pad_out[12:8], csr_id[5], 1'b0};

  assign uio_out = pad_out[7:0];
  assign uio_oe  = pad_oe[7:0];
  assign uo_out  = {pad_out[18:13], host_irq, spi_miso};

endmodule

`default_nettype wire
