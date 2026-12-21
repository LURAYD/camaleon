`timescale 1ns/1ps
`default_nettype none
// SPDX-License-Identifier: Apache-2.0
// Exercise real 16-bit timer rollovers without host or per-tick Python overhead.
module tb_bounds;
  localparam integer T = 16384;
  reg clk = 0, rst_n = 0;
  always #10 clk = !clk;
  reg [18:0] pins = 19'h7ffff;
  reg [15:0] value = 0;
  reg [4:0] id = 0;
  reg write_wc = 0, write_learn = 0, start = 0;
  reg start_wc = 0;
  wire [15:0] learned_t, response_delay;
  wire done;
  integer errors = 0;

  iscpe_wire_cell wc (
    .clk(clk), .rst_n(rst_n), .soft_rst(1'b0), .pins_in_sync(pins),
    .csr_wr(write_wc), .csr_id(id), .csr_imm16(value), .csr_hi(1'b0),
    .csr_full32(1'b0), .csr_wdata32(32'd0), .apply_learn(1'b0),
    .learn_tx_pin(5'd0), .learn_mode(3'd0), .learn_t_min(16'd0),
    .learn_len(6'd0), .learn_idle_lvl(1'b1), .learn_static_val(32'd0),
    .learn_static_mask(32'd0), .cmd_start(start_wc), .cmd_stop(1'b0),
    .load_tx(1'b0), .load_tx_data(32'd0), .rx_consume(1'b0), .rx_read_raw(1'b0)
  );
  iscpe_learn learner (
    .clk(clk), .rst_n(rst_n), .soft_rst(1'b0), .pins_in_sync(pins),
    .csr_wr(write_learn), .csr_id(id[2:0]), .csr_imm16(value),
    .start_learn(start), .start_pin1(5'd0), .start_pin2(5'd1),
    .start_nframes(4'd1), .t_min(learned_t), .learn_done_lvl(done),
    .resp_delay(response_delay)
  );

  // Compare the registered address to its original combinational definition.
  always @(negedge clk) begin
    if (rst_n && wc.logical_idx !== (wc.bit_order ? wc.frame_len - 6'd1 - wc.bit_idx : wc.bit_idx)) begin
      $display("FAIL logical index %d at bit %d length %d", wc.logical_idx, wc.bit_idx, wc.frame_len);
      $finish_and_return(1);
    end
  end

  task check_period;
    input [15:0] period;
    input [7:0] delta;
    input [15:0] expected;
    begin
      write_wc=1; id=9; value=period; @(negedge clk);
      id=25; value={8'd0,delta}; @(negedge clk);
      write_wc=0;
      if (wc.eff_period !== expected) begin
        $display("FAIL period=%d delta=%d got=%d expected=%d",period,$signed(delta),wc.eff_period,expected);
        errors=errors+1;
      end
    end
  endtask

  initial begin
    repeat (2) @(negedge clk);
    rst_n=1;
    write_wc=1; id=22; value=1; @(negedge clk);
    check_period(65535,1,65535);
    check_period(65534,127,65535);
    check_period(65534,1,65535);
    check_period(65535,-128,65407);
    check_period(10,-128,2);
    check_period(40,-7,33);

    // Exercise reverse indexing across stuffing, a live resize, and restart.
    write_wc=1; id=22; value=0; @(negedge clk);
    id=7; value=1; @(negedge clk);
    id=9; value=4; @(negedge clk);
    id=8; value=1; @(negedge clk);
    id=30; value=2; @(negedge clk);
    write_wc=0; start_wc=1; @(negedge clk); start_wc=0;
    repeat (9) @(negedge clk);
    if (wc.stuff_slot !== 1 || wc.logical_idx !== 5) $finish_and_return(1);
    write_wc=1; id=16; value=12; @(negedge clk);
    id=8; value=0; @(negedge clk);
    write_wc=0; repeat (6) @(negedge clk);
    write_wc=1; id=8; value=1; @(negedge clk);
    write_wc=0; start_wc=1; @(negedge clk); start_wc=0;
    repeat (80) @(negedge clk);
    if (wc.active !== 0 || wc.bit_idx !== 12) $finish_and_return(1);

    // A 65539-clock pulse must not alias to a three-clock histogram entry.
    start=1; @(negedge clk); start=0;
    repeat (65536) @(negedge clk);
    pins[0]=0; repeat (3) @(negedge clk);
    if (learner.valid_pulses !== 0) begin
      $display("FAIL unrepresentable pulse added to histogram");
      errors=errors+1;
    end
    pins[0]=1;
    // Four equal pulse widths. The first edge needs three stable samples.
    write_learn=1; id=3; value=4; @(negedge clk);
    write_learn=0; start=1; @(negedge clk); start=0;
    repeat (T-3) @(negedge clk);
    repeat (4) begin
      pins[0]=!pins[0];
      repeat (T) @(negedge clk);
    end
    // The last filtered edge occurred T-3 clocks ago.
    repeat (3*T+2) @(negedge clk);
    if (learned_t !== 0) begin
      $display("FAIL calibration ended before 4*T");
      errors=errors+1;
    end
    @(negedge clk);
    if (learned_t !== T[15:0]) begin
      $display("FAIL T_MIN=%d",learned_t);
      errors=errors+1;
    end
    pins[0]=0; repeat (T) @(negedge clk);
    pins[0]=1; repeat (3) @(negedge clk);
    // The secondary edge reaches the three-sample filter exactly at EOP.
    repeat (4*T-3) @(negedge clk);
    pins[1]=0; repeat (2) @(negedge clk);
    if (done !== 0) begin
      $display("FAIL capture ended before 4*T");
      errors=errors+1;
    end
    @(negedge clk);
    if (done !== 1) begin
      $display("FAIL missing EOP at 4*T");
      errors=errors+1;
    end
    if (response_delay !== 16'hffff) begin
      $display("FAIL response delay wrapped to %d", response_delay);
      errors=errors+1;
    end
    if (errors) $finish_and_return(1);
    $display("PASS FUZZ saturation and LEARN calibration/capture at 65536 clocks");
    $finish;
  end
endmodule
`default_nettype wire
