`timescale 1ns/1ps
`default_nettype none
module tb_table_compare;
  reg clk = 0;
  always #10 clk = ~clk;

  reg rst_n, soft_rst, cfg;
  reg [5:0] id;
  reg [15:0] value;
  reg req, ans, req_ok, ans_ok;
  reg [7:0] x, y;
  reg tx_ready, tx_done;

  wire aff_en, aff_res, aff_tx, aff_fire, aff_result, aff_err;
  wire [7:0] aff_pay;
  wire [31:0] aff_status;

  wire tbl_en, tbl_res, tbl_tx, tbl_fire, tbl_result, tbl_err;
  wire [7:0] tbl_pay;
  wire [31:0] tbl_status;

  iscpe_affine dut_aff (
      .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
      .cfg(cfg), .id(id), .value(value),
      .req(req), .ans(ans), .req_ok(req_ok), .ans_ok(ans_ok),
      .x(x), .y(y), .direct_busy(1'b0), .tx_ready(tx_ready), .tx_done(tx_done),
      .enabled(aff_en), .reserve(aff_res), .tx(aff_tx), .fire(aff_fire),
      .payload(aff_pay), .status(aff_status), .result(aff_result), .error(aff_err)
  );

  iscpe_table dut_tbl (
      .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
      .cfg(cfg), .id(id), .value(value),
      .req(req), .ans(ans), .req_ok(req_ok), .ans_ok(ans_ok),
      .x(x), .y(y), .direct_busy(1'b0), .tx_ready(tx_ready), .tx_done(tx_done),
      .enabled(tbl_en), .reserve(tbl_res), .tx(tbl_tx), .fire(tbl_fire),
      .payload(tbl_pay), .status(tbl_status), .result(tbl_result), .error(tbl_err)
  );

  function [7:0] crc8_aff(input [7:0] d);
    integer k;
    reg [7:0] c;
    begin
      c = d ^ 8'hA5;
      for (k = 0; k < 8; k = k + 1)
        c = (c[7]) ? ((c << 1) ^ 8'h07) : (c << 1);
      crc8_aff = c ^ 8'h3C;
    end
  endfunction

  task step;
    begin
      @(posedge clk);
      #1;
    end
  endtask

  task write_cfg(input [5:0] wid, input [15:0] wval);
    begin
      cfg = 1; id = wid; value = wval;
      step();
      cfg = 0;
    end
  endtask

  task train_pair(input [7:0] px, input [7:0] py);
    begin
      req = 1; req_ok = 1; x = px;
      step();
      req = 0;
      step();
      ans = 1; ans_ok = 1; y = py;
      step();
      ans = 0;
      repeat (11) step();
    end
  endtask

  integer i, aff_hits, tbl_hits, aff_lat, tbl_lat, cyc;
  reg [7:0] basis [0:8];

  initial begin
    rst_n = 0; soft_rst = 0; cfg = 0; id = 0; value = 0;
    req = 0; ans = 0; req_ok = 0; ans_ok = 0; x = 0; y = 0;
    tx_ready = 1; tx_done = 0;
    repeat (3) step();
    rst_n = 1;
    step();

    // Train both units with exact same 9 independent pairs of CRC8-affine
    basis[0] = 8'h00; basis[1] = 8'h01; basis[2] = 8'h02;
    basis[3] = 8'h04; basis[4] = 8'h08; basis[5] = 8'h10;
    basis[6] = 8'h20; basis[7] = 8'h40; basis[8] = 8'h80;

    write_cfg(6'd1, 16'd32);
    write_cfg(6'd0, 16'd1); // TRAIN
    for (i = 0; i < 9; i = i + 1)
      train_pair(basis[i], crc8_aff(basis[i]));

    // Set RESPOND with deadline = 11 for affine, deadline = 3 for table (minimums)
    // For fair query comparison at same deadline, first test min latency, then sweep 256 queries
    write_cfg(6'd1, 16'd11);
    write_cfg(6'd0, 16'd3); // RESPOND

    aff_hits = 0; tbl_hits = 0;
    aff_lat = -1; tbl_lat = -1;
    for (i = 0; i < 256; i = i + 1) begin
      write_cfg(6'd2, 16'd3); // ack
      req = 1; req_ok = 1; x = i[7:0];
      step();
      req = 0;
      for (cyc = 1; cyc <= 14; cyc = cyc + 1) begin
        if (aff_fire) begin
          if (aff_pay !== crc8_aff(i[7:0])) $fatal(1, "aff mismatch");
          aff_hits = aff_hits + 1;
          if (aff_lat < 0) aff_lat = cyc;
        end
        if (tbl_fire) begin
          if (tbl_pay !== crc8_aff(i[7:0])) $fatal(1, "tbl mismatch");
          tbl_hits = tbl_hits + 1;
          if (tbl_lat < 0) tbl_lat = cyc;
        end
        tx_done = aff_tx || tbl_tx;
        step();
        tx_done = 0;
      end
    end

    $display("AFTER_9_PAIRS: affine_hits=%0d/256 (fire_cyc=%0d) table_hits=%0d/256 (fire_cyc=%0d)",
             aff_hits, aff_lat, tbl_hits, tbl_lat);
    if (aff_hits !== 256 || tbl_hits !== 9) $fatal(1, "Unexpected coverage counts");

    // Check minimum lookup latency supported by table baseline (deadline=3)
    write_cfg(6'd1, 16'd3);
    req = 1; req_ok = 1; x = 8'h00;
    step();
    req = 0;
    tbl_lat = -1;
    for (cyc = 1; cyc <= 5; cyc = cyc + 1) begin
      if (tbl_fire && tbl_lat < 0) tbl_lat = cyc;
      tx_done = tbl_tx;
      step();
      tx_done = 0;
    end
    $display("MIN_FIRE_LATENCY: affine_min_deadline=11 (fire_cyc=10+1reg) table_min_deadline=3 (fire_cyc=%0d+1reg)", tbl_lat);
    $finish;
  end
endmodule
`default_nettype wire
