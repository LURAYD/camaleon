`timescale 1ns/1ps
`default_nettype none
// SPDX-License-Identifier: Apache-2.0
// Cycle-level checks of the unit 7 interface, independent of the WC datapaths.
module tb_affine_control;
  reg clk=0, rst_n=0, soft_rst=0, cfg=0, req=0, ans=0, ready=1, tx_done=0;
  reg [5:0] id=0;
  reg [15:0] value=0;
  wire enabled, reserved, tx, fire, result, error;
  wire [7:0] payload;
  wire [31:0] status;
  integer k, r;
  always #10 clk = !clk;
  iscpe_affine dut (
      .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
      .cfg(cfg), .id(id), .value(value), .req(req), .ans(ans),
      .req_ok(1'b1), .ans_ok(1'b1), .x(8'h35), .y(8'hA7),
      .direct_busy(1'b0), .tx_ready(ready), .tx_done(tx_done),
      .enabled(enabled), .reserve(reserved), .tx(tx), .fire(fire),
      .payload(payload), .status(status), .result(result), .error(error)
  );
  task check_ok;
    input condition;
    begin
      if (condition !== 1'b1) begin
        $display("FAIL t=%t status=%h fire=%b payload=%h", $time, status, fire, payload);
        $finish_and_return(1);
      end
    end
  endtask
  task tick;
    begin @(negedge clk); end
  endtask
  task write;
    input [5:0] addr;
    input [15:0] data;
    begin id=addr; value=data; cfg=1; tick; cfg=0; end
  endtask
  task reset_unit;
    input use_soft;
    begin
      rst_n=use_soft; soft_rst=use_soft; tick;
      check_ok(status==0 && !enabled && !reserved && !tx && !fire && !result && !error);
      rst_n=1; soft_rst=0;
    end
  endtask
  task request;
    begin req=1; tick; req=0; end
  endtask
  task prepare;
    begin
      write(0,1); write(1,1);
      request; ans=1; tick; ans=0;
      repeat(10) tick;
      check_ok(result && !error && status[31:28]==1 && status[15:8]==1);
      write(2,3); write(1,16); write(0,3);
    end
  endtask
  initial begin
    reset_unit(0);
    write(0,1); write(1,2);
    ans=1; tick; ans=0; check_ok(status[19:16]==2);
    write(2,3); request; repeat(2) tick;
    check_ok(status[19:16]==3 && !result);
    write(2,3); req=1; ans=1; tick; req=0; ans=0;
    check_ok(status[19:16]==4 && status[31:28]==0);
    write(2,3); request; request; check_ok(status[19:16]==4 && status[31:28]==0);
    reset_unit(1); prepare;
    ready=0; request; ready=1;
    check_ok(status[19:16]==5 && !reserved);
    write(2,3); write(1,10); request; check_ok(status[19:16]==6);
    write(2,3); write(1,16); request;
    repeat(14) begin check_ok(reserved && !fire); tick; end
    check_ok(fire && payload==8'hA7);
    // A second request on the launch edge cancels both.
    req=1; #1; check_ok(!fire); tick; req=0;
    check_ok(error && status[19:16]==4 && status[7:0]==0 && !tx);
    write(2,3); request;
    repeat(14) begin check_ok(reserved && !fire); tick; end
    check_ok(fire && payload==8'hA7); tick;
    check_ok(tx && reserved && status[7:0]==1 && !fire);
    tx_done=1; tick; tx_done=0;
    check_ok(result && !reserved && !error);

    for (r=0; r<2; r=r+1) begin
      for (k=0; k<=16; k=k+1) begin
        reset_unit(r[0]); prepare;
        req=1;
        if (k>0) begin tick; req=0; repeat(k-1) tick; end
        reset_unit(r[0]); req=0;
        repeat(18) begin tick; check_ok(status==0 && !tx && !fire); end
      end
    end
    $display("PASS affine control, launch collision, 34 reset offsets");
    $finish;
  end
endmodule
`default_nettype wire
