`default_nettype none
`timescale 1ns / 1ps

module tb ();

  initial begin
    $dumpfile("tb.fst");
`ifdef GL_TEST
    $dumpvars(1, tb);  // only the top-level ports: the full netlist would be a huge dump
`else
    $dumpvars(0, tb);
`endif
    #1;
  end

  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // The IHP gate-level netlist has no power pins, as in the ttihp template.
  tt_um_lurayd_camaleon user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  // Internal probes read by test.py, under the name each netlist gives them.
`ifdef GL_TEST
  wire probe_halted    = user_project.fsm_halted;
  wire probe_ev_done0  = user_project.\gen_wc[0].u_wc.ev_done ;
  wire probe_ev_match0 = user_project.\gen_wc[0].u_wc.ev_match ;
  wire probe_pop0      = user_project.fifo0_pop_fsm;
  wire probe_overrun   = user_project.rx_overrun;
`else
  wire probe_halted    = user_project.fsm_halted;
  wire probe_ev_done0  = user_project.wc_ev_done[0];
  wire probe_ev_match0 = user_project.wc_ev_match[0];
  wire probe_pop0      = user_project.fifo0_pop_fsm;
  wire probe_overrun   = user_project.rx_overrun;
`endif

endmodule
