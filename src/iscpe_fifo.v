/*
 * Parameterized synchronous ring FIFO (32-bit, simultaneous push/pop, soft_rst).
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module iscpe_fifo #(
    parameter DEPTH = 8,
    parameter WIDTH = 32,
    parameter ADDR_W = 3,
    parameter REGISTERED_PRODUCER = 0
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              soft_rst,
    input  wire              push,
    input  wire [WIDTH-1:0]  din,
    input  wire              pop,
    output wire [WIDTH-1:0]  dout,
    output wire              empty,
    output wire              full
);

  reg [WIDTH-1:0] mem [0:DEPTH-1];
  reg [ADDR_W-1:0] wr_ptr;
  reg [ADDR_W-1:0] rd_ptr;
  reg [ADDR_W:0]   count;

  localparam [ADDR_W-1:0] ADDR_ONE = {{(ADDR_W-1){1'b0}}, 1'b1};
  localparam [ADDR_W:0]   CNT_ONE  = {{ADDR_W{1'b0}}, 1'b1};
  localparam [ADDR_W-1:0] LAST_PTR = DEPTH[ADDR_W-1:0] - ADDR_ONE;

  assign empty = (count == {(ADDR_W+1){1'b0}});
  wire full_now = (count == DEPTH[ADDR_W:0]);
  assign dout  = mem[rd_ptr];

  wire do_push = push && !full_now;
  wire do_pop  = pop && !empty;

  // The FSM issues a registered push for the following edge. Reserve the
  // current push and credit a simultaneous pop when checking the next issue.
  wire last_free = (count == (DEPTH[ADDR_W:0] - CNT_ONE));
  assign full = (REGISTERED_PRODUCER != 0)
              ? (!do_pop && (full_now || (push && last_free))) : full_now;

  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      wr_ptr <= {ADDR_W{1'b0}};
      rd_ptr <= {ADDR_W{1'b0}};
      count  <= {(ADDR_W+1){1'b0}};
      for (i = 0; i < DEPTH; i = i + 1) begin
        mem[i] <= {WIDTH{1'b0}};
      end
    end else if (soft_rst) begin
      wr_ptr <= {ADDR_W{1'b0}};
      rd_ptr <= {ADDR_W{1'b0}};
      count  <= {(ADDR_W+1){1'b0}};
    end else begin
      if (do_push) begin
        mem[wr_ptr] <= din;
        wr_ptr <= (wr_ptr == LAST_PTR) ? {ADDR_W{1'b0}} : (wr_ptr + ADDR_ONE);
      end
      if (do_pop) begin
        rd_ptr <= (rd_ptr == LAST_PTR) ? {ADDR_W{1'b0}} : (rd_ptr + ADDR_ONE);
      end
      if (do_push && !do_pop) begin
        count <= count + CNT_ONE;
      end else if (!do_push && do_pop) begin
        count <= count - CNT_ONE;
      end
    end
  end

endmodule

`default_nettype wire
