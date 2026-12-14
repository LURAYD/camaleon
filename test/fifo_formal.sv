// SPDX-License-Identifier: Apache-2.0
// One bit per word suffices here: the FIFO never branches on data.
module fifo_formal(input wire clk, soft_rst, request, data, pop);
  reg rst_n = 0;
  reg push, din;
  wire dout, empty, stall;
  iscpe_fifo #(.WIDTH(1), .REGISTERED_PRODUCER(1)) fifo (
    .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
    .push(push), .din(din), .pop(pop), .dout(dout),
    .empty(empty), .full(stall)
  );

  // Reference queue includes the outstanding issue. A pop can only
  // consume a word already committed to storage before this edge.
  reg [7:0] queue;
  reg [3:0] used;
  wire readable = used > {3'b0, push};
  wire take = readable && pop;
  wire [3:0] remaining = used - {3'b0, take};
  wire issue = request && !stall;
  wire [7:0] shifted = take ? queue >> 1 : queue;
  always @(posedge clk) begin
    rst_n <= 1;
    if (!rst_n || soft_rst) begin
      push <= 0;
      din <= 0;
      queue <= 0;
      used <= 0;
    end else begin
      assert (used <= 8);
      assert (!push || used != 0);
      assert (empty == !readable);
      assert (stall == (remaining == 8));
      if (readable) assert (dout == queue[0]);
      push <= issue;
      din <= data;
      used <= remaining + {3'b0, issue};
      queue <= shifted | ((issue && data) ? (8'b1 << remaining) : 8'b0);
    end
  end
endmodule
