`default_nettype none
// SPDX-License-Identifier: Apache-2.0
// Fair 256x8 lookup-table baseline matching affine_reply and iscpe_affine interfaces.
// Stores explicit (x -> y) pairs in 256x8-bit registers + 256 valid bits (no reset on data).

module table_reply (
    input wire clk, rst_n, start, train,
    input wire [7:0] x, y,
    output wire busy,
    output reg done, allow,
    output reg [7:0] reply,
    output reg conflict,
    output reg [8:0] entries,
    output wire [3:0] rank
);
  reg [7:0] table_mem [0:255];
  reg [255:0] valid;

  assign busy = 1'b0;
  assign rank = (entries > 9'd15) ? 4'd15 : entries[3:0];

  always @(posedge clk) begin
    if (!rst_n) begin
      valid <= 256'd0;
      conflict <= 1'b0;
      done <= 1'b0;
      allow <= 1'b0;
      reply <= 8'd0;
      entries <= 9'd0;
    end else begin
      done <= 1'b0;
      allow <= 1'b0;
      reply <= 8'd0;
      if (start) begin
        done <= 1'b1;
        if (train) begin
          if (!conflict) begin
            if (valid[x]) begin
              if (table_mem[x] != y) conflict <= 1'b1;
            end else begin
              table_mem[x] <= y;
              valid[x] <= 1'b1;
              entries <= entries + 9'd1;
            end
          end
        end else if (valid[x] && !conflict) begin
          allow <= 1'b1;
          reply <= table_mem[x];
        end
      end
    end
  end
endmodule

module iscpe_table (
    input wire clk, rst_n, soft_rst,
    input wire cfg,
    input wire [5:0] id,
    input wire [15:0] value,
    input wire req, ans, req_ok, ans_ok,
    input wire [7:0] x, y,
    input wire direct_busy, tx_ready, tx_done,
    output wire enabled, reserve, tx, fire,
    output wire [7:0] payload,
    output wire [31:0] status,
    output reg result,
    output wire error
);
  localparam [1:0] OFF=0, TRAIN=1, CHECK=2, RESPOND=3;
  localparam [2:0] IDLE=0, PAIR=1, CALC=2, HOLD=3, SEND=4;
  localparam [3:0] BAD_FRAME=1, ORPHAN=2, TIMEOUT=3, COLLISION=4,
                   UNAVAILABLE=5, TOO_SOON=6, UNCOVERED=7, CONFLICT=8,
                   MISMATCH=9, CONFIG_BUSY=10, BLOCKED=11;
  reg [1:0] mode;
  reg [2:0] state;
  reg [15:0] cycles, timer;
  reg [7:0] saved, pairs, replies;
  reg [3:0] reason;
  reg poisoned;

  wire core_busy, done, allow, conflict;
  wire [7:0] reply;
  wire [8:0] entries;
  wire [3:0] rank;
  wire control = cfg && (id == 0);
  wire ack = cfg && (id == 2);
  wire query = mode == RESPOND;
  wire blocked = conflict || poisoned;
  wire occupied = (state != IDLE) || core_busy;
  wire incoming = req || ans;
  wire bad_control = control && (occupied || direct_busy || incoming);
  wire request = enabled && req && !ans && req_ok && !blocked &&
                 !occupied && !control;
  // Lookup takes 1 clock -> earliest pad launch is 3 clocks after acceptance.
  wire launch = request && query && (cycles >= 3) && tx_ready;
  wire paired = (state == PAIR) && ans && ans_ok && !req && !control;
  wire computing = (state == CALC) || (state == HOLD);

  assign enabled = mode != OFF;
  assign tx = state == SEND;
  assign reserve = launch || (query && computing) || tx;
  assign error = reason != 0;
  assign status = {rank, mode, blocked, occupied,
                   result, error, conflict, poisoned, reason, pairs, replies};
  assign payload = (state == HOLD) ? saved : reply;
  assign fire = query && !blocked && !incoming && !control && (timer == 1) &&
                ((state == HOLD) || ((state == CALC) && done && allow));

  table_reply core (
      .clk(clk), .rst_n(rst_n && !soft_rst), .start(paired || launch),
      .train(mode == TRAIN), .x(paired ? saved : x), .y(y),
      .busy(core_busy), .done(done), .allow(allow), .reply(reply),
      .conflict(conflict), .entries(entries), .rank(rank)
  );

  always @(posedge clk) begin
    if (!rst_n || soft_rst) begin
      mode <= OFF;
      state <= IDLE;
      cycles <= 16'd256;
      timer <= 0;
      saved <= 0;
      pairs <= 0;
      replies <= 0;
      reason <= 0;
      result <= 0;
      poisoned <= 0;
    end else begin
      if (ack) begin
        if (value[0]) result <= 0;
        if (value[1]) reason <= 0;
      end
      if (cfg && (id == 1)) cycles <= value;
      if (bad_control) reason <= CONFIG_BUSY;
      else if (control) mode <= value[1:0];

      if (enabled && incoming && (state != IDLE) &&
          !((state == PAIR) && ans && !req)) begin
        reason <= COLLISION;
        if (mode == CHECK || (mode == TRAIN && state == CALC)) poisoned <= 1;
        if (!tx) state <= IDLE;
        else if (tx_done) begin
          state <= IDLE;
          result <= 1;
        end
      end else if (control && !tx && (occupied || incoming)) begin
        if (mode == CHECK || (mode == TRAIN && state == CALC)) poisoned <= 1;
        state <= IDLE;
      end else case (state)
        IDLE: if (enabled && incoming) begin
          if (core_busy || (req && ans)) reason <= COLLISION;
          else if (blocked) reason <= BLOCKED;
          else if (ans) reason <= ORPHAN;
          else if (!req_ok) reason <= BAD_FRAME;
          else if (query) begin
            if (cycles < 3) reason <= TOO_SOON;
            else if (!tx_ready) reason <= UNAVAILABLE;
            else begin
              timer <= cycles - 16'd1;
              state <= CALC;
            end
          end else if (cycles == 0) reason <= TIMEOUT;
          else begin
            saved <= x;
            timer <= cycles;
            state <= PAIR;
          end
          if (mode == CHECK && (ans || !req_ok || cycles == 0)) poisoned <= 1;
        end
        PAIR: begin
          if (ans && ans_ok) begin
            saved <= y;
            state <= CALC;
          end else if (ans || timer == 1) begin
            reason <= ans ? BAD_FRAME : TIMEOUT;
            if (mode == CHECK) poisoned <= 1;
            state <= IDLE;
          end else timer <= timer - 16'd1;
        end
        CALC: begin
          if (query) timer <= timer - 16'd1;
          if (done) begin
            if (!query) begin
              state <= IDLE;
              if (conflict) reason <= CONFLICT;
              else if (mode == CHECK && (!allow || reply != saved)) begin
                reason <= allow ? MISMATCH : UNCOVERED;
                poisoned <= 1;
              end else begin
                result <= 1;
                if (mode == TRAIN && pairs != 255) pairs <= pairs + 8'd1;
              end
            end else if (!allow) begin
              state <= IDLE;
              reason <= UNCOVERED;
            end else if (fire) state <= SEND;
            else begin
              saved <= reply;
              state <= HOLD;
            end
          end
        end
        HOLD: if (fire) state <= SEND;
              else timer <= timer - 16'd1;
        SEND: if (tx_done) begin
          state <= IDLE;
          result <= 1;
        end
        default: state <= IDLE;
      endcase
      if (fire && replies != 255) replies <= replies + 8'd1;
    end
  end
endmodule
`default_nettype wire
