`default_nettype none
// SPDX-License-Identifier: Apache-2.0
// Reduce {x,1} and its paired response over GF(2), one pivot per clock.
// A start accepted at n gives a one-clock result at n+9, even on a miss.
module affine_reply (
    input wire clk, rst_n, start, train,
    input wire [7:0] x, y,
    output reg busy, done, allow,
    output wire [7:0] reply,
    output reg conflict,
    output reg [3:0] rank
);
  reg [8:0] valid, vx;
  reg [7:0] vy;
  reg [3:0] col;
  reg learning, missing;
  // vy holds the last reduced byte through the entire valid cycle.
  assign reply = allow ? vy : 8'd0;
  wire [15:0] rows [0:8];
  wire [15:0] tail = {vx[8:1], vy};
  wire hit = vx[0] && valid[col];
  wire absent = vx[0] && !valid[col];
  wire insert = busy && learning && !conflict && absent;
  wire [15:0] reduced = insert ? 16'd0 : hit ? (tail ^ rows[col]) : tail;

  // The leading zeros and the pivot one need no storage. Row i holds
  // 8-i remaining coefficients and 8 response bits. Only valid rows matter.
  genvar i;
  generate
    for (i = 0; i < 9; i = i + 1) begin : basis
      reg [15-i:0] data;
      always @(posedge clk)
        if (insert && col == i[3:0]) data <= tail[15-i:0];
      assign rows[i] = {{i{1'b0}}, data};
    end
  endgenerate

  always @(posedge clk) begin
    if (!rst_n) begin
      valid <= 0;
      rank <= 0;
      conflict <= 0;
      busy <= 0;
      done <= 0;
      allow <= 0;
      col <= 0;
      vx <= 0;
      vy <= 0;
      learning <= 0;
      missing <= 0;
    end else begin
      done <= 0;
      allow <= 0;
      if (!busy) begin
        if (start) begin
          busy <= 1;
          learning <= train;
          missing <= 0;
          vx <= {x, 1'b1};
          vy <= train ? y : 8'd0;
          col <= 0;
        end
      end else begin
        if (insert) begin
          valid[col] <= 1;
          rank <= rank + 4'd1;
        end
        if (absent && !learning) missing <= 1;
        vx <= {1'b0, reduced[15:8]};
        vy <= reduced[7:0];
        if (col == 8) begin
          busy <= 0;
          done <= 1;
          if (learning) begin
            if (reduced[7:0] != 0) conflict <= 1;
          end else if (!missing && !absent && !conflict) begin
            allow <= 1;
          end
        end else col <= col + 4'd1;
      end
    end
  end
endmodule

// One outstanding transaction. Only WC0 and WC2 completions are inputs.
// WC1 and the P0 output are shared with the original direct-reply path.
module iscpe_affine (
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
  wire launch = request && query && (cycles >= 11) && tx_ready;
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

  affine_reply core (
      .clk(clk), .rst_n(rst_n && !soft_rst), .start(paired || launch),
      .train(mode == TRAIN), .x(paired ? saved : x), .y(y),
      .busy(core_busy), .done(done), .allow(allow), .reply(reply),
      .conflict(conflict), .rank(rank)
  );

  // Management writes cannot preempt an in-flight transfer. An error
  // arriving with an ACK wins. Only reset unlocks a contradictory basis.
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
        // No output or pairing across an ambiguous mode boundary.
        if (mode == CHECK || (mode == TRAIN && state == CALC)) poisoned <= 1;
        state <= IDLE;
      end else case (state)
        IDLE: if (enabled && incoming) begin
          if (core_busy || (req && ans)) reason <= COLLISION;
          else if (blocked) reason <= BLOCKED;
          else if (ans) reason <= ORPHAN;
          else if (!req_ok) reason <= BAD_FRAME;
          else if (query) begin
            if (cycles < 11) reason <= TOO_SOON;
            else if (!tx_ready) reason <= UNAVAILABLE;
            else begin
              // The last tick is the top-level output register.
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
          // A matching answer on the final allowed clock is in-window.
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
