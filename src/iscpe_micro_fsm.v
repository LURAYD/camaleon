/*
 * 32-bit Binary Micro-FSM Transaction Orchestrator (512x32 SRAM).
 * Matches model/micro_fsm.py cycle-for-cycle (1-cycle SRAM prefetch, shadow & CRC stalls, CSR bus).
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module iscpe_micro_fsm (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,

    // Host control
    input  wire        host_run,
    input  wire        host_start_pulse,
    output reg         halted,
    output reg  [ 8:0] pc,

    // 1-port SRAM read interface
    output wire [ 8:0] sram_addr,
    output wire        sram_ren,
    input  wire [31:0] sram_rdata,

    // Synchronized protocol pins & events
    input  wire [18:0] pins_in_sync,
    input  wire [11:0] ev_bits,

    // Manual pin override
    output reg  [18:0] pin_out_ovr,
    output reg  [18:0] pin_oe_ovr,

    // Shared CSR write bus to WC0..WC3, LEARN, CRC, REFLEX
    output reg         csr_wr,
    output reg  [ 2:0] csr_unit,
    output reg  [ 5:0] csr_id,
    output reg         csr_hi,
    output reg         csr_full32,
    output wire [15:0] csr_imm16,
    output wire [31:0] csr_wdata32,

    // WireCell controls, shadow backpressure & readbacks
    input  wire [ 3:0] wc_shadow_full,
    input  wire        wc1_reserved,
    output wire [ 3:0] wc_rx_read,
    output wire        wc_read_raw,
    output reg  [ 3:0] wc_start_mask,
    output reg  [ 3:0] wc_stop_mask,
    output reg  [ 3:0] wc_load_mask,
    output wire [31:0] wc_load_data,
    input  wire [31:0] wc0_payload, wc0_raw,
    input  wire        wc0_match,
    input  wire [ 5:0] wc0_err,
    input  wire [31:0] wc1_payload, wc1_raw,
    input  wire        wc1_match,
    input  wire [ 5:0] wc1_err,
    input  wire [31:0] wc2_payload, wc2_raw,
    input  wire        wc2_match,
    input  wire [ 5:0] wc2_err,
    input  wire [31:0] wc3_payload, wc3_raw,
    input  wire        wc3_match,
    input  wire [ 5:0] wc3_err,

    // LEARN controls
    output reg         start_learn,
    output reg  [ 4:0] learn_pin1,
    output reg  [ 4:0] learn_pin2,
    output reg  [ 3:0] learn_nframes,
    output reg  [ 3:0] apply_learn_mask,
    output reg  [ 4:0] apply_tx_pin,
    output reg  [ 2:0] apply_mode,
    input  wire [15:0] learn_resp_delay,
    input  wire [21:0] observe_data,

    // CRC controls
    output reg         crc_feed_start,
    output wire [31:0] crc_feed_data,
    output reg  [ 5:0] crc_feed_nbits,
    input  wire        crc_busy,
    input  wire [31:0] crc_out,

    // FIFO interfaces
    input  wire [31:0] fifo0_dout,
    input  wire        fifo0_empty,
    output reg         fifo0_pop,

    input  wire [31:0] fifo3_dout,
    input  wire        fifo3_empty,
    output reg         fifo3_pop,

    input  wire        fifo1_full,
    output reg         fifo1_push,
    output wire [31:0] fifo1_din,

    input  wire        fifo2_full,
    output reg         fifo2_push,
    output wire [31:0] fifo2_din
);

  localparam [4:0] OP_NOP         = 5'h00;
  localparam [4:0] OP_HALT        = 5'h01;
  localparam [4:0] OP_LDI         = 5'h02;
  localparam [4:0] OP_ALU         = 5'h03;
  localparam [4:0] OP_PIN_SET     = 5'h04;
  localparam [4:0] OP_PIN_GET     = 5'h05;
  localparam [4:0] OP_CFG_REG     = 5'h06;
  localparam [4:0] OP_START_WC    = 5'h07;
  localparam [4:0] OP_STOP_WC     = 5'h08;
  localparam [4:0] OP_WC_LOAD     = 5'h09;
  localparam [4:0] OP_WC_READ     = 5'h0A;
  localparam [4:0] OP_SET_TO      = 5'h0B;
  localparam [4:0] OP_WAIT_EV     = 5'h0C;
  localparam [4:0] OP_START_LEARN = 5'h0D;
  localparam [4:0] OP_APPLY_LEARN = 5'h0E;
  localparam [4:0] OP_FIFO_PULL   = 5'h0F;
  localparam [4:0] OP_FIFO_PUSH   = 5'h10;
  localparam [4:0] OP_CRC_FEED    = 5'h11;
  localparam [4:0] OP_CRC_READ    = 5'h12;
  localparam [4:0] OP_SLEEP       = 5'h13;
  localparam [4:0] OP_JMP         = 5'h14;
  localparam [4:0] OP_DJNZ        = 5'h15;
  localparam [4:0] OP_CALL        = 5'h16;
  localparam [4:0] OP_RET         = 5'h17;
  localparam [4:0] OP_OBSERVE     = 5'h18;

  reg [31:0] regs [0:3];
  reg [ 8:0] link;
  reg        flag_z;
  reg        flag_lt;
  reg        fetch_stall;
  reg [19:0] sleep_cnt;
  reg        waiting_ev;
  reg [11:0] wait_mask;
  reg [19:0] wait_timeout;
  reg [ 8:0] wait_timeout_pc;
  reg [19:0] timeout_reg;

  // One instruction issues per edge. Only the destination whose registered
  // enable is asserted consumes write_data. The other ports are don't-care.
  reg [31:0] write_data;
  assign csr_imm16 = write_data[15:0];
  assign csr_wdata32 = write_data;
  assign wc_load_data = write_data;
  assign crc_feed_data = write_data;
  assign fifo1_din = write_data;
  assign fifo2_din = write_data;

  // Instruction decode
  wire [31:0] w      = sram_rdata;
  wire [ 4:0] op     = w[31:27];
  wire [ 1:0] r_d    = w[26:25];
  wire [ 1:0] r_s_al = w[19:18];
  wire [ 1:0] r_s_ld = w[23:22];
  wire [ 1:0] r_s_fp = w[25:24];

  // Include crc_feed_start so back-to-back OP_CRC_FEED -> OP_CRC_READ stalls cleanly
  wire crc_busy_eff = crc_busy || crc_feed_start;
  wire executing    = host_run && !halted && !crc_busy_eff && (sleep_cnt == 20'd0) && !waiting_ev && !fetch_stall;

  // Backpressure stall check on current instruction (FIFO empty/full + 1-cycle pop hazard + WC tx_shadow full)
  wire stall_wc_load   = (op == OP_WC_LOAD)   && (wc_shadow_full[w[26:25]] || (w[24] && (fifo0_empty || fifo0_pop)));
  wire stall_fifo_pull = (op == OP_FIFO_PULL) && (w[24] ? (fifo3_empty || fifo3_pop) : (fifo0_empty || fifo0_pop));
  wire stall_wc_read   = (op == OP_WC_READ)   && ((w[24:23] == 2'd1 && fifo1_full) || (w[24:23] == 2'd2 && fifo2_full));
  wire stall_fifo_push = (op == OP_FIFO_PUSH) && (w[23] ? fifo2_full : fifo1_full);
  // Stall the entire instruction, including any FIFO pop or multi-WC mask.
  wire writes_wc1 = ((op == OP_CFG_REG) && (w[26:24] == 3'd1)) ||
                    (((op == OP_START_WC) || (op == OP_STOP_WC)) && w[1]) ||
                    (((op == OP_WC_LOAD) || (op == OP_APPLY_LEARN)) && (r_d == 2'd1));
  wire instr_stall = executing && (stall_wc_load || stall_fifo_pull || stall_wc_read ||
                                   stall_fifo_push || (wc1_reserved && writes_wc1));

  // A WC_READ can only stall on its own destination FIFO. Other stalls
  // must not extend the read acknowledgement and overrun detection path.
  assign wc_read_raw = w[19];
  assign wc_rx_read = (executing && !host_start_pulse && !stall_wc_read &&
                       (op == OP_WC_READ) && !w[20]) ? (4'b0001 << r_d) : 4'd0;

  // Branch decision
  reg jmp_take;
  always @(*) begin
    case (w[26:24])
      3'd0:    jmp_take = 1'b1;
      3'd1:    jmp_take = flag_z;
      3'd2:    jmp_take = !flag_z;
      3'd3:    jmp_take = flag_lt;
      3'd4:    jmp_take = !flag_lt;
      default: jmp_take = 1'b0;
    endcase
  end

  wire [31:0] djnz_val   = regs[r_d] - 32'd1;
  wire        djnz_take  = (regs[r_d] != 32'd1);
  wire        will_branch = executing && !instr_stall && (
      ((op == OP_JMP)  && jmp_take) ||
      ((op == OP_DJNZ) && djnz_take) ||
      (op == OP_CALL) ||
      (op == OP_RET)
  );

  // Synchronous SRAM prefetch address: read next instruction unless stalling
  wire [8:0] next_pc_seq = pc + 9'd1;
  assign sram_addr = (fetch_stall || instr_stall || (op == OP_WAIT_EV && ((ev_bits & w[25:14]) == 12'd0)))
                     ? pc : next_pc_seq;
  assign sram_ren  = host_run && !halted && !crc_busy_eff && (sleep_cnt == 20'd0) && !waiting_ev;

  // Selected WC readback value
  reg [31:0] wc_rd_val;
  always @(*) begin
    wc_rd_val = 32'd0;
    case (w[26:25])
      2'd0: wc_rd_val = (w[20:19] == 2'd0) ? wc0_payload : (w[20:19] == 2'd1) ? wc0_raw : (w[20:19] == 2'd2) ? {31'd0, wc0_match} : {26'd0, wc0_err};
      2'd1: wc_rd_val = (w[20:19] == 2'd0) ? wc1_payload : (w[20:19] == 2'd1) ? wc1_raw : (w[20:19] == 2'd2) ? {31'd0, wc1_match} : {26'd0, wc1_err};
      2'd2: wc_rd_val = (w[20:19] == 2'd0) ? wc2_payload : (w[20:19] == 2'd1) ? wc2_raw : (w[20:19] == 2'd2) ? {31'd0, wc2_match} : {26'd0, wc2_err};
      2'd3: wc_rd_val = (w[20:19] == 2'd0) ? wc3_payload : (w[20:19] == 2'd1) ? wc3_raw : (w[20:19] == 2'd2) ? {31'd0, wc3_match} : {26'd0, wc3_err};
    endcase
  end

  // ALU combinational
  wire [31:0] alu_a = regs[r_d];
  wire [31:0] alu_b = w[20] ? {16'd0, w[15:0]} : regs[r_s_al];

  // One local barrel shifter for SHL (5) and SHR (6). Reverse the wires
  // for SHR. Fixed stages keep CRC alignment and stall decode off this path.
  wire shift_right = w[22];
  wire [31:0] shift_stage [0:5];
  wire [31:0] shift_result;
  genvar bit_no, stage;
  generate
    for (bit_no = 0; bit_no < 32; bit_no = bit_no + 1) begin : gen_shift_order
      assign shift_stage[0][bit_no] = shift_right ? alu_a[31-bit_no] : alu_a[bit_no];
      assign shift_result[bit_no] = shift_right ? shift_stage[5][31-bit_no] : shift_stage[5][bit_no];
    end
    for (stage = 0; stage < 5; stage = stage + 1) begin : gen_shift_stage
      assign shift_stage[stage+1] = alu_b[stage] ? (shift_stage[stage] << (1 << stage))
                                                : shift_stage[stage];
    end
  endgenerate

  reg  [31:0] alu_res;
  always @(*) begin
    case (w[24:21])
      4'd0:    alu_res = alu_a + alu_b;
      4'd1:    alu_res = alu_a - alu_b;
      4'd2:    alu_res = alu_a & alu_b;
      4'd3:    alu_res = alu_a | alu_b;
      4'd4:    alu_res = alu_a ^ alu_b;
      4'd5, 4'd6: alu_res = shift_result;
      default: alu_res = alu_a;
    endcase
  end

  wire [18:0] pin_set_mask = w[26] ? {w[21:16], 13'd0} : {11'd0, w[23:16]};
  wire [18:0] pin_set_val  = w[26] ? {w[13:8],  13'd0} : {11'd0, w[15:8]};
  wire [18:0] pin_set_oe   = w[26] ? {w[5:0],   13'd0} : {11'd0, w[7:0]};
  wire [19:0] sleep_val    = w[26] ? regs[r_s_fp][19:0] : w[19:0];

  // Decode the register data in parallel with backpressure. Only a FIFO
  // pull and a reserved WC1 APPLY_LEARN can stall a register write.
  // A WC_READ targeting a FIFO has reg_write cleared unconditionally.
  wire pin_sample = (w[4:0] < 5'd19) ? pins_in_sync[w[4:0]] : 1'b1;
  wire [31:0] pull_data = w[24] ? fifo3_dout : fifo0_dout;
  reg reg_write;
  reg [1:0] reg_dest;
  reg [31:0] reg_data;
  always @(*) begin
    reg_write = 1'b1;
    reg_dest = r_d;
    reg_data = 32'd0;
    case (op)
      OP_LDI: reg_data = w[24] ? {w[15:0], w[23] ? alu_a[15:0] : 16'd0}
                               : {16'd0, w[15:0]};
      OP_ALU: begin
        reg_write = (w[24:21] != 4'd7);
        reg_data = alu_res;
      end
      OP_PIN_GET: reg_data = {31'd0, pin_sample};
      OP_WC_READ: begin
        reg_write = (w[24:23] == 2'd0) || (w[24:23] == 2'd3);
        reg_dest = w[22:21];
        reg_data = wc_rd_val;
      end
      OP_APPLY_LEARN: begin
        reg_write = !(wc1_reserved && r_d == 2'd1);
        reg_dest = 2'd3;
        reg_data = {16'd0, learn_resp_delay};
      end
      OP_OBSERVE: begin
        reg_dest = 2'd3;
        reg_data = {10'd0, observe_data};
      end
      OP_FIFO_PULL: begin
        reg_write = !stall_fifo_pull;
        reg_data = pull_data;
      end
      OP_CRC_READ: reg_data = crc_out;
      OP_DJNZ: reg_data = djnz_val;
      default: reg_write = 1'b0;
    endcase
  end

  integer i;
  always @(posedge clk) begin
    if (!rst_n || host_start_pulse || soft_rst) begin
      for (i = 0; i < 4; i = i + 1) regs[i] <= 32'd0;
    end else if (executing && reg_write) begin
      regs[reg_dest] <= reg_data;
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      halted           <= 1'b1;
      pc               <= 9'd0;
      link             <= 9'd0;
      flag_z           <= 1'b0;
      flag_lt          <= 1'b0;
      fetch_stall      <= 1'b1;
      sleep_cnt        <= 20'd0;
      waiting_ev       <= 1'b0;
      wait_mask        <= 12'd0;
      wait_timeout     <= 20'd0;
      wait_timeout_pc  <= 9'd0;
      timeout_reg      <= 20'd0;
      pin_out_ovr      <= 19'd0;
      pin_oe_ovr       <= 19'd0;

      csr_wr           <= 1'b0;
      write_data       <= 32'd0;
      csr_unit         <= 3'd0;
      csr_id           <= 6'd0;
      csr_hi           <= 1'b0;
      csr_full32       <= 1'b0;
      wc_start_mask    <= 4'd0;
      wc_stop_mask     <= 4'd0;
      wc_load_mask     <= 4'd0;
      start_learn      <= 1'b0;
      learn_pin1       <= 5'd0;
      learn_pin2       <= 5'd31;
      learn_nframes    <= 4'd4;
      apply_learn_mask <= 4'd0;
      apply_tx_pin     <= 5'd0;
      apply_mode       <= 3'd0;
      crc_feed_start   <= 1'b0;
      crc_feed_nbits   <= 6'd0;
      fifo0_pop        <= 1'b0;
      fifo3_pop        <= 1'b0;
      fifo1_push       <= 1'b0;
      fifo2_push       <= 1'b0;
    end else begin
      // Clear 1-cycle strobes
      csr_wr           <= 1'b0;
      wc_start_mask    <= 4'd0;
      wc_stop_mask     <= 4'd0;
      wc_load_mask     <= 4'd0;
      start_learn      <= 1'b0;
      apply_learn_mask <= 4'd0;
      crc_feed_start   <= 1'b0;
      fifo0_pop        <= 1'b0;
      fifo3_pop        <= 1'b0;
      fifo1_push       <= 1'b0;
      fifo2_push       <= 1'b0;

      if (host_start_pulse) begin
        halted          <= 1'b0;
        pc              <= 9'd0;
        link            <= 9'd0;
        flag_z          <= 1'b0;
        flag_lt         <= 1'b0;
        fetch_stall     <= 1'b1;
        sleep_cnt       <= 20'd0;
        waiting_ev      <= 1'b0;
        timeout_reg     <= 20'd0;
        pin_out_ovr     <= 19'd0;
        pin_oe_ovr      <= 19'd0;
      end else if (soft_rst) begin
        halted          <= 1'b1;
        pc              <= 9'd0;
        link            <= 9'd0;
        flag_z          <= 1'b0;
        flag_lt         <= 1'b0;
        fetch_stall     <= 1'b1;
        sleep_cnt       <= 20'd0;
        waiting_ev      <= 1'b0;
        timeout_reg     <= 20'd0;
        pin_out_ovr     <= 19'd0;
        pin_oe_ovr      <= 19'd0;
      end else if (!host_run) begin
        halted <= 1'b1;
      end else if (!halted) begin
        if (crc_busy_eff) begin
          // Wait for nibble-serial CRC
        end else if (sleep_cnt > 20'd0) begin
          sleep_cnt <= sleep_cnt - 20'd1;
        end else if (waiting_ev) begin
          if ((ev_bits & wait_mask) != 12'd0) begin
            waiting_ev  <= 1'b0;
            fetch_stall <= 1'b1;
          end else if (wait_timeout > 20'd0) begin
            wait_timeout <= wait_timeout - 20'd1;
            if (wait_timeout == 20'd1) begin
              waiting_ev  <= 1'b0;
              pc          <= wait_timeout_pc;
              fetch_stall <= 1'b1;
            end
          end
        end else if (fetch_stall) begin
          fetch_stall <= 1'b0;
        end else if (!instr_stall) begin
          // Execute decoded instruction
          pc <= next_pc_seq;
          if (will_branch) begin
            fetch_stall <= 1'b1;
          end

          case (op)
            OP_NOP: ;
            OP_HALT: halted <= 1'b1;
            OP_LDI, OP_OBSERVE, OP_CRC_READ: ; // Register write only
            OP_ALU: begin
              if (w[24:21] == 4'd7) begin
                flag_z  <= (alu_a == alu_b);
                flag_lt <= (alu_a < alu_b);
              end else begin
                flag_z    <= (alu_res == 32'd0);
                flag_lt   <= 1'b0;
              end
            end
            OP_PIN_SET: begin
              pin_out_ovr <= (pin_out_ovr & ~pin_set_mask) | (pin_set_val & pin_set_mask);
              pin_oe_ovr  <= (pin_oe_ovr  & ~pin_set_mask) | (pin_set_oe  & pin_set_mask);
            end
            OP_PIN_GET: flag_z <= !pin_sample;
            OP_CFG_REG: begin
              csr_wr      <= 1'b1;
              csr_unit    <= w[26:24];
              csr_id      <= w[21:16];
              csr_hi      <= (w[23:22] == 2'd1);
              csr_full32  <= (w[23:22] == 2'd2);
              write_data  <= (w[23:22] == 2'd2) ? regs[w[1:0]] : {16'd0, w[15:0]};
            end
            OP_START_WC: wc_start_mask <= w[3:0];
            OP_STOP_WC:  wc_stop_mask  <= w[3:0];
            OP_WC_LOAD: begin
              wc_load_mask <= (4'b0001 << w[26:25]);
              write_data   <= w[24] ? fifo0_dout : regs[r_s_ld];
              if (w[24]) fifo0_pop <= 1'b1;
            end
            OP_WC_READ: begin
              if (w[24:23] == 2'd1) begin
                fifo1_push <= 1'b1;
                write_data <= wc_rd_val;
              end else if (w[24:23] == 2'd2) begin
                fifo2_push <= 1'b1;
                write_data <= wc_rd_val;
              end else begin
                flag_z         <= (wc_rd_val == 32'd0);
              end
            end
            OP_SET_TO: timeout_reg <= w[19:0];
            OP_WAIT_EV: begin
              if ((ev_bits & w[25:14]) == 12'd0) begin
                waiting_ev      <= 1'b1;
                wait_mask       <= w[25:14];
                wait_timeout    <= w[26] ? timeout_reg : 20'd0;
                wait_timeout_pc <= w[8:0];
              end
            end
            OP_START_LEARN: begin
              start_learn   <= 1'b1;
              learn_pin1    <= w[26:22];
              learn_pin2    <= w[21:17];
              learn_nframes <= w[16:13];
            end
            OP_APPLY_LEARN: begin
              apply_learn_mask <= (4'b0001 << w[26:25]);
              apply_tx_pin     <= w[24:20];
              apply_mode       <= w[19:17];
            end
            OP_FIFO_PULL: begin
              flag_z    <= (pull_data == 32'd0);
              if (w[24]) fifo3_pop <= 1'b1;
              else       fifo0_pop <= 1'b1;
            end
            OP_FIFO_PUSH: begin
              fifo1_push <= !w[23];
              fifo2_push <= w[23];
              write_data <= w[26] ? {16'd0, w[15:0]} : regs[r_s_fp];
            end
            OP_CRC_FEED: begin
              crc_feed_start <= 1'b1;
              write_data     <= regs[r_d];
              crc_feed_nbits <= w[23:18];
            end
            OP_SLEEP:    sleep_cnt <= (sleep_val > 20'd0) ? (sleep_val - 20'd1) : 20'd0;
            OP_JMP:      if (jmp_take)  pc <= w[8:0];
            OP_DJNZ: begin
              flag_z    <= !djnz_take;
              if (djnz_take) pc <= w[8:0];
            end
            OP_CALL: begin
              link <= next_pc_seq;
              pc   <= w[8:0];
            end
            OP_RET: pc <= link;
            default: halted <= 1'b1;
          endcase
        end
      end
    end
  end

endmodule

`default_nettype wire
