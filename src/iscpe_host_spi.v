/*
 * Host SPI Mode 0 Slave (2-FF oversampled on 50 MHz clk).
 * Supports multi-word SRAM & FIFO bursts and full subsystem soft reset.
 * Matches model/host_spi.py command set and timing.
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module iscpe_host_spi (
    input  wire        clk,
    input  wire        rst_n,

    // Physical SPI pins
    input  wire        spi_sck,
    input  wire        spi_mosi,
    input  wire        spi_cs_n,
    output reg         spi_miso,

    // Control & status
    output reg         fsm_run,
    output reg         fsm_start_pulse,
    output reg         soft_rst_all,
    output reg         irq_en,
    input  wire        fsm_halted,
    input  wire [ 8:0] fsm_pc,
    input  wire        learn_done,
    input  wire [ 2:0] status_flags,
    input  wire [31:0] aff_status,
    input  wire        fifo0_full,
    input  wire        fifo1_empty,
    input  wire        fifo2_empty,

    // SRAM Host R/W port (active when !fsm_run)
    output reg         host_sram_wen,
    output reg         host_sram_ren,
    output reg  [ 8:0] host_sram_addr,
    output wire [31:0] host_sram_wdata,
    input  wire [31:0] sram_rdata,

    // FIFOs
    output reg         fifo0_push,
    output wire [31:0] fifo0_din,
    output reg         fifo3_push,
    output wire [31:0] fifo3_din,
    output reg         fifo1_pop,
    input  wire [31:0] fifo1_dout,
    output reg         fifo2_pop,
    input  wire [31:0] fifo2_dout,

    // LEARN readback
    input  wire [15:0] learn_t_min,
    input  wire        learn_idle_lvl,
    input  wire [ 5:0] learn_len,
    input  wire [31:0] learn_static_mask,
    input  wire [31:0] learn_static_val
);

  localparam [7:0] CMD_CTRL_WRITE  = 8'h01;
  localparam [7:0] CMD_STATUS_READ = 8'h02;
  localparam [7:0] CMD_SRAM_WRITE  = 8'h10;
  localparam [7:0] CMD_SRAM_READ   = 8'h11;
  localparam [7:0] CMD_FIFO0_PUSH  = 8'h20;
  localparam [7:0] CMD_FIFO3_PUSH  = 8'h21;
  localparam [7:0] CMD_FIFO1_POP   = 8'h30;
  localparam [7:0] CMD_FIFO2_POP   = 8'h31;
  localparam [7:0] CMD_LEARN_READ  = 8'h40;
  localparam [7:0] CMD_AFFINE_READ = 8'h41;

  reg       sck_s1, sck_s2, sck_prev;
  reg       mosi_s1, mosi_s2;
  reg       csn_s1, csn_s2, csn_prev;

  reg [2:0]  bit_cnt;
  reg [7:0]  rx_shift;
  reg [7:0]  tx_shift;
  reg [11:0] byte_idx;
  reg [7:0]  cur_cmd;
  reg [8:0]  addr_reg;
  // The final received byte and its write strobe are registered together.
  // Each consumer sees the complete word on the following rising edge.
  reg [31:0] word_acc;
  assign host_sram_wdata = word_acc;
  assign fifo0_din = word_acc;
  assign fifo3_din = word_acc;
  reg        sram_rd_dly;

  wire cs_falling  = (csn_prev == 1'b1) && (csn_s2 == 1'b0);
  wire sck_rising  = (sck_prev == 1'b0) && (sck_s2 == 1'b1);
  wire sck_falling = (sck_prev == 1'b1) && (sck_s2 == 1'b0);

  wire [7:0]  new_rx_byte = {rx_shift[6:0], mosi_s2};
  wire [7:0]  status_byte = {fsm_halted, learn_done, !fifo1_empty, !fifo2_empty, fifo0_full, status_flags};
  wire [7:0]  active_cmd  = (byte_idx == 12'd0) ? new_rx_byte : cur_cmd;
  wire [11:0] next_bidx   = byte_idx + 12'd1;
  wire [1:0]  pop_sub     = next_bidx[1:0] - 2'd1;
  wire        _unused_spi = &{fsm_pc[8], 1'b0};

  always @(posedge clk) begin
    if (!rst_n) begin
      sck_s1          <= 1'b0;
      sck_s2          <= 1'b0;
      sck_prev        <= 1'b0;
      mosi_s1         <= 1'b0;
      mosi_s2         <= 1'b0;
      csn_s1          <= 1'b1;
      csn_s2          <= 1'b1;
      csn_prev        <= 1'b1;
      bit_cnt         <= 3'd0;
      rx_shift        <= 8'd0;
      tx_shift        <= 8'd0;
      spi_miso        <= 1'b0;
      byte_idx        <= 12'd0;
      cur_cmd         <= 8'd0;
      addr_reg        <= 9'd0;
      word_acc        <= 32'd0;
      sram_rd_dly     <= 1'b0;
      fsm_run         <= 1'b0;
      fsm_start_pulse <= 1'b0;
      soft_rst_all    <= 1'b0;
      irq_en          <= 1'b1;
      host_sram_wen   <= 1'b0;
      host_sram_ren   <= 1'b0;
      host_sram_addr  <= 9'd0;
      fifo0_push      <= 1'b0;
      fifo3_push      <= 1'b0;
      fifo1_pop       <= 1'b0;
      fifo2_pop       <= 1'b0;
    end else begin
      // 2-FF input sync
      sck_s1   <= spi_sck;
      sck_s2   <= sck_s1;
      sck_prev <= sck_s2;
      mosi_s1  <= spi_mosi;
      mosi_s2  <= mosi_s1;
      csn_s1   <= spi_cs_n;
      csn_s2   <= csn_s1;
      csn_prev <= csn_s2;

      // Clear 1-cycle strobes
      fsm_start_pulse <= 1'b0;
      soft_rst_all    <= 1'b0;
      host_sram_wen   <= 1'b0;
      host_sram_ren   <= 1'b0;
      fifo0_push      <= 1'b0;
      fifo3_push      <= 1'b0;
      fifo1_pop       <= 1'b0;
      fifo2_pop       <= 1'b0;

      // Capture SRAM read data 1 cycle after host_sram_ren
      sram_rd_dly <= host_sram_ren;
      if (sram_rd_dly) begin
        word_acc <= sram_rdata;
        tx_shift <= sram_rdata[31:24];
      end

      if (csn_s2 == 1'b1) begin
        bit_cnt  <= 3'd0;
        byte_idx <= 12'd0;
        spi_miso <= 1'b0;
      end else if (cs_falling) begin
        bit_cnt  <= 3'd0;
        byte_idx <= 12'd0;
        tx_shift <= 8'd0;
        spi_miso <= 1'b0;
      end else if (sck_rising) begin
        rx_shift <= new_rx_byte;
        if (bit_cnt == 3'd7) begin
          bit_cnt <= 3'd0;
          if (byte_idx == 12'd0) begin
            cur_cmd <= new_rx_byte;
          end else begin
            // Process received payload byte
            case (cur_cmd)
              CMD_CTRL_WRITE: begin
                if (byte_idx == 12'd1) begin
                  if (new_rx_byte[1]) soft_rst_all <= 1'b1;
                  if (new_rx_byte[0]) begin
                    fsm_run         <= 1'b1;
                    fsm_start_pulse <= 1'b1;
                  end else begin
                    fsm_run <= 1'b0;
                  end
                  irq_en <= new_rx_byte[2];
                end
              end
              CMD_SRAM_WRITE: begin
                if (byte_idx == 12'd1) begin
                  addr_reg[8] <= new_rx_byte[0];
                end else if (byte_idx == 12'd2) begin
                  addr_reg[7:0] <= new_rx_byte;
                end else begin
                  word_acc <= {word_acc[23:0], new_rx_byte};
                  if (((byte_idx - 12'd3) & 12'd3) == 12'd3) begin
                    host_sram_wen   <= 1'b1;
                    host_sram_addr  <= addr_reg;
                    addr_reg        <= addr_reg + 9'd1;
                  end
                end
              end
              CMD_SRAM_READ: begin
                if (byte_idx == 12'd1) begin
                  addr_reg[8] <= new_rx_byte[0];
                end else if (byte_idx == 12'd2) begin
                  addr_reg[7:0]  <= new_rx_byte;
                  host_sram_ren  <= 1'b1;
                  host_sram_addr <= {addr_reg[8], new_rx_byte};
                end
              end
              CMD_FIFO0_PUSH: begin
                word_acc <= {word_acc[23:0], new_rx_byte};
                if (((byte_idx - 12'd1) & 12'd3) == 12'd3) begin
                  fifo0_push <= 1'b1;
                end
              end
              CMD_FIFO3_PUSH: begin
                word_acc <= {word_acc[23:0], new_rx_byte};
                if (((byte_idx - 12'd1) & 12'd3) == 12'd3) begin
                  fifo3_push <= 1'b1;
                end
              end
              default: ;
            endcase
          end

          // Prepare next TX byte
          byte_idx <= next_bidx;
          case (active_cmd)
              CMD_STATUS_READ: begin
                if (next_bidx == 12'd1)      tx_shift <= status_byte;
                else if (next_bidx == 12'd2) tx_shift <= fsm_pc[7:0];
                else                         tx_shift <= 8'd0;
              end
              CMD_SRAM_READ: begin
                if (next_bidx == 12'd4)      tx_shift <= word_acc[23:16];
                else if (next_bidx == 12'd5) tx_shift <= word_acc[15:8];
                else if (next_bidx == 12'd6) tx_shift <= word_acc[7:0];
                else                         tx_shift <= 8'd0;
              end
              CMD_FIFO1_POP: begin
                case (pop_sub)
                  2'd0: begin
                    word_acc <= fifo1_dout;
                    tx_shift <= fifo1_dout[31:24];
                  end
                  2'd1: begin
                    tx_shift  <= word_acc[23:16];
                    fifo1_pop <= 1'b1;
                  end
                  2'd2: tx_shift <= word_acc[15:8];
                  2'd3: tx_shift <= word_acc[7:0];
                endcase
              end
              CMD_FIFO2_POP: begin
                case (pop_sub)
                  2'd0: begin
                    word_acc <= fifo2_dout;
                    tx_shift <= fifo2_dout[31:24];
                  end
                  2'd1: begin
                    tx_shift  <= word_acc[23:16];
                    fifo2_pop <= 1'b1;
                  end
                  2'd2: tx_shift <= word_acc[15:8];
                  2'd3: tx_shift <= word_acc[7:0];
                endcase
              end
              CMD_AFFINE_READ: begin
                // Snapshot once. Later bytes must belong to the same operation.
                case (next_bidx)
                  12'd1: begin
                    word_acc <= aff_status;
                    tx_shift <= aff_status[31:24];
                  end
                  12'd2: tx_shift <= word_acc[23:16];
                  12'd3: tx_shift <= word_acc[15:8];
                  12'd4: tx_shift <= word_acc[7:0];
                  default: tx_shift <= 0;
                endcase
              end
              CMD_LEARN_READ: begin
                case (next_bidx)
                  12'd1:  tx_shift <= 8'd0;
                  12'd2:  tx_shift <= 8'd0;
                  12'd3:  tx_shift <= learn_t_min[15:8];
                  12'd4:  tx_shift <= learn_t_min[7:0];
                  12'd5:  tx_shift <= 8'd0;
                  12'd6:  tx_shift <= 8'd0;
                  12'd7:  tx_shift <= {7'd0, learn_idle_lvl};
                  12'd8:  tx_shift <= {2'd0, learn_len};
                  12'd9:  tx_shift <= learn_static_mask[31:24];
                  12'd10: tx_shift <= learn_static_mask[23:16];
                  12'd11: tx_shift <= learn_static_mask[15:8];
                  12'd12: tx_shift <= learn_static_mask[7:0];
                  12'd13: tx_shift <= learn_static_val[31:24];
                  12'd14: tx_shift <= learn_static_val[23:16];
                  12'd15: tx_shift <= learn_static_val[15:8];
                  12'd16: tx_shift <= learn_static_val[7:0];
                  default: tx_shift <= 8'd0;
                endcase
              end
              default: tx_shift <= 8'd0;
            endcase
        end else begin
          bit_cnt <= bit_cnt + 3'd1;
        end
      end else if (sck_falling) begin
        spi_miso <= tx_shift[7];
        tx_shift <= {tx_shift[6:0], 1'b0};
      end
    end
  end

endmodule

`default_nettype wire
