`default_nettype none
`timescale 1ns / 1ps

/*
 * Oracle testbench wrapper for tt_um_lurayd_camaleon.
 * Breaks out scalar protocol wires for unmodified third-party cocotbext
 * endpoints (cocotbext-uart, cocotbext-spi, cocotbext-i2c).
 */
module tb_oracle ();

  reg        clk;
  reg        rst_n;
  reg        ena;

  // Host SPI control interface (ui_in[2:0] -> uo_out[1:0])
  reg        host_sck;
  reg        host_mosi;
  reg        host_cs_n;
  wire       host_miso;
  wire       host_irq;

  // Protocol mode select: 0 = UART, 1 = SPI, 2 = I2C
  reg  [1:0] proto_mode;

  // UART oracle signals (P0 = TX from DUT, P8 = RX into DUT)
  wire       uart_tx;
  reg        uart_rx;

  // SPI oracle signals (P0=SCLK, P1=MOSI, P2=MISO, P3=CS#)
  wire       spi_sclk;
  wire       spi_mosi;
  wire       spi_cs_n;
  reg        spi_miso;

  // I2C open-drain oracle signals (P0=SCL, P1=SDA)
  reg        i2c_scl_ext_o;
  reg        i2c_sda_ext_o;
  wire       i2c_scl_i;
  wire       i2c_sda_i;

  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  wire dut_scl_low = uio_oe[0] && !uio_out[0];
  wire dut_sda_low = uio_oe[1] && !uio_out[1];
  wire scl_bus     = (dut_scl_low || (i2c_scl_ext_o === 1'b0)) ? 1'b0 : 1'b1;
  wire sda_bus     = (dut_sda_low || (i2c_sda_ext_o === 1'b0)) ? 1'b0 : 1'b1;

  assign uart_tx   = uio_oe[0] ? uio_out[0] : 1'b1;
  assign spi_sclk  = uio_oe[0] ? uio_out[0] : 1'b0;
  assign spi_mosi  = uio_oe[1] ? uio_out[1] : 1'b0;
  assign spi_cs_n  = uio_oe[3] ? uio_out[3] : 1'b1;
  assign i2c_scl_i = scl_bus;
  assign i2c_sda_i = sda_bus;
  assign host_miso = uo_out[0];
  assign host_irq  = uo_out[1];

  wire [7:0] ui_in = {4'b1111, (proto_mode == 2'd0) ? uart_rx : 1'b1, host_cs_n, host_mosi, host_sck};
  wire [7:0] uio_in = (proto_mode == 2'd2) ? {6'b111111, sda_bus, scl_bus} :
                      (proto_mode == 2'd1) ? {5'b11111, spi_miso, 2'b11} :
                                             8'hFF;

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

endmodule
`default_nettype wire
