// Reemplaza a iscpe_sram.v: misma memoria de 512 x 32, pero con el bloque de RAM de la FPGA.
`default_nettype none
module iscpe_sram (
    input  wire        clk, men, wen, ren,
    input  wire [ 8:0] addr,
    input  wire [31:0] din,
    output reg  [31:0] dout
);
  (* ram_style = "block" *) reg [31:0] mem [0:511];
  // El chip nunca lee y escribe a la vez, y men solo sube si hay una de las dos.
  always @(posedge clk) if (men) begin
    if (wen) mem[addr] <= din;
    else     dout <= mem[addr];
  end
endmodule
`default_nettype wire
