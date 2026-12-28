module own_mem1 (input wire D0, input wire W, output reg Q0);
    always @(*) if (W) Q0 = D0;
endmodule
