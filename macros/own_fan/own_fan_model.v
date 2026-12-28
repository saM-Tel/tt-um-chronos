module own_fan (input wire A, input wire B, input wire CI, output wire CN, output wire SN);
    assign CN = ~((A & B) | (A & CI) | (B & CI));
    assign SN = ~(A ^ B ^ CI);
endmodule
