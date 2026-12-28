; Chronos-16 open-drain I2C controller firmware.
; P0=SDA, P1=SCL.  R3 holds QUARTER_CYCLES (Q) throughout.
;
; pulse: SCL released at entry DL+Q.  A tight BPIN poll
; (one cycle per iteration) then waits for pin_level[1]
; to rise, so the exit cycle tracks the actual line
; rise, including a 1-cycle target stretch, with a
; latency constant with respect to the line rise.
; SYNCDL anchors DL to that poll-exit cycle (plus one
; cycle for SYNCDL itself); the sample deadline is
; anchor+Q-5 and the fall deadline is sample+Q, the
; -5 absorbing the constant release->anchor latency
; (the same -5 used for the RS/STOP rises, whose steps
; are exact).  Exit DL = fall+Q+2 (the +2 compensates
; the fall-phase wake offset, as in the RS exit).
; Exit: R1 = sampled SDA, R0/R2/R3 kept.

start:
    LI      R0, 0x0010
    CSRW    PIN_MAP, R0
    PINOD   0x3, 0x3

    LDI     R0, 0
    PKTLD   R3, [R0]
    LDI     R0, 2
    PKTLD   R2, [R0]
    SUBI    R2, 0
    BZ      read_only

    CALL    do_start
    LDI     R0, 1
    PKTLD   R0, [R0]
    SHL     R0, 1
    CALL    send_byte
    SUBI    R0, 0
    BNZ     nack_abort

    LDI     R1, 16
    LDI     R0, 2
    PKTLD   R2, [R0]
wr_loop:
    CSRW    CRC_POLY_LO, R1
    CSRW    CRC_POLY_HI, R2
    PKTLD   R0, [R1]
    CALL    send_byte
    SUBI    R0, 0
    BNZ     nack_abort
    CSRR    R1, CRC_POLY_LO
    CSRR    R2, CRC_POLY_HI
    ADDI    R1, 1
    DJNZ    R2, wr_loop

    LDI     R0, 3
    PKTLD   R2, [R0]
    SUBI    R2, 0
    BZ      finish_ok
    CALL    do_repeated_start
    JMP     rd_addr

read_only:
    LDI     R0, 3
    PKTLD   R2, [R0]
    SUBI    R2, 0
    BZ      finish_empty
    CALL    do_start

rd_addr:
    LDI     R0, 1
    PKTLD   R0, [R0]
    SHL     R0, 1
    ORI     R0, 1
    CALL    send_byte
    SUBI    R0, 0
    BNZ     nack_abort

    LDI     R1, 32
    LDI     R0, 3
    PKTLD   R2, [R0]
rd_loop:
    CSRW    CRC_POLY_LO, R1
    CSRW    CRC_POLY_HI, R2
    LDI     R0, 0
    SUBI    R2, 1
    BNZ     rd_do
    LDI     R0, 1
rd_do:
    CALL    read_byte
    CSRR    R1, CRC_POLY_LO
    CSRR    R2, CRC_POLY_HI
    PKTST   [R1]+, R0
    DJNZ    R2, rd_loop

finish_ok:
    CALL    do_stop
    LDI     R1, 4
    LDI     R0, 0
    PKTST   [R1], R0
    HALT

finish_empty:
    LDI     R1, 4
    LDI     R0, 0
    PKTST   [R1], R0
    HALT

nack_abort:
    CALL    do_stop
    LDI     R1, 4
    LDI     R0, 1
    PKTST   [R1], R0
    HALT

do_start:
    SYNCDL
    ADDDL   R3
    PINOD.AT 0x1, 0x0
    ADDDL   R3
    PINOD.AT 0x2, 0x0
    ADDDL   R3
    RET

do_repeated_start:
    PINOD   0x1, 0x0
    PINOD.AT 0x1, 0x1
    ADDDL   R3
    MOV     R1, R3
    SUBI    R1, 5
    PINOD.AT 0x2, 0x2
rs_rise:
    BPIN    P1, 0, rs_rise
    SYNCDL
    ADDDL   R1
    WAITDL
    PINOD.AT 0x1, 0x0
    ADDDL   R3
    WAITDL
    PINOD.AT 0x2, 0x0
    ADDDL   R3
    LI      R1, 1
    ADDDL   R1
    RET

do_stop:
    PINOD.AT 0x1, 0x0
    ADDDL   R3
    MOV     R1, R3
    SUBI    R1, 5
    PINOD.AT 0x2, 0x2
st_rise:
    BPIN    P1, 0, st_rise
    SYNCDL
    ADDDL   R1
    WAITDL
    PINOD.AT 0x1, 0x1
    RET

pulse:
    ADDDL   R3
    PINOD.AT 0x2, 0x2
pulse_rise:
    BPIN    P1, 0, pulse_rise
    SYNCDL
    MOV     R1, R3
    SUBI    R1, 5
    ADDDL   R1
    WAITDL
    PINRD   R1, 0x1
    ADDDL   R3
    WAITDL
    PINOD.AT 0x2, 0x0
    ADDDL   R3
    CSRW    CRC_HI, R1
    LI      R1, 1
    ADDDL   R1
    CSRR    R1, CRC_HI
    RET

send_byte:
    LDI     R2, 8
sb_loop:
    LDI     R1, 0x80
    AND     R1, R0
    BZ      sb_zero
    PINOD.AT 0x1, 0x1
    JMP     sb_go
sb_zero:
    PINOD.AT 0x1, 0x0
sb_go:
    CALL    pulse
    SHL     R0, 1
    DJNZ    R2, sb_loop
    PINOD.AT 0x1, 0x1
    CALL    pulse
    MOV     R0, R1
    RET

read_byte:
    PINOD.AT 0x1, 0x1
    CSRW    MATCH_CFG, R0
    LDI     R0, 0
    LDI     R2, 8
rb_loop:
    CALL    pulse
    SHL     R0, 1
    OR      R0, R1
    DJNZ    R2, rb_loop
    CSRR    R1, MATCH_CFG
    SUBI    R1, 0
    BZ      rb_ack
    PINOD.AT 0x1, 0x1
    JMP     rb_go
rb_ack:
    PINOD.AT 0x1, 0x0
rb_go:
    CALL    pulse
    RET
