; Chronos-16 I2C Controller Firmware (fw/i2c.s)
; Supports 100 kHz (Q=150) and 400 kHz (Q=38) at 60 MHz.
; Open-drain signaling only (PINOD / PINOD.AT).
; Hardware deadline scheduling (SYNCDL, ADDDL, PINOD.AT, WAITDL).
; Packet SRAM:
;   PKT[0] = QUARTER_CYCLES
;   PKT[1] = ADDR_7BIT
;   PKT[2] = WR_LEN (0..8), bytes at PKT[16..16+WR_LEN-1]
;   PKT[3] = RD_LEN (0..8), bytes stored at PKT[32..32+RD_LEN-1]
;   PKT[4] = STATUS (0=OK, 1=NACK)

start:
    LI      R0, 0x0010
    CSRW    PIN_MAP, R0         ; Lane 0: P0=uio[0] (SDA), P1=uio[1] (SCL)
    PINOD   0x3, 0x3            ; Bus idle: SDA=Z, SCL=Z

    LDI     R0, 0
    PKTLD   R3, [R0]            ; R3 = Q (QUARTER_CYCLES)
    SYNCDL                      ; Anchor deadline to current time

    ; Check WR_LEN (PKT[2])
    LDI     R0, 2
    PKTLD   R2, [R0]            ; R2 = WR_LEN
    SUBI    R2, 0
    BZ      check_read

    ; Issue START: SDA=0, +2Q (t_HD;STA), SCL=0
    ADDDL   R3
    PINOD.AT 0x1, 0x0           ; SDA=0
    ADDDL   R3
    ADDDL   R3
    PINOD.AT 0x2, 0x0           ; SCL=0

    ; Send address byte: (ADDR_7BIT << 1) | 0
    LDI     R0, 1
    PKTLD   R0, [R0]
    SHL     R0, 1
    CALL    send_byte
    SUBI    R0, 0
    BNZ     nack_abort

    ; Write loop: WR_LEN bytes from PKT[16..]
    LDI     R1, 16              ; R1 = pkt_idx
    LDI     R0, 2
    PKTLD   R2, [R0]            ; R2 = wr_rem
wr_loop:
    CSRW    CRC_POLY_LO, R1     ; save pkt_idx
    CSRW    CRC_POLY_HI, R2     ; save wr_rem
    PKTLD   R0, [R1]            ; load byte to send
    CALL    send_byte
    SUBI    R0, 0
    BNZ     nack_abort
    CSRR    R1, CRC_POLY_LO     ; restore pkt_idx
    CSRR    R2, CRC_POLY_HI     ; restore wr_rem
    ADDI    R1, 1
    DJNZ    R2, wr_loop

check_read:
    ; Check RD_LEN (PKT[3])
    LDI     R0, 3
    PKTLD   R2, [R0]            ; R2 = RD_LEN
    SUBI    R2, 0
    BZ      finish_ok

    ; If WR_LEN > 0, issue Repeated-START; else issue START
    LDI     R0, 2
    PKTLD   R1, [R0]            ; R1 = WR_LEN
    SUBI    R1, 0
    BZ      rd_start

    ; Repeated-START: SDA=Z, +Q, SCL=Z, +Q, (stretch), SDA=0, +Q, SCL=0
    ADDDL   R3
    PINOD.AT 0x1, 0x1           ; SDA=Z
    ADDDL   R3
    ADDDL   #4                  ; ensure t_LOW >= 1300 ns at 400 kHz
    PINOD.AT 0x2, 0x2           ; SCL=Z
    WAITDL
sr_str:
    BPIN    P1, 0, sr_str_wait
    JMP     sr_hi
sr_str_wait:
    SYNCDL
    BPIN    P1, 0, sr_str_wait
sr_hi:
    ADDDL   R3
    ADDDL   R3                  ; t_SU;STA >= 4700 ns at 100 kHz
    PINOD.AT 0x1, 0x0           ; SDA=0
    ADDDL   R3
    ADDDL   R3                  ; t_HD;STA >= 4000 ns at 100 kHz
    PINOD.AT 0x2, 0x0           ; SCL=0
    JMP     rd_addr

rd_start:
    ADDDL   R3
    PINOD.AT 0x1, 0x0           ; SDA=0
    ADDDL   R3
    ADDDL   R3                  ; t_HD;STA >= 4000 ns at 100 kHz
    PINOD.AT 0x2, 0x0           ; SCL=0

rd_addr:
    ; Send address byte: (ADDR_7BIT << 1) | 1
    LDI     R0, 1
    PKTLD   R0, [R0]
    SHL     R0, 1
    ORI     R0, 1
    CALL    send_byte
    SUBI    R0, 0
    BNZ     nack_abort

    ; Read loop: RD_LEN bytes to PKT[32..]
    LDI     R1, 32              ; R1 = dst pkt_idx
    LDI     R0, 3
    PKTLD   R2, [R0]            ; R2 = rd_rem
rd_loop:
    CSRW    CRC_POLY_LO, R1     ; save dst pkt_idx
    CSRW    CRC_POLY_HI, R2     ; save rd_rem
    LDI     R0, 0               ; ACK=0 for bytes 0..RD_LEN-2
    SUBI    R2, 1
    BNZ     rd_do_byte
    LDI     R0, 1               ; NACK=1 for final byte
rd_do_byte:
    CALL    read_byte
    CSRR    R1, CRC_POLY_LO     ; restore dst pkt_idx
    CSRR    R2, CRC_POLY_HI     ; restore rd_rem
    PKTST   [R1]+, R0           ; store received byte, increment R1
    DJNZ    R2, rd_loop

finish_ok:
    CALL    do_stop
    LDI     R1, 4
    LDI     R0, 0
    PKTST   [R1], R0            ; PKT[4] = 0 (OK)
    HALT

nack_abort:
    CALL    do_stop
    LDI     R1, 4
    LDI     R0, 1
    PKTST   [R1], R0            ; PKT[4] = 1 (NACK)
    HALT

; ------------------------------------------------------------
; send_byte: sends R0[7:0] MSB-first, checks ACK.
; Returns R0 = 0 (ACK) or 1 (NACK). Uses R0, R1, R2; preserves R3 (Q).
; ------------------------------------------------------------
send_byte:
    LDI     R2, 8
sb_loop:
    ADDDL   R3
    LDI     R1, 0x80
    AND     R1, R0
    BZ      sb_zero
    PINOD.AT 0x1, 0x1           ; SDA=Z (bit=1)
    JMP     sb_clk
sb_zero:
    PINOD.AT 0x1, 0x0           ; SDA=0 (bit=0)
sb_clk:
    ADDDL   R3
    ADDDL   #4                  ; ensure t_LOW >= 1300 ns at 400 kHz (Q=38 -> 80 cyc)
    PINOD.AT 0x2, 0x2           ; SCL=Z
    WAITDL
sb_str:
    BPIN    P1, 0, sb_str_wait
    JMP     sb_hi
sb_str_wait:
    SYNCDL
    BPIN    P1, 0, sb_str_wait
sb_hi:
    ADDDL   R3
    ADDDL   R3
    PINOD.AT 0x2, 0x0           ; SCL=0
    SHL     R0, 1
    DJNZ    R2, sb_loop

    ; ACK bit: release SDA=Z, raise SCL=Z, sample SDA
    ADDDL   R3
    PINOD.AT 0x1, 0x1           ; SDA=Z
    ADDDL   R3
    ADDDL   #4                  ; ensure t_LOW >= 1300 ns at 400 kHz
    PINOD.AT 0x2, 0x2           ; SCL=Z
    WAITDL
sba_str:
    BPIN    P1, 0, sba_str_wait
    JMP     sba_hi
sba_str_wait:
    SYNCDL
    BPIN    P1, 0, sba_str_wait
sba_hi:
    ADDDL   R3
    WAITDL
    PINRD   R0, 0x1             ; Sample P0 (SDA)
    ANDI    R0, 1
    ADDDL   R3
    PINOD.AT 0x2, 0x0           ; SCL=0
    RET

; ------------------------------------------------------------
; read_byte: reads 8 bits MSB-first into R0, sends ACK=R0_in[0].
; Uses R0, R1, R2; preserves R3 (Q).
; ------------------------------------------------------------
read_byte:
    CSRW    MATCH_CFG, R0       ; save ack_bit
    LDI     R0, 0               ; clear accumulator
    LDI     R2, 8
    ADDDL   R3
    PINOD.AT 0x1, 0x1           ; Release SDA=Z
rb_loop:
    ADDDL   R3
    ADDDL   R3
    ADDDL   #4                  ; ensure t_LOW >= 1300 ns at 400 kHz
    PINOD.AT 0x2, 0x2           ; SCL=Z
    WAITDL
rb_str:
    BPIN    P1, 0, rb_str_wait
    JMP     rb_hi
rb_str_wait:
    SYNCDL
    BPIN    P1, 0, rb_str_wait
rb_hi:
    ADDDL   R3
    WAITDL
    PINRD   R1, 0x1             ; Sample P0 (SDA)
    ANDI    R1, 1
    SHL     R0, 1
    OR      R0, R1
    ADDDL   R3
    PINOD.AT 0x2, 0x0           ; SCL=0
    DJNZ    R2, rb_loop

    ; Drive ACK (0) or NACK (1=Z)
    CSRR    R1, MATCH_CFG
    ADDDL   R3
    SUBI    R1, 0
    BZ      rb_ack
    PINOD.AT 0x1, 0x1           ; NACK=Z
    JMP     rb_ack_clk
rb_ack:
    PINOD.AT 0x1, 0x0           ; ACK=0
rb_ack_clk:
    ADDDL   R3
    ADDDL   #4                  ; ensure t_LOW >= 1300 ns at 400 kHz
    PINOD.AT 0x2, 0x2           ; SCL=Z
    WAITDL
rba_str:
    BPIN    P1, 0, rba_str_wait
    JMP     rba_hi
rba_str_wait:
    SYNCDL
    BPIN    P1, 0, rba_str_wait
rba_hi:
    ADDDL   R3
    ADDDL   R3
    PINOD.AT 0x2, 0x0           ; SCL=0
    RET

; ------------------------------------------------------------
; do_stop: issues STOP (SDA=0, +Q, SCL=Z, +Q, SDA=Z)
; ------------------------------------------------------------
do_stop:
    ADDDL   R3
    PINOD.AT 0x1, 0x0           ; SDA=0
    ADDDL   R3
    ADDDL   #4                  ; ensure t_LOW >= 1300 ns at 400 kHz
    PINOD.AT 0x2, 0x2           ; SCL=Z
    WAITDL
st_str:
    BPIN    P1, 0, st_str_wait
    JMP     st_hi
st_str_wait:
    SYNCDL
    BPIN    P1, 0, st_str_wait
st_hi:
    ADDDL   R3
    ADDDL   R3                  ; t_SU;STO >= 4000 ns at 100 kHz
    PINOD.AT 0x1, 0x1           ; SDA=Z
    WAITDL
    RET
