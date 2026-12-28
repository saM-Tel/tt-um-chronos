; Chronos-16 ARM SWD Host Controller (fw/swd.s)
; Target: tt_um_chronos at 60 MHz, Lane 0
; Pin Map: CSR 0 (PIN_MAP) = 0x3210
;   P0 = uio[0] = SWDIO (bidirectional)
;   P1 = uio[1] = SWCLK (push-pull output, idle low)
;
; Shared Packet SRAM:
;   PKT[0] = HALF_PERIOD (cycles, >= 20)
;   PKT[1] = CMD_FLAGS: [0]=DO_RESET_SWITCH, [1]=IS_READ, [2]=APnDP, [4:3]=ADDR[3:2]
;   PKT[2] = WDATA_LO
;   PKT[3] = WDATA_HI
;   PKT[4] = STATUS: {12'd0, PARITY_ERR[0], ACK[2:0]}
;   PKT[5] = RDATA_LO
;   PKT[6] = RDATA_HI
; Scratch SRAM:
;   PKT[8]  = HALF_PERIOD
;   PKT[9]  = CMD_FLAGS
;   PKT[10] = REQ (8-bit SWD request)
;   PKT[11] = WPARITY (0 or 1)
;   PKT[12] = ACK (3-bit)
;   PKT[13] = RPARITY_EXP (computed parity of RDATA)

.equ S_HP,      8
.equ S_FLAGS,   9
.equ S_REQ,     10
.equ S_WPAR,    11
.equ S_ACK,     12
.equ S_RPAR,    13

start:
    LI      R0, 0x3210
    CSRW    PIN_MAP, R0
    PINOE   0x3, 0x3            ; P0=SWDIO, P1=SWCLK outputs
    PIN     0x3, 0x0            ; SWDIO=0, SWCLK=0

    ; Load PKT[0..3] into scratch
    LDI     R1, 0
    PKTLD   R0, [R1]+           ; R0 = HALF_PERIOD
    LDI     R2, S_HP
    PKTST   [R2]+, R0           ; S_HP = HALF_PERIOD
    PKTLD   R3, [R1]+           ; R3 = CMD_FLAGS
    PKTST   [R2], R3            ; S_FLAGS = CMD_FLAGS

    ; Precompute SWD request byte:
    ; {Park=1, Stop=0, Parity, A[3], A[2], RnW, APnDP, Start=1}
    ; CMD_FLAGS: [1]=RnW(IS_READ), [2]=APnDP, [3]=A[2], [4]=A[3]
    MOV     R0, R3
    SHR     R0, 1
    ANDI    R0, 1               ; R0 = RnW
    MOV     R1, R3
    SHR     R1, 2
    ANDI    R1, 1               ; R1 = APnDP
    MOV     R2, R0
    XOR     R2, R1              ; R2 = RnW ^ APnDP

    ; Start building req in R0:
    ; bit0 = 1, bit1 = APnDP, bit2 = RnW
    SHL     R0, 2               ; R0 = RnW << 2
    SHL     R1, 1               ; R1 = APnDP << 1
    OR      R0, R1
    ORI     R0, 1               ; R0 = (RnW<<2) | (APnDP<<1) | 1

    ; Add A[2] (CMD_FLAGS[3] -> req[3]) and A[3] (CMD_FLAGS[4] -> req[4])
    MOV     R1, R3
    ANDI    R1, 0x08            ; R1 = A[2] at bit 3
    OR      R0, R1
    SHR     R1, 3               ; R1 = A[2] at bit 0
    XOR     R2, R1

    MOV     R1, R3
    SHR     R1, 1
    ANDI    R1, 0x08            ; R1 = A[3] at bit 3
    SHL     R1, 1               ; R1 = A[3] at bit 4
    OR      R0, R1
    SHR     R1, 4               ; R1 = A[3] at bit 0
    XOR     R2, R1              ; R2 = even parity bit (0 or 1)

    SHL     R2, 5               ; parity at bit 5
    OR      R0, R2
    LDI     R1, 0x80            ; Park = 1 at bit 7
    OR      R0, R1
    LDI     R2, S_REQ
    PKTST   [R2], R0

    ; Precompute WPARITY (even parity of PKT[2] ^ PKT[3])
    LDI     R1, 2
    PKTLD   R0, [R1]+           ; R0 = WDATA_LO
    PKTLD   R1, [R1]            ; R1 = WDATA_HI
    XOR     R0, R1              ; 16-bit XOR
    CALL    parity16            ; R0 = 0 or 1
    LDI     R2, S_WPAR
    PKTST   [R2], R0

    ; Reload HALF_PERIOD into R0 and anchor deadline
    LDI     R2, S_HP
    PKTLD   R0, [R2]
    SYNCDL

    ; Check DO_RESET_SWITCH (CMD_FLAGS[0])
    LDI     R2, S_FLAGS
    PKTLD   R3, [R2]
    ANDI    R3, 1
    BZ      send_req

    ; --- Line Reset (>=50 high, use 56) ---
    PIN     0x1, 0x1            ; SWDIO = 1
    LDI     R1, 56
rst1_loop:
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, rst1_loop

    ; --- JTAG-to-SWD switch sequence 0xE79E LSB-first ---
    LI      R3, 0xE79E
    LDI     R1, 16
sw_loop:
    PINBIT.SHR R3
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, sw_loop

    ; --- Second Line Reset (56 high) ---
    PIN     0x1, 0x1            ; SWDIO = 1
    LDI     R1, 56
rst2_loop:
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, rst2_loop

    ; --- 2 idle low cycles ---
    PIN     0x1, 0x0            ; SWDIO = 0
    LDI     R1, 2
idle_pre_loop:
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, idle_pre_loop

send_req:
    LDI     R2, S_REQ
    PKTLD   R3, [R2]
    LDI     R1, 8
req_loop:
    PINBIT.SHR R3
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, req_loop

    ; --- 1 turnaround cycle (SWDIO Hi-Z) ---
    PINOE   0x1, 0x0            ; SWDIO = Hi-Z
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0

    ; --- Sample 3-bit ACK LSB-first ---
    LDI     R3, 0               ; ACK accumulator
    ; ACK[0]
    ADDDL   R0
    PINRD   R2, 1
    PIN.AT  0x2, 0x2
    OR      R3, R2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    ; ACK[1]
    ADDDL   R0
    PINRD   R2, 1
    PIN.AT  0x2, 0x2
    SHL     R2, 1
    OR      R3, R2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    ; ACK[2]
    ADDDL   R0
    PINRD   R2, 1
    PIN.AT  0x2, 0x2
    SHL     R2, 2
    OR      R3, R2
    ADDDL   R0
    PIN.AT  0x2, 0x0

    LDI     R2, S_ACK
    PKTST   [R2], R3
    SUBI    R3, 1               ; check ACK == 0b001
    BNZ     ack_not_ok

    ; Check IS_READ (CMD_FLAGS[1])
    LDI     R2, S_FLAGS
    PKTLD   R3, [R2]
    ANDI    R3, 2
    BZ      do_write

    ; --- SWD Read: 16 bits RDATA_LO ---
    LDI     R3, 0
    LDI     R1, 16
rd_lo_loop:
    SHR     R3, 1
    ADDDL   R0
    PINRD   R2, 1
    PIN.AT  0x2, 0x2
    BZ      rd_lo_z
    LDI     R2, 0x80
    SHL     R2, 8
    OR      R3, R2
rd_lo_z:
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, rd_lo_loop
    LDI     R2, 5
    PKTST   [R2], R3            ; PKT[5] = RDATA_LO

    ; --- SWD Read: 16 bits RDATA_HI ---
    LDI     R3, 0
    LDI     R1, 16
rd_hi_loop:
    SHR     R3, 1
    ADDDL   R0
    PINRD   R2, 1
    PIN.AT  0x2, 0x2
    BZ      rd_hi_z
    LDI     R2, 0x80
    SHL     R2, 8
    OR      R3, R2
rd_hi_z:
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, rd_hi_loop
    LDI     R2, 6
    PKTST   [R2], R3            ; PKT[6] = RDATA_HI

    ; --- SWD Read: 1 bit RPARITY ---
    ADDDL   R0
    PINRD   R3, 1
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0

    ; --- 1 turnaround cycle (SWDIO still Hi-Z) ---
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0

    ; --- Reclaim SWDIO=0 and 8 idle cycles ---
    PIN     0x1, 0x0
    PINOE   0x1, 0x1
    LDI     R1, 8
rd_idle_loop:
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, rd_idle_loop

    ; Compute even parity of RDATA and compare with RPARITY (in R3)
    LDI     R1, 5
    PKTLD   R0, [R1]+           ; RDATA_LO
    PKTLD   R2, [R1]            ; RDATA_HI
    XOR     R0, R2
    CALL    parity16            ; R0 = expected parity (0 or 1)
    XOR     R0, R3              ; 0 if match, 1 if mismatch
    SHL     R0, 3               ; PARITY_ERR at bit 3
    ORI     R0, 1               ; ACK = 0b001
    LDI     R2, 4
    PKTST   [R2], R0            ; PKT[4] = STATUS
    HALT

do_write:
    ; --- 1 turnaround cycle (SWDIO still Hi-Z) ---
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0

    ; --- Reclaim SWDIO ---
    PINOE   0x1, 0x1

    ; --- Drive WDATA_LO (16 bits) ---
    LDI     R2, 2
    PKTLD   R3, [R2]
    LDI     R1, 16
wr_lo_loop:
    PINBIT.SHR R3
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, wr_lo_loop

    ; --- Drive WDATA_HI (16 bits) ---
    LDI     R2, 3
    PKTLD   R3, [R2]
    LDI     R1, 16
wr_hi_loop:
    PINBIT.SHR R3
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, wr_hi_loop

    ; --- Drive WPARITY (1 bit) ---
    LDI     R2, S_WPAR
    PKTLD   R3, [R2]
    PINBIT  R3
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0

    ; --- 8 trailing idle low cycles ---
    PIN     0x1, 0x0
    LDI     R1, 8
wr_idle_loop:
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, wr_idle_loop

    ; Write STATUS=1, RDATA_LO=0, RDATA_HI=0
    LDI     R2, 4
    LDI     R3, 1
    PKTST   [R2]+, R3
    LDI     R3, 0
    PKTST   [R2]+, R3
    PKTST   [R2], R3
    HALT

ack_not_ok:
    ; --- 1 turnaround cycle (SWDIO still Hi-Z) ---
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0

    ; --- Reclaim SWDIO=0 and 8 idle cycles ---
    PIN     0x1, 0x0
    PINOE   0x1, 0x1
    LDI     R1, 8
err_idle_loop:
    ADDDL   R0
    PIN.AT  0x2, 0x2
    ADDDL   R0
    PIN.AT  0x2, 0x0
    DJNZ    R1, err_idle_loop

    ; Write STATUS=ACK, RDATA_LO=0, RDATA_HI=0
    LDI     R2, S_ACK
    PKTLD   R3, [R2]
    LDI     R2, 4
    PKTST   [R2]+, R3
    LDI     R3, 0
    PKTST   [R2]+, R3
    PKTST   [R2], R3
    HALT

; Subroutine parity16: input R0 (16-bit), output R0 (0 or 1), clobbers R1
parity16:
    MOV     R1, R0
    SHR     R1, 8
    XOR     R0, R1
    MOV     R1, R0
    SHR     R1, 4
    XOR     R0, R1
    MOV     R1, R0
    SHR     R1, 2
    XOR     R0, R1
    MOV     R1, R0
    SHR     R1, 1
    XOR     R0, R1
    ANDI    R0, 1
    RET
