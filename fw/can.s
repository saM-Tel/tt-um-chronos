; fw/can.s - Chronos-16 CAN 2.0A (ISO 11898-1) 1 Mbps controller
; Lane 0 at 60 MHz, PIN_MAP=0x3210, P0=uio[0] open-drain.
; Bit time = 60 cycles, sample point = +45 cycles (75%).
; CRC-15 poly 0x4599, STUFF_CFG=0x1C00 (CRC_WIDTH=14, MSB-first), init 0.
; TX bits are driven with PINBITOD.AT.SHR from R1: bit0 is the
; current bit, MSB first after SHR by (n-1). Stuff state in R3:
; R3 = run + last*8, run = consecutive identical wire bits.
; After a stuff bit: run=1, last=stuff bit.

.equ PKT_MODE,      0
.equ PKT_TX_ID,     1
.equ PKT_TX_DLC,    2
.equ PKT_TX_DATA,   3
.equ PKT_STATUS,    16
.equ PKT_RX_ID,     17
.equ PKT_RX_DLC,    18
.equ PKT_RX_DATA,   19
.equ SCR_PTR,       30
.equ SCR_LEFT,      31
.equ SCR_ID,        32
.equ SCR_DLC,       33
.equ SCR_DST,       34
.equ SCR_BUF,       40

.equ CRC_POLY_VAL,  0x4599
.equ STUFF_CFG_VAL, 0x1C00
.equ PIN_MAP_VAL,   0x3210

start:
    LI   R0, PIN_MAP_VAL
    CSRW PIN_MAP, R0
    PINOD 1, 1
    LI   R0, CRC_POLY_VAL
    CSRW CRC_POLY_LO, R0
    CSRW CRC_POLY_HI, #0
    LI   R0, STUFF_CFG_VAL
    CSRW STUFF_CFG, R0
    CSRW CRC_LO, #0
    CSRW CRC_HI, #0
    LI   R0, PKT_MODE
    PKTLD R0, [R0]
    BNZ  rx_main

; ============================ TX MODE ============================
tx_main:
    LI   R0, PKT_TX_ID
    PKTLD R1, [R0]
    SHL  R1, 5
    BITREV R1, R1
    LI   R0, SCR_ID
    PKTST [R0], R1
    SYNCDL
    ADDDL #60
    LDI  R3, 0
    LDI  R1, 0
    CALL tx_shr

    LI   R0, SCR_ID
    PKTLD R1, [R0]
    LDI  R2, 11
tx_id_loop:
    CALL tx_id_bit
    DJNZ R2, tx_id_loop
    LDI  R1, 0
    CALL tx_shr
    LDI  R1, 0
    CALL tx_shr
    LDI  R1, 0
    CALL tx_shr

    LI   R0, PKT_TX_DLC
    PKTLD R1, [R0]
    LI   R0, SCR_LEFT
    PKTST [R0], R1
    SHL  R1, 12
    BITREV R1, R1
    LDI  R2, 4
tx_dlc_loop:
    CALL tx_shr
    DJNZ R2, tx_dlc_loop

    LI   R0, PKT_TX_DATA
    LI   R1, SCR_PTR
    PKTST [R1], R0
tx_byte_loop:
    LI   R0, SCR_LEFT
    PKTLD R2, [R0]
    BZ   tx_crc
    SUBI R2, 1
    PKTST [R0], R2
    LI   R0, SCR_PTR
    PKTLD R2, [R0]
    PKTLD R1, [R2]+
    PKTST [R0], R2
    SHL  R1, 8
    BITREV R1, R1
    LDI  R2, 8
tx_data_loop:
    CALL tx_shr
    DJNZ R2, tx_data_loop
    JMP  tx_byte_loop

tx_crc:
    CSRR R1, CRC_LO
    SHL  R1, 1
    BITREV R1, R1
    LDI  R2, 15
tx_crc_loop:
    CALL tx_crc_shr
    DJNZ R2, tx_crc_loop

    PINOD.AT 1, 1
    ADDDL #60
    PINOD.AT 1, 1
    ADDDL #45
    PINRD.AT R0, 1
    ADDDL #15
    LI   R1, PKT_STATUS
    PKTST [R1], R0
    LDI  R2, 8
tx_eof_loop:
    PINOD.AT 1, 1
    ADDDL #60
    DJNZ R2, tx_eof_loop
    PINOD 1, 1
    HALT

; tx_shr: drive R1[0] at DL, shift R1 right, CRCSTEP the driven bit,
; then count it in R3 and insert a stuff bit if the run reaches 5.
; Preserves R1 (shifted), R2; clobbers R0.
tx_shr:
    MOV  R0, R1
    ANDI R0, 1
    BZ   tx_shr0
    CRCSTEP R0
    PINBITOD.AT.SHR R1
    ADDDL #60
    MOV  R0, R3
    BZ   tx_shr1_first
    SUBI R0, 8
    BNC  tx_shr1_first
    ADDI R3, 1
    MOV  R0, R3
    SUBI R0, 13
    BZ   tx_shr1_stuff
    RET
tx_shr1_first:
    LDI  R3, 9
    RET
tx_shr1_stuff:
    PINOD.AT 1, 0
    ADDDL #60
    LDI  R3, 1
    RET
tx_shr0:
    CRCSTEP R0
    PINBITOD.AT.SHR R1
    ADDDL #60
    MOV  R0, R3
    BZ   tx_shr0_first
    SUBI R0, 8
    BC   tx_shr0_first
    ADDI R3, 1
    MOV  R0, R3
    SUBI R0, 5
    BZ   tx_shr0_stuff
    RET
tx_shr0_first:
    LDI  R3, 1
    RET
tx_shr0_stuff:
    PINOD.AT 1, 1
    ADDDL #60
    LDI  R3, 9
    RET

; tx_crc_shr: drive R1[0] at DL, shift R1, count in R3 and stuff
; if run reaches 5. No CRCSTEP (CRC bits are not stepped).
; Preserves R1 (shifted), R2; clobbers R0.
tx_crc_shr:
    MOV  R0, R1
    ANDI R0, 1
    BZ   tx_crc_shr0
    PINBITOD.AT.SHR R1
    ADDDL #60
    MOV  R0, R3
    BZ   tx_crc_shr1_first
    SUBI R0, 8
    BNC  tx_crc_shr1_first
    ADDI R3, 1
    MOV  R0, R3
    SUBI R0, 13
    BZ   tx_crc_shr1_stuff
    RET
tx_crc_shr1_first:
    LDI  R3, 9
    RET
tx_crc_shr1_stuff:
    PINOD.AT 1, 0
    ADDDL #60
    LDI  R3, 1
    RET
tx_crc_shr0:
    PINBITOD.AT.SHR R1
    ADDDL #60
    MOV  R0, R3
    BZ   tx_crc_shr0_first
    SUBI R0, 8
    BC   tx_crc_shr0_first
    ADDI R3, 1
    MOV  R0, R3
    SUBI R0, 5
    BZ   tx_crc_shr0_stuff
    RET
tx_crc_shr0_first:
    LDI  R3, 1
    RET
tx_crc_shr0_stuff:
    PINOD.AT 1, 1
    ADDDL #60
    LDI  R3, 9
    RET

; tx_id_bit: drive R1[0] at DL, shift R1, CRCSTEP. For a recessive
; 1, count the run before the +45 sample and sample P0; abort on
; dominant, then stuff if the run reaches 5. For a 0, count after
; ADDDL #60 and stuff if needed. Caller loop is a bare CALL/DJNZ
; so the post-sample path to the next drive stays under 15 cycles.
; Preserves R1 (shifted), R2; clobbers R0.
tx_id_bit:
    MOV  R0, R1
    ANDI R0, 1
    BZ   id0_path
    CRCSTEP R0
    PINBITOD.AT.SHR R1
    ADDDL #45
    MOV  R0, R3
    BZ   id1_first
    SUBI R0, 8
    BNC  id1_first
    ADDI R3, 1
    JMP  id1_sample
id1_first:
    LDI  R3, 9
id1_sample:
    PINRD.AT R0, 1
    ADDDL #15
    BZ   arb_lost
    MOV  R0, R3
    SUBI R0, 13
    BZ   id1_stuff
    RET
id1_stuff:
    PINOD.AT 1, 0
    ADDDL #60
    LDI  R3, 1
    RET
id0_path:
    CRCSTEP R0
    PINBITOD.AT.SHR R1
    ADDDL #60
    MOV  R0, R3
    BZ   id0_first
    SUBI R0, 8
    BC   id0_first
    ADDI R3, 1
    MOV  R0, R3
    SUBI R0, 5
    BZ   id0_stuff
    RET
id0_first:
    LDI  R3, 1
    RET
id0_stuff:
    PINOD.AT 1, 1
    ADDDL #60
    LDI  R3, 9
    RET
arb_lost:
    PINOD 1, 1
    LI   R0, PKT_STATUS
    LDI  R1, 2
    PKTST [R0], R1
    HALT

; ============================ RX MODE ============================
rx_main:
    PINOD 1, 1
    WAITEV P0, FALL, 2
    ADDDL #45
    PINRD.AT R0, 1
    ADDDL #15
    CRCSTEP R0
    LDI  R3, 1

    LDI  R1, 0
    LDI  R2, 11
rx_id_loop:
    CALL rx_get_bit
    CRCSTEP R0
    ADD  R1, R1
    OR   R1, R0
    DJNZ R2, rx_id_loop
    LI   R0, PKT_RX_ID
    PKTST [R0], R1

    CALL rx_get_bit
    CRCSTEP R0
    CALL rx_get_bit
    CRCSTEP R0
    CALL rx_get_bit
    CRCSTEP R0

    LDI  R1, 0
    LDI  R2, 4
rx_dlc_loop:
    CALL rx_get_bit
    CRCSTEP R0
    ADD  R1, R1
    OR   R1, R0
    DJNZ R2, rx_dlc_loop
    LI   R0, PKT_RX_DLC
    PKTST [R0], R1
    LI   R0, SCR_LEFT
    PKTST [R0], R1

    LI   R0, PKT_RX_DATA
    LI   R1, SCR_PTR
    PKTST [R1], R0
rx_byte_loop:
    LI   R0, SCR_LEFT
    PKTLD R2, [R0]
    BZ   rx_crc
    SUBI R2, 1
    PKTST [R0], R2
    LDI  R1, 0
    LDI  R2, 8
rx_data_loop:
    CALL rx_get_bit
    CRCSTEP R0
    ADD  R1, R1
    OR   R1, R0
    DJNZ R2, rx_data_loop
    LI   R0, SCR_PTR
    PKTLD R2, [R0]
    PKTST [R2]+, R1
    PKTST [R0], R2
    JMP  rx_byte_loop

rx_crc:
    LDI  R1, 0
    LDI  R2, 15
rx_crc_loop:
    CALL rx_get_bit
    ADD  R1, R1
    OR   R1, R0
    DJNZ R2, rx_crc_loop
    CSRR R0, CRC_LO
    CMP  R0, R1
    BZ   rx_crc_ok
    LDI  R2, 1
    JMP  rx_crc_delim
rx_crc_ok:
    LDI  R2, 0
rx_crc_delim:
    ADDDL #45
    PINRD.AT R0, 1
    ADDDL #15
    BZ   rx_crc_delim_bad
    JMP  rx_crc_decide
rx_crc_delim_bad:
    LDI  R2, 1
rx_crc_decide:
    MOV  R0, R2
    BZ   rx_ack_good
    PINOD.AT 1, 1
    ADDDL #60
    LDI  R2, 8
    JMP  rx_eof_bad
rx_ack_good:
    PINOD.AT 1, 0
    ADDDL #60
    LDI  R2, 8
rx_eof_loop:
    PINOD.AT 1, 1
    ADDDL #60
    DJNZ R2, rx_eof_loop
    LI   R0, PKT_STATUS
    LDI  R1, 0
    PKTST [R0], R1
    PINOD 1, 1
    HALT
rx_eof_bad:
    PINOD.AT 1, 1
    ADDDL #60
    DJNZ R2, rx_eof_bad
    LI   R0, PKT_STATUS
    LDI  R1, 1
    PKTST [R0], R1
    PINOD 1, 1
    HALT

rx_stuff_err:
    PINOD 1, 1
    LI   R0, PKT_STATUS
    LDI  R1, 2
    PKTST [R0], R1
    HALT

; rx_get_bit: sample at +45, update state, consume stuff bit if run
; reaches 5. Returns data bit in R0; preserves R1, R2.
rx_get_bit:
    ADDDL #45
    PINRD.AT R0, 1
    ADDDL #15
    BNZ  rgb1
    MOV  R0, R3
    BZ   rgb0_first
    SUBI R0, 8
    BC   rgb0_first
    ADDI R3, 1
    MOV  R0, R3
    SUBI R0, 5
    BZ   rgb0_stuff
    LDI  R0, 0
    RET
rgb0_first:
    LDI  R3, 1
    LDI  R0, 0
    RET
rgb0_stuff:
    ADDDL #45
    PINRD.AT R0, 1
    ADDDL #15
    BZ   rx_stuff_err
    LDI  R3, 9
    LDI  R0, 0
    RET
rgb1:
    MOV  R0, R3
    BZ   rgb1_first
    SUBI R0, 8
    BNC  rgb1_first
    ADDI R3, 1
    MOV  R0, R3
    SUBI R0, 13
    BZ   rgb1_stuff
    LDI  R0, 1
    RET
rgb1_first:
    LDI  R3, 9
    LDI  R0, 1
    RET
rgb1_stuff:
    ADDDL #45
    PINRD.AT R0, 1
    ADDDL #15
    BNZ  rx_stuff_err
    LDI  R3, 1
    LDI  R0, 1
    RET
