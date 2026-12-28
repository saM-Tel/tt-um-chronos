; USB low-speed SETUP token via hardware PHY (NRZI, differential, 40 cyc/bit)
; + DATA0 receive via PHY with software CRC16. RX configured before TX and
; armed during the EOP so the first sync bit is not missed.
        LI   R0, 0x0010
        CSRW PIN_MAP, R0
        LI   R0, 0x0000
        CSRW PIN_OUT, R0
        LI   R0, 0x0140
        CSRW DPLL_CFG, R0
        LI   R0, 0x30B1
        CSRW PHY_CFG, R0
        LI   R0, 0x6176
        CSRW STUFF_CFG, R0
        LI   R0, 0xFF80
        CSRW MATCH_CFG, R0
        LI   R0, 0x6176
        CSRW STUFF_CFG, R0
        LI   R0, 0xA001
        CSRW CRC_POLY_LO, R0
        LI   R0, 0x0000
        CSRW CRC_POLY_HI, R0
; Enable TX idle (drives J) for 40 cycles before the first token bit.
        LI   R0, 0x01
        CSRW PHY_CTRL, R0
        LI   R1, 40
idle:   DJNZ R1, idle
; Queue all four token words (CRC5 over the 11 address/endpoint bits,
; all zero: state 0x1D after 11 zeros, final XOR 0x1F -> 0x02, <<3 = 0x10).
        LI   R0, 0x0080
        PUSH R0
        LI   R0, 0x002D
        PUSH R0
        LI   R0, 0x0000
        PUSH R0
        LI   R0, 0x0010
        PUSH R0
        LI   R1, 0xB0B1
        LI   R2, 1270
txwait: DJNZ R2, txwait
; EOP: FORCE_SE0 exactly 80 cycles, then idle J exactly 40 cycles.
; Arm RX during SE0 so the first sync bit is not missed.
        CSRW PHY_CFG, R1
        LI   R0, 0x21
        CSRW PHY_CTRL, R0
        LI   R1, 75
se:     DJNZ R1, se
        LI   R0, 0x30B1
        CSRW PHY_CFG, R0
        LI   R0, 0x01
        CSRW PHY_CTRL, R0
        LI   R1, 37
jj:     DJNZ R1, jj
; Release TX; drive J via PIN_OUT (P0 released, P1 high), RX still off.
        LI   R0, 0x00
        CSRW PHY_CTRL, R0
        LI   R0, 0x0022
        CSRW PIN_OUT, R0
        TIME R0
        LI   R1, 4096
        ADD  R0, R1
        SETDL R0
; Wait for the first sync edge (J->K on P0), then enable RX mid-bit.
        WAITEV P0, RISE, 0, TO
        BZ   rx_timeout
        LI   R0, 0xFFFF
        CSRW CRC_LO, R0
        LI   R0, 0x0000
        CSRW CRC_HI, R0
        LI   R0, 0x22
        CSRW PHY_CTRL, R0
; PID -> PKT[32], must be 0xC3
        WAITEV RX, LOW, 0, TO
        BZ   rx_timeout
        POP  R2, BLOCK
        CSRR R0, PHY_CTRL
        SHR  R0, 8
        ANDI R0, 1
        BNZ  err_stuff
        LI   R0, 0x00C3
        CMP  R2, R0
        BNZ  err_stuff
        LDI  R1, 32
        PKTST [R1], R2
; payload 1 -> PKT[33]
        WAITEV RX, LOW, 0, TO
        BZ   rx_timeout
        POP  R2, BLOCK
        CSRR R0, PHY_CTRL
        SHR  R0, 8
        ANDI R0, 1
        BNZ  err_stuff
        LDI  R1, 33
        PKTST [R1], R2
; payload 2 -> PKT[34]
        WAITEV RX, LOW, 0, TO
        BZ   rx_timeout
        POP  R2, BLOCK
        CSRR R0, PHY_CTRL
        SHR  R0, 8
        ANDI R0, 1
        BNZ  err_stuff
        LDI  R1, 34
        PKTST [R1], R2
; CRC low -> PKT[35]
        WAITEV RX, LOW, 0, TO
        BZ   rx_timeout
        POP  R2, BLOCK
        CSRR R0, PHY_CTRL
        SHR  R0, 8
        ANDI R0, 1
        BNZ  err_stuff
        LDI  R1, 35
        PKTST [R1], R2
; CRC high -> PKT[36]
        WAITEV RX, LOW, 0, TO
        BZ   rx_timeout
        POP  R2, BLOCK
        CSRR R0, PHY_CTRL
        SHR  R0, 8
        ANDI R0, 1
        BNZ  err_stuff
        LI   R1, 36
        PKTST [R1], R2
; Hardware CRC16 residue (init 0xFFFF, poly 0xA001) over PID+payload+field
        LI   R0, 0
        CSRW PHY_CTRL, R0
        CSRR R3, CRC_LO
        LI   R0, 0x8561
        CMP  R3, R0
        BNZ  err_crc
        CSRR R3, CRC_HI
        SUBI R3, 0
        BNZ  err_crc
        CSRR R3, CRC_HI
        SUBI R3, 0
        BNZ  err_crc
; Success: PKT[16]=pay1, PKT[17]=pay2, PKT[4]=0
        LI   R0, 0
        CSRW PHY_CTRL, R0
        LDI  R2, 33
        PKTLD R1, [R2]+
        PKTLD R0, [R2]
        LDI  R2, 16
        PKTST [R2]+, R1
        PKTST [R2], R0
        LDI  R2, 4
        LDI  R1, 0
        PKTST [R2], R1
        HALT
rx_timeout:
        LI   R0, 2
        JMP  store_status
err_crc:
        LI   R0, 1
        JMP  store_status
err_stuff:
        LI   R0, 3
        JMP  store_status
store_status:
        LI   R1, 0
        CSRW PHY_CTRL, R1
        LDI  R1, 4
        PKTST [R1], R0
        HALT
