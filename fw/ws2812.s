; WS2812B 800 kHz driver for Chronos-16 Lane 0 at 60 MHz
; P0 = uio[0] = WS2812B DIN (push-pull output, idles low)

.equ PKT_N_PIXELS, 0
.equ PKT_DATA,     1
.equ PKT_STATUS,   500

    ; Configure P0 pin map and push-pull output idle low
    LI   R0, 0x3210
    CSRW PIN_MAP, R0

    LDI  R0, 0x10
    CSRW PIN_OUT, R0

    ; Configure PWM-3slot 800 kHz PHY (PERIOD=25, FRAC=0 -> 416.67 ns/slot)
    LI   R0, 0x0190
    CSRW DPLL_CFG, R0

    CSRW PHY_CFG, #5          ; LINE_MODE=5 PWM-3slot, push-pull, MSB-first, CPOL=0

    LDI  R0, 0x70
    CSRW STUFF_CFG, R0        ; WORD_BITS=7 (8-bit bytes), stuffing off

    ; Pulse PHY_RST (bit 2) | TX_FLUSH (bit 3) = 0x0C
    CSRW PHY_CTRL, #0x0C
    CSRW PHY_CTRL, #0

    ; Read N_PIXELS from PKT[0]
    LDI  R1, PKT_N_PIXELS
    PKTLD R2, [R1]+           ; R2 = N_PIXELS, R1 = 1 (PKT_DATA)

    ; If N_PIXELS == 0, jump directly to reset latch
    LDI  R0, 0
    CMP  R2, R0
    BZ   reset_latch

    ; Compute byte count R3 = 3 * N_PIXELS
    MOV  R3, R2
    ADD  R3, R2
    ADD  R3, R2

    ; Pre-load first byte into TX_DATA before enabling TX
    PKTLD R0, [R1]+
    CSRW TX_DATA, R0
    SUBI R3, 1

    ; Enable TX (TX_EN = 1)
    CSRW PHY_CTRL, #1

stream_loop:
    LDI  R0, 0
    CMP  R3, R0
    BZ   wait_tx_done

wait_fifo_space:
    CSRR R0, PHY_CTRL
    ANDI R0, 0x08             ; bit 3 = TX_FULL
    BNZ  wait_fifo_space

    PKTLD R0, [R1]+
    CSRW TX_DATA, R0
    SUBI R3, 1
    JMP  stream_loop

wait_tx_done:
    CSRR R0, PHY_CTRL
    ANDI R0, 0x04             ; bit 2 = TX_BUSY
    BNZ  wait_tx_done

reset_latch:
    ; Disable TX_EN while keeping P0 driven low (PIN_OUT = 0x10)
    CSRW PHY_CTRL, #0

    ; Hold P0 low for >= 3000 cycles (>= 50 us at 60 MHz) via hardware deadlines
    SYNCDL
    LI   R0, 3100
    ADDDL R0
    WAITDL

    ; Write completion status PKT[500] = N_PIXELS
    LI   R1, PKT_STATUS
    PKTST [R1], R2

    HALT
