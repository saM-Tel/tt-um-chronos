; fw/uart.s - Chronos-16 8N1 UART TX and RX firmware
; Pin map: 0x0800 (P0 = uio[0] TX, P2 = ui_in[3] RX)
; Packet SRAM layout:
;   PKT[0]             : DPLL_CFG ((PERIOD << 4) | FRAC)
;   PKT[1]             : TX_COUNT (0..16)
;   PKT[2]             : RX_COUNT (0..16)
;   PKT[16..16+TX-1]   : TX bytes in bits [7:0]
;   PKT[32..32+RX-1]   : RX frames ({stop, data[7:0]})

        .equ PIN_MAP_VAL,   0x0800
        .equ PIN_OUT_IDLE,  0x0011
        .equ PHY_CFG_TX,    0x0080
        .equ PHY_CFG_RX,    0x00A0
        .equ STUFF_CFG_10B, 0x0090
        .equ STOP_BIT_MASK, 0x0200
        .equ PKT_TX_BASE,   16
        .equ PKT_RX_BASE,   32

start:
        ; Configure pin map, idle-high TX output, and DPLL
        LDI     R2, 0
        PKTLD   R0, [R2]+               ; R0 = PKT[0] (DPLL_CFG), R2 = 1
        CSRW    DPLL_CFG, R0

        LI      R0, PIN_MAP_VAL
        CSRW    PIN_MAP, R0

        LDI     R0, PIN_OUT_IDLE
        CSRW    PIN_OUT, R0

        ; --- TX Phase ---
        PKTLD   R1, [R2]+               ; R1 = PKT[1] (TX_COUNT), R2 = 2
        LDI     R0, 0
        CMP     R1, R0
        BZ      rx_phase

        LI      R0, PHY_CFG_TX
        CSRW    PHY_CFG, R0
        LI      R0, STUFF_CFG_10B
        CSRW    STUFF_CFG, R0
        CSRW    PHY_CTRL, #1            ; TX_EN = 1

        LDI     R2, PKT_TX_BASE
        LI      R3, STOP_BIT_MASK

tx_loop:
        PKTLD   R0, [R2]+               ; R0 = TX byte
        SHL     R0, 8
        SHR     R0, 7                   ; R0 = (b & 0xFF) << 1
        OR      R0, R3                  ; R0 = 0x0200 | ((b & 0xFF) << 1)
        PUSH    R0, BLOCK
        DJNZ    R1, tx_loop

tx_wait:
        BSTAT   TXB, tx_wait            ; Wait until !TX_BUSY
        CSRW    PHY_CTRL, #0            ; TX_EN = 0

        ; --- RX Phase ---
rx_phase:
        LDI     R2, 2
        PKTLD   R1, [R2]                ; R1 = PKT[2] (RX_COUNT)
        LDI     R0, 0
        CMP     R1, R0
        BZ      done

        LI      R0, PHY_CFG_RX
        CSRW    PHY_CFG, R0
        LI      R0, STUFF_CFG_10B
        CSRW    STUFF_CFG, R0

        LDI     R2, PKT_RX_BASE

rx_loop:
        WAITEV  P2, FALL                ; Wait for start-bit falling edge
        CSRW    PHY_CTRL, #2            ; RX_EN = 1 (reset PHY state per byte)
        POP     R0, BLOCK               ; Pop {stop, data[7:0], start}
        SHR     R0, 1                   ; Shift to {stop, data[7:0]}
        CSRW    PHY_CTRL, #0            ; RX_EN = 0
        PKTST   [R2]+, R0
        DJNZ    R1, rx_loop

done:
        HALT
