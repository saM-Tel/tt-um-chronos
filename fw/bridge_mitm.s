; fw/bridge_mitm.s - Chronos-16 four-lane UART bridge + dual timestamped pin sniffers
;
; Lane 0  (PC   0): RX 8N1 frames on uio[0], store data bytes to PKT[16+i],
;                   forward each 10-bit {stop,data,start} frame to lane 1's
;                   TX_FIFO with blocking SEND, then TRIG 1 and HALT.
; Lane 1  (PC 128): TX 8N1 on uio[1] (idle high), transmits the forwarded
;                   frames, waits for the lane-0 trigger and TX idle, HALT.
; Lane 2  (PC 256): S rising edges on uio[2]; on each wake stores the
;                   hardware wake STAMP and the masked P0 level to
;                   PKT[32+2i] / PKT[33+2i], then HALT.
; Lane 3  (PC 384): S rising edges on uio[3]; logs to PKT[64+2i] / PKT[65+2i].
;
; PKT[0] = N (1..8 UART bytes), PKT[1] = S (1..4 sniff events per sniffer),
; PKT[2] = DPLL_CFG (0x1047 for 115200 baud, 0x01E0 for 1 Mbaud).

        .equ PHY_CFG_RX,    0x40A0   ; NRZ, edge-reset CDR, LSB-first, RX on P0
        .equ PHY_CFG_TX,    0x0080   ; NRZ, push-pull, LSB-first
        .equ STUFF_CFG_10B, 0x0090   ; WORD_BITS=9 -> 10-bit frames, stuffing off
        .equ PIN_OUT_IDLE,  0x0011   ; P0 val=1, oe=1 (idle high, driven)
        .equ PIN_MAP_L1,    0x0001   ; P0 = uio[1]
        .equ PIN_MAP_L2,    0x0002   ; P0 = uio[2]
        .equ PIN_MAP_L3,    0x0003   ; P0 = uio[3]

; ------------------------------------------------------------------
; Lane 0: UART receive and forward to lane 1
; ------------------------------------------------------------------
        .org 0
lane0:
        LDI     R2, 2
        PKTLD   R0, [R2]            ; R0 = PKT[2] = DPLL_CFG
        CSRW    DPLL_CFG, R0
        LI      R0, PHY_CFG_RX
        CSRW    PHY_CFG, R0
        LDI     R0, STUFF_CFG_10B
        CSRW    STUFF_CFG, R0
        CSRW    PIN_MAP, #0         ; P0 = uio[0]
        LDI     R2, 0
        PKTLD   R3, [R2]            ; R3 = PKT[0] = N (byte counter)
        LDI     R2, 16              ; R2 -> PKT[16] (receive buffer)
rx_loop:
        WAITEV  P0, FALL            ; start-bit falling edge
        CSRW    PHY_CTRL, #2        ; RX_EN = 1 (clean CDR start per byte)
        POP     R0, BLOCK           ; R0 = {stop, data[7:0], start}
        CSRW    PHY_CTRL, #0        ; RX_EN = 0
        MOV     R1, R0              ; keep the frame for forwarding
        SHL     R0, 7               ; data field -> bits [15:8]
        SHR     R0, 8               ; R0 = data byte (stop/start shifted out)
        PKTST   [R2]+, R0           ; PKT[16+i] = data byte
        SEND    1, R1, BLOCK        ; forward frame to lane 1 TX_FIFO
        DJNZ    R3, rx_loop
        TRIG    1                   ; all frames sent -> release lane 1
        HALT                        ; RX already disabled after last POP

; ------------------------------------------------------------------
; Lane 1: UART transmit of the forwarded frames
; ------------------------------------------------------------------
        .org 128
lane1:
        LDI     R2, 2
        PKTLD   R0, [R2]            ; R0 = PKT[2] = DPLL_CFG
        CSRW    DPLL_CFG, R0
        LI      R0, PIN_MAP_L1
        CSRW    PIN_MAP, R0         ; P0 = uio[1]
        LI      R0, PIN_OUT_IDLE
        CSRW    PIN_OUT, R0         ; idle high, driven
        LI      R0, PHY_CFG_TX
        CSRW    PHY_CFG, R0
        LDI     R0, STUFF_CFG_10B
        CSRW    STUFF_CFG, R0
        CSRW    PHY_CTRL, #1        ; TX_EN = 1 (PHY drains TX_FIFO)
wait_trig:
        WAITEV  TRIG, HIGH          ; wait for lane 0 trigger (sticky flag)
wait_idle:
        BSTAT   TXB, wait_idle      ; wait until TX_BUSY = 0
        CSRW    PHY_CTRL, #0        ; TX_EN = 0; pin stays idle high via PIN_OUT
        HALT

; ------------------------------------------------------------------
; Lane 2: sniff rising edges on uio[2]
; ------------------------------------------------------------------
        .org 256
lane2:
        LI      R0, PIN_MAP_L2
        CSRW    PIN_MAP, R0         ; P0 = uio[2]
        LDI     R2, 1
        PKTLD   R1, [R2]            ; R1 = PKT[1] = S (event counter)
        LDI     R2, 32              ; R2 -> PKT[32] (timestamp log)
sniff2_loop:
        WAITEV  P0, RISE            ; rising edge; STAMP <= TIME on wake
        PINRD   R3, 1               ; R3 = masked P0 level
        GETSTAMP                    ; R0 = wake timestamp
        PKTST   [R2]+, R0           ; PKT[32+2i] = timestamp
        PKTST   [R2]+, R3           ; PKT[33+2i] = P0 level
        DJNZ    R1, sniff2_loop
        HALT

; ------------------------------------------------------------------
; Lane 3: sniff rising edges on uio[3]
; ------------------------------------------------------------------
        .org 384
lane3:
        LI      R0, PIN_MAP_L3
        CSRW    PIN_MAP, R0         ; P0 = uio[3]
        LDI     R2, 1
        PKTLD   R1, [R2]            ; R1 = PKT[1] = S (event counter)
        LDI     R2, 64              ; R2 -> PKT[64] (timestamp log)
sniff3_loop:
        WAITEV  P0, RISE            ; rising edge; STAMP <= TIME on wake
        PINRD   R3, 1               ; R3 = masked P0 level
        GETSTAMP                    ; R0 = wake timestamp
        PKTST   [R2]+, R0           ; PKT[64+2i] = timestamp
        PKTST   [R2]+, R3           ; PKT[65+2i] = P0 level
        DJNZ    R1, sniff3_loop
        HALT
