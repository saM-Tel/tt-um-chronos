; Chronos-16 SPI Controller firmware (Mode 0, 1, 2, 3)
; Full-duplex via lane_phy clocked push-pull mode

.equ PKT_MODE,      0
.equ PKT_DPLL,      1
.equ PKT_NBYTES,    2
.equ PKT_TX_BASE,   16
.equ PKT_RX_BASE,   32

.equ PHY_RST_FLUSH, 0x001C   ; PHY_RST | TX_FLUSH | RX_FLUSH
.equ PHY_CFG_BASE,  0x0418   ; DUPLEX=1, PIN_DRIVE=3, LINE_MODE=0, LSB_FIRST=0
.equ STUFF_8BIT,    0x0070   ; WORD_BITS=7 (8-bit MSB-first)
.equ PIN_MAP_SPI,   0x3210   ; P0=MOSI, P1=SCK, P2=MISO, P3=CS_N

start:
    ; Configure pin map, DPLL, and 8-bit MSB-first word framing
    LI   R0, PIN_MAP_SPI
    CSRW PIN_MAP, R0

    LDI  R0, PKT_DPLL
    PKTLD R1, [R0]
    CSRW DPLL_CFG, R1

    LDI  R0, STUFF_8BIT
    CSRW STUFF_CFG, R0

    ; Read SPI_MODE (0..3) and construct PHY_CFG
    ; PHY_CFG = 0x0418 | ((mode & 2) << 7) | ((mode & 1) << 9)
    LDI  R0, PKT_MODE
    PKTLD R1, [R0]

    MOV  R2, R1
    ANDI R2, 2
    SHL  R2, 7

    MOV  R3, R1
    ANDI R3, 1
    SHL  R3, 9

    LI   R0, PHY_CFG_BASE
    OR   R0, R2
    OR   R0, R3
    CSRW PHY_CFG, R0

    ; Assert CS_N=1 first, then SCK=CPOL, then enable output drivers (P3, P1, P0)
    PIN  0x8, 0x8
    MOV  R2, R1
    ANDI R2, 2
    BZ   sck_idle_0
    PIN  0x2, 0x2
    JMP  oe_init
sck_idle_0:
    PIN  0x2, 0x0
oe_init:
    PINOE 0xF, 0xB

    ; Read NBYTES; if 0, halt cleanly
    LDI  R0, PKT_NBYTES
    PKTLD R3, [R0]
    OR   R3, R3
    BZ   done_halt

    ; Assert CS_N low
    PIN  0x8, 0x0

    ; Reset PHY and flush TX/RX FIFOs
    LDI  R0, PHY_RST_FLUSH
    CSRW PHY_CTRL, R0

    ; Initialize TX/RX pointers and preload TX byte(s) before enabling PHY
    LDI  R0, PKT_TX_BASE
    LDI  R1, PKT_RX_BASE
    PKTLD R2, [R0]+
    CSRW TX_DATA, R2

    ; Preload a second TX byte if NBYTES > 1 so TX_FIFO doesn't run dry between bytes
    MOV  R2, R3
    SUBI R2, 1
    BZ   enable_phy
    PKTLD R2, [R0]+
    CSRW TX_DATA, R2

enable_phy:
    ; Enable TX_EN | RX_EN
    CSRW PHY_CTRL, #3

xfer_loop:
wait_rx:
    CSRR R2, PHY_CTRL
    SHR  R2, 5
    ANDI R2, 1
    BNZ  wait_rx

    CSRR R2, RX_DATA
    PKTST [R1]+, R2

    DJNZ R3, next_tx
    JMP  wait_tx_done
next_tx:
    ; Push next TX byte if we haven't already pushed all NBYTES
    MOV  R2, R3
    SUBI R2, 1
    BZ   xfer_loop
    PKTLD R2, [R0]+
    CSRW TX_DATA, R2
    JMP  xfer_loop

wait_tx_done:
    CSRR R2, PHY_CTRL
    ANDI R2, 4
    BNZ  wait_tx_done

    ; Disable PHY
    CSRW PHY_CTRL, #0

    ; Return SCK to CPOL and deassert CS_N high
    LDI  R0, PKT_MODE
    PKTLD R1, [R0]
    ANDI R1, 2
    BZ   sck_end_0
    PIN  0x2, 0x2
    JMP  cs_end
sck_end_0:
    PIN  0x2, 0x0
cs_end:
    PIN  0x8, 0x8

done_halt:
    HALT
