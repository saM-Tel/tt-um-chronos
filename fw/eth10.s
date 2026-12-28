; Chronos-16 10BASE-T Ethernet half-duplex firmware (fw/eth10.s)
; Target: tt_um_chronos at 60 MHz (half-bit = 3 cycles -> 10 Mbit/s)

.equ PKT_NLEN,      0
.equ PKT_STATUS,    4
.equ PKT_TX,        16
.equ PKT_RX,        32
.equ PKT_SCRATCH,   128

.equ PIN_MAP_VAL,   0x0010
.equ DPLL_VAL,      0x0030
.equ POLY_LO_VAL,   0x8320
.equ POLY_HI_VAL,   0xEDB8
.equ PHY_TX_VAL,    0x4883
.equ PHY_TX_NO_CRC, 0x4083
.equ STUFF_TX_VAL,  0x3F70
.equ PHY_RX_VAL,    0x50C3
.equ STUFF_RX_VAL,  0x7F70
.equ MATCH_VAL,     0xFFD5
.equ CTRL_TX_EN,    0x002D
.equ CTRL_RX_EN,    0x0036
.equ CTRL_RX_CLRE,  0x0022
.equ PIN_CLR_P0,    0x0110
.equ CRC_RES_LO,    0x20E3
.equ CRC_RES_HI,    0xDEBB

start:
    ; Configure pin map, DPLL, CRC-32 polynomial
    LI   R0, PIN_MAP_VAL
    CSRW PIN_MAP, R0
    LI   R0, DPLL_VAL
    CSRW DPLL_CFG, R0
    LI   R0, POLY_LO_VAL
    CSRW CRC_POLY_LO, R0
    LI   R0, POLY_HI_VAL
    CSRW CRC_POLY_HI, R0

    ; Configure PHY for TX (hardware Manchester, LSB-first, 8-bit words, 32-bit reflected CRC)
    LI   R0, PHY_TX_VAL
    CSRW PHY_CFG, R0
    LI   R0, STUFF_TX_VAL
    CSRW STUFF_CFG, R0

    ; Enable TX with PHY_RST, TX_FLUSH, CLR_ERR
    LI   R0, CTRL_TX_EN
    CSRW PHY_CTRL, R0

    ; Send 7 preamble bytes (0x55) back-to-back
    LI   R0, 0x55
    LI   R1, 7
tx_pre:
    WAITEV TXNF, HIGH
    CSRW TX_DATA, R0
    DJNZ R1, tx_pre

    ; Send 1 SFD byte (0xD5) seamlessly after preamble
    LI   R0, 0xD5
    WAITEV TXNF, HIGH
    CSRW TX_DATA, R0

    ; Preload NLEN and TX pointer while preamble shifts out
    LI   R2, PKT_NLEN
    PKTLD R1, [R2]
    LI   R2, PKT_TX
    LI   R3, 0xFFFF

    ; Wait until SFD (0xD5) pops into tx_shift (tx_count == 0) so we can keep TX gapless
tx_wait_sfd_pop:
    CSRR R0, TX_DATA
    BNZ  tx_wait_sfd_pop

    ; Suppress AUTO_CRC_TX during SFD and reset CRC_STATE to 0xFFFFFFFF
    LI   R0, PHY_TX_NO_CRC
    CSRW PHY_CFG, R0
    CSRW CRC_LO, R3
    CSRW CRC_HI, R3

    ; Load and push frame byte 0 immediately behind SFD (zero inter-byte gap)
    PKTLD R0, [R2]+
    CSRW TX_DATA, R0

    ; For NLEN == 1, frame[0] is also the last byte; step its 8 bits via CRCSTEP now
    SUBI R1, 1
    BZ   tx_crcstep_last

    ; For NLEN >= 2, re-enable AUTO_CRC_TX when frame[0] pops into tx_shift (before bit 0 completes)
    LI   R3, PHY_TX_VAL
tx_wait_f0_pop:
    CSRR R0, TX_DATA
    BNZ  tx_wait_f0_pop
    CSRW PHY_CFG, R3

    ; Stream middle frame bytes (frame[1 .. NLEN-2]) with hardware AUTO_CRC_TX
tx_body_check:
    SUBI R1, 1
    BZ   tx_push_last
    WAITEV TXNF, HIGH
    PKTLD R0, [R2]+
    CSRW TX_DATA, R0
    JMP  tx_body_check

    ; Push final frame byte frame[NLEN-1], then clear AUTO_CRC_TX when it pops into tx_shift
tx_push_last:
    WAITEV TXNF, HIGH
    PKTLD R0, [R2]+
    CSRW TX_DATA, R0
    LI   R3, PHY_TX_NO_CRC
tx_wait_last_pop:
    CSRR R1, TX_DATA
    BNZ  tx_wait_last_pop
    CSRW PHY_CFG, R3

    ; Step the final frame byte through hardware crc_engine while it shifts out (zero gap before FCS)
tx_crcstep_last:
    CRCSTEP R0
    SHR  R0, 1
    CRCSTEP R0
    SHR  R0, 1
    CRCSTEP R0
    SHR  R0, 1
    CRCSTEP R0
    SHR  R0, 1
    CRCSTEP R0
    SHR  R0, 1
    CRCSTEP R0
    SHR  R0, 1
    CRCSTEP R0
    SHR  R0, 1
    CRCSTEP R0

    ; Read CRC_STATE, invert with 0xFFFFFFFF, push 4 FCS bytes LSB-first
    LI   R3, 0xFFFF
    CSRR R0, CRC_LO
    XOR  R0, R3
    WAITEV TXNF, HIGH
    CSRW TX_DATA, R0
    SHR  R0, 8
    WAITEV TXNF, HIGH
    CSRW TX_DATA, R0

    CSRR R0, CRC_HI
    XOR  R0, R3
    WAITEV TXNF, HIGH
    CSRW TX_DATA, R0
    SHR  R0, 8
    WAITEV TXNF, HIGH
    CSRW TX_DATA, R0

tx_wait_fcs:
    BSTAT TXB, tx_wait_fcs

    ; Disable TX
    CSRW PHY_CTRL, #0

    ; Configure PHY for RX
    LI   R0, PHY_RX_VAL
    CSRW PHY_CFG, R0
    LI   R0, STUFF_RX_VAL
    CSRW STUFF_CFG, R0
    LI   R0, MATCH_VAL
    CSRW MATCH_CFG, R0

    ; Reset CRC-32 state to 0xFFFFFFFF
    LI   R0, 0xFFFF
    CSRW CRC_LO, R0
    CSRW CRC_HI, R0

    ; Enable RX with PHY_RST, RX_FLUSH, CLR_ERR
    LI   R0, CTRL_RX_EN
    CSRW PHY_CTRL, R0

    ; Clear sticky edge flags on P0 and wait for first line edge (shared ~4096-cycle timeout)
    LI   R3, PIN_CLR_P0
    CSRW PIN_STAT, R3
    LI   R1, 1024
rx_wait_edge:
    CSRR R0, PIN_STAT
    AND  R0, R3
    BNZ  rx_edge_seen
    DJNZ R1, rx_wait_edge
    LI   R0, 2
    JMP  write_status

rx_edge_seen:
    ; Clear CODE_ERR/STUFF_ERR latched during pre-preamble idle without resetting CDR or match_win
    LI   R0, CTRL_RX_CLRE
    CSRW PHY_CTRL, R0

    ; Wait for SYNC_HIT within remaining timeout budget
rx_wait_sync:
    BSTAT SYNC, rx_got_sync
    DJNZ R1, rx_wait_sync

    ; Timeout -> status 2 (leave PKT[32..] unwritten)
    LI   R0, 2
    JMP  write_status

rx_got_sync:
    ; Load NLEN from PKT[0], buffer RX bytes in PKT[128..] so PKT[32..32+NLEN] stays untouched on error
    LI   R2, PKT_NLEN
    PKTLD R1, [R2]
    LI   R2, PKT_SCRATCH
rx_body:
    BRX  rx_have_byte
    BSTAT CERR, rx_err_sync
    BSTAT SERR, rx_err_sync
    JMP  rx_body
rx_have_byte:
    CSRR R0, RX_DATA
    PKTST [R2]+, R0
    DJNZ R1, rx_body

    ; Pop and discard first 3 FCS bytes (check BRX before CERR/SERR)
    LI   R1, 3
rx_fcs:
    BRX  rx_have_fcs
    BSTAT CERR, rx_err_sync
    BSTAT SERR, rx_err_sync
    JMP  rx_fcs
rx_have_fcs:
    CSRR R0, RX_DATA
    DJNZ R1, rx_fcs

    ; Wait for 4th FCS byte with WAITEV RXEOF, HIGH (zero polling jitter)
    ; and immediately disable RX_EN before trailing idle steps crc_engine
    WAITEV RXEOF, HIGH
    CSRW PHY_CTRL, #0
    BRX  rx_fcs_last
    JMP  rx_err_sync
rx_fcs_last:
    CSRR R0, RX_DATA

    ; Check IEEE 802.3 CRC-32 residue == 0xDEBB20E3 (contracts/crc_engine.md Promise 6)
    CSRR R0, CRC_LO
    LI   R3, CRC_RES_LO
    CMP  R0, R3
    BNZ  rx_crc_bad
    CSRR R0, CRC_HI
    LI   R3, CRC_RES_HI
    CMP  R0, R3
    BNZ  rx_crc_bad

    ; CRC OK: copy PKT[128..128+NLEN-1] -> PKT[32..32+NLEN-1]
    LI   R2, PKT_NLEN
    PKTLD R1, [R2]
    LI   R2, PKT_SCRATCH
    LI   R3, PKT_RX
rx_copy:
    PKTLD R0, [R2]+
    PKTST [R3]+, R0
    DJNZ R1, rx_copy

    LI   R0, 0
    JMP  write_status

rx_crc_bad:
    LI   R0, 1
    JMP  write_status

rx_err_sync:
    LI   R0, 3

write_status:
    CSRW PHY_CTRL, #0
    LI   R2, PKT_STATUS
    PKTST [R2], R0
    IRQ
    HALT
