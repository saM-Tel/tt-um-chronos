; fw/ps2.s -- Chronos-16 PS/2 keyboard host receiver, Lane 0
; P0 (uio[0]) = CLK, P1 (uio[1]) = DATA. Receive-only: PIN_OUT is
; never driven, so uio_oe[0:1] stay 0.
; R2 = frame_index (== GOT), R3 = byte accumulator, R0/R1 = scratch.

        ; --- startup: PIN_MAP = 0x0010 (P0->uio[0], P1->uio[1]) ---
        LI    R0, 0x0010
        CSRW  PIN_MAP, R0
        CSRW  PIN_OUT, #0
        LDI   R2, 0

frame_loop:
        LDI   R0, 0
        PKTLD R1, [R0]        ; R1 = PKT[0] COUNT
        CMP   R2, R1
        BC    done_handler   ; frame_index >= COUNT: all frames done

        ; --- start bit (must be 0) ---
        CALL  wait_bit
        ANDI  R0, 1
        BZ    start_ok
        JMP   framing_handler
start_ok:

        ; --- 8 data bits, LSB first ---
        ; R3 = (R3 >> 1) | (bit << 7) each step, so after 8 steps
        ; bit i lands at position i. CRC_LO counts bits left,
        ; CRC_HI counts 1-bits (popcount) for the parity check.
        LDI   R3, 0
        LDI   R0, 8
        CSRW  CRC_LO, R0
        LDI   R0, 0
        CSRW  CRC_HI, R0
data_loop:
        CALL  wait_bit
        ANDI  R0, 1
        BNZ   data_one
        SHR   R3, 1
        JMP   data_dec
data_one:
        SHR   R3, 1
        LI    R1, 128
        OR    R3, R1
        CSRR  R1, CRC_HI
        ADDI  R1, 1
        CSRW  CRC_HI, R1
data_dec:
        CSRR  R1, CRC_LO
        SUBI  R1, 1
        CSRW  CRC_LO, R1
        BNZ   data_loop

        ; --- parity bit: stash in R3 bit 8 ---
        CALL  wait_bit
        ANDI  R0, 1
        BZ    parity_done
        LI    R1, 256
        OR    R3, R1
parity_done:

        ; --- stop bit (must be 1) ---
        CALL  wait_bit
        ANDI  R0, 1
        BNZ   stop_ok
        JMP   framing_handler
stop_ok:

        ; --- odd-parity check: (popcount & 1) != parity bit ---
        CSRR  R0, CRC_HI
        ANDI  R0, 1
        MOV   R1, R3
        SHR   R1, 8
        CMP   R0, R1
        BZ    parity_handler ; equal => parity error
        ; valid: mask off the stashed parity bit before storing
        LI    R1, 255
        AND   R3, R1
        LI    R0, 16
        ADD   R0, R2
        PKTST [R0], R3
        ADDI  R2, 1
        JMP   frame_loop

done_handler:                    ; STATUS=0, ERROR_FRAME=0, GOT=R2
        LI    R0, 32
        LDI   R1, 0
        PKTST [R0], R1
        LI    R0, 33
        LDI   R1, 0
        PKTST [R0], R1
        LI    R0, 34
        PKTST [R0], R2
        IRQ
        HALT

parity_handler:                  ; STATUS=1, ERROR_FRAME=R2, GOT=R2
        LI    R0, 32
        LDI   R1, 1
        PKTST [R0], R1
        LI    R0, 33
        PKTST [R0], R2
        LI    R0, 34
        PKTST [R0], R2
        IRQ
        HALT

framing_handler:                 ; STATUS=2, ERROR_FRAME=R2, GOT=R2
        LI    R0, 32
        LDI   R1, 2
        PKTST [R0], R1
        LI    R0, 33
        PKTST [R0], R2
        LI    R0, 34
        PKTST [R0], R2
        IRQ
        HALT

timeout_handler:                 ; STATUS=3, ERROR_FRAME=0, GOT=R2
        LI    R0, 32
        LDI   R1, 3
        PKTST [R0], R1
        LI    R0, 33
        LDI   R1, 0
        PKTST [R0], R1
        LI    R0, 34
        PKTST [R0], R2
        IRQ
        HALT

; --- wait for a falling edge on P0, sample P1 into R0 (0/1) ---
; Timeout budget: 20 chunks of 29990 cycles (< 600000 total).
; Uses R0, R1 only; preserves R2, R3. Jumps to timeout_handler
; when the budget is exhausted.
wait_bit:
        LI    R1, 20
wait_bit_loop:
        LI    R0, 29990
        SYNCDL
        ADDDL R0
        WAITEV P0, FALL, 0, TO
        BNZ   wait_bit_sample    ; event: Z=0
        SUBI  R1, 1
        BZ    timeout_handler
        JMP   wait_bit_loop
wait_bit_sample:
        PINRD R0, 2
        SHR   R0, 1
        RET
