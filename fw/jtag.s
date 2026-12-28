; fw/jtag.s -- Chronos-16 JTAG TAP controller
; P0=TCK, P1=TMS, P2=TDI, P3=TDO (input only)
; Timing: every TCK edge is issued by WAITDL, and the very next
; instruction after each edge is ADDDL #30, which chains the next
; deadline to the previous edge's deadline (DL, not TIME).  Work
; (sampling, TDI/TMS setup, PKT accesses) is done between ADDDL
; and WAITDL, so every half-period is exactly 30 cycles regardless
; of how many instructions the work takes, as long as it finishes
; before the deadline.  LATE therefore stays 0.

        LI R0, 0x3210
        CSRW PIN_MAP, R0
        PIN 7, 0
        SYNCDL
        ADDDL #30

        ; Test-Reset: 5 TMS-high cycles
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 1
        CALL tck_cycle
        ; One TMS-low cycle -> Run-Test/Idle
        LDI R0, 0
        CALL tck_cycle

        ; ---- IR = 0x01 (IDCODE) ----
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle
        LDI R0, 1
        LDI R1, 4
        CALL shift_ir
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle

        ; ---- Capture IDCODE DR (32 bits) ----
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle
        CALL shift_idcode
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle

        ; ---- IR = 0xFF (BYPASS) ----
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle
        LDI R0, 255
        LDI R1, 8
        CALL shift_ir
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle

        ; ---- BYPASS DR: preload lo word and bit count before
        ;      the navigation cycles, so shift_bypass entry is short.
        LDI R1, 0
        PKTLD R0, [R1]
        CSRW CRC_LO, R0
        LDI R1, 2
        PKTLD R3, [R1]
        CSRW CRC_HI, R3
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle
        CALL shift_bypass
        LDI R0, 1
        CALL tck_cycle
        LDI R0, 0
        CALL tck_cycle

        ; ---- STATUS from captured IDCODE ----
        LDI R1, 17
        PKTLD R0, [R1]
        LDI R1, 18
        PKTLD R2, [R1]
        ADDI R0, 0
        BZ st_lo_zero
        LI R3, 0xFFFF
        CMP R0, R3
        BNZ st_zero
        CMP R2, R3
        BNZ st_zero
        JMP st_one
st_lo_zero:
        ADDI R2, 0
        BZ st_one
st_zero:
        LDI R0, 0
        JMP st_store
st_one:
        LDI R0, 1
st_store:
        LDI R1, 16
        PKTST [R1], R0
        IRQ
        HALT

; tck_cycle: one full TCK period, TDI=0, TMS in R0.
; DL is already scheduled for the rising edge on entry.
tck_cycle:
        MOV R1, R0
        SHL R1, 1
        ADDI8 R1, 112
        CSRW PIN_OUT, R1
        WAITDL
        ADDI R1, 1
        CSRW PIN_OUT, R1
        ADDDL #30
        WAITDL
        SUBI R1, 1
        CSRW PIN_OUT, R1
        ADDDL #30
        RET

; shift_ir: shift R1 bits from R0 (LSB first) on TDI, TMS=0 except
; last bit TMS=1.  Capture discarded.  DL scheduled for first rise.
shift_ir:
ir_loop:
        SUBI R1, 1
        MOV R3, R0
        ANDI R3, 1
        SHL R3, 2
        ADDI8 R3, 112
        ADDI R1, 0
        BNZ ir_not_last
        ORI R3, 2
ir_not_last:
        CSRW PIN_OUT, R3
        SHR R0, 1
        NOP
        NOP
        NOP
        NOP
        WAITDL
        ADDI R3, 1
        CSRW PIN_OUT, R3
        ADDDL #30
        WAITDL
        SUBI R3, 1
        CSRW PIN_OUT, R3
        ADDDL #30
        ADDI R1, 0
        BNZ ir_loop
        RET

; shift_idcode: capture 32 bits from TDO (TDI=0), first 16 to
; PKT[17] (stored during the high phase of the 16th bit), last 16
; to PKT[18].  TMS=1 on last bit only.
shift_idcode:
        LDI R1, 32
        LDI R2, 0
        LDI R0, 0
id_loop:
        PINRD R3, 8
        SHR R3, 3
        SHL R2, 1
        OR R2, R3
        SUBI R1, 1
        MOV R3, R0
        ANDI R3, 1
        SHL R3, 2
        ADDI8 R3, 112
        ADDI R1, 0
        BNZ id_not_last
        ORI R3, 2
id_not_last:
        CSRW PIN_OUT, R3
        SHR R0, 1
        NOP
        NOP
        NOP
        NOP
        WAITDL
        ADDI R3, 1
        CSRW PIN_OUT, R3
        ADDDL #30
        LDI R3, 16
        CMP R1, R3
        BNZ id_no_store
        BITREV R3, R2
        MOV R2, R3
        LDI R3, 17
        PKTST [R3], R2
        LDI R2, 0
id_no_store:
        LDI R3, 112
        ADDI R1, 0
        BNZ id_fall_no
        ORI R3, 2
id_fall_no:
        WAITDL
        CSRW PIN_OUT, R3
        ADDDL #30
        ADDI R1, 0
        BNZ id_loop
        BITREV R3, R2
        MOV R2, R3
        LDI R3, 18
        PKTST [R3], R2
        RET

; shift_bypass: shift CRC_LO (PKT[0]) then PKT[1] (hi), LSB first,
; for CRC_HI (PKT[2]) bits total.  Capture first 16 bits to
; PKT[19] (stored during high phase when first chunk completes),
; remaining bits to PKT[20].  TMS=1 on last bit only.
shift_bypass:
        CSRR R0, CRC_LO
        CSRR R1, CRC_HI
        LDI R2, 0
bp_loop:
        PINRD R3, 8
        SHR R3, 3
        SHL R2, 1
        OR R2, R3
        SUBI R1, 1
        MOV R3, R0
        ANDI R3, 1
        SHL R3, 2
        ADDI8 R3, 112
        ADDI R1, 0
        BNZ bp_not_last
        ORI R3, 2
bp_not_last:
        CSRW PIN_OUT, R3
        SHR R0, 1
        NOP
        NOP
        NOP
        NOP
        WAITDL
        ADDI R3, 1
        CSRW PIN_OUT, R3
        SUBI R3, 1
        CSRW CRC_LO, R3
        ADDDL #30
        ADDI R1, 0
        BZ bp_last_high
        CSRR R3, CRC_HI
        SUBI R3, 15
        SUBI R3, 1
        CMP R1, R3
        BNZ bp_fall_setup
        BITREV R3, R2
        MOV R2, R3
        LDI R3, 19
        PKTST [R3], R2
        LDI R2, 0
        LDI R3, 1
        PKTLD R0, [R3]
        CSRR R3, CRC_HI
        SUBI R3, 15
        SUBI R3, 1
        MOV R1, R3
        JMP bp_fall_setup
bp_last_high:
        CSRR R3, CRC_HI
        LDI R0, 16
        CMP R3, R0
        BNC bp_last_le
        BZ bp_last_le
        SUBI R3, 15
        SUBI R3, 1
        JMP bp_last_shift
bp_last_le:
bp_last_shift:
        LDI R1, 16
        SUB R1, R3
        BITREV R0, R2
        MOV R2, R0
        SHR R2, R1
        CSRR R3, CRC_HI
        LDI R0, 16
        CMP R3, R0
        BZ bp_last_one
        BNC bp_last_one
        LDI R0, 20
        PKTST [R0], R2
        JMP bp_fall_setup
bp_last_one:
        LDI R0, 19
        PKTST [R0], R2
        LDI R0, 0
        LDI R1, 20
        PKTST [R1], R0
bp_fall_setup:
        CSRR R3, CRC_LO
        WAITDL
        CSRW PIN_OUT, R3
        ADDDL #30
        ANDI R3, 2
        BZ bp_loop
        RET
