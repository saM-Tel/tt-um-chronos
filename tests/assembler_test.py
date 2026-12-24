import random
import sys

try:
    from assembler import AsmError, CSR_NAMES, assemble, disassemble_word, disassemble, to_hex
except Exception as e:
    print(f"FAIL import: {e}")
    sys.exit(1)


def check(name, fn):
    try:
        fn()
        print(f"PASS {name}")
    except Exception as e:
        print(f"FAIL {name}: {e}")


def assert_eq(got, exp, msg=""):
    if got != exp:
        raise AssertionError(f"{msg} got={got!r} exp={exp!r}")


def assert_raises(exc_type, fn, msg=""):
    try:
        fn()
    except exc_type:
        return
    except Exception as e:
        raise AssertionError(f"{msg} expected {exc_type.__name__}, got {type(e).__name__}: {e}")
    raise AssertionError(f"{msg} expected {exc_type.__name__}, but nothing was raised")


def test_api_and_csr_names():
    expected_csrs = {
        "PIN_MAP": 0,
        "PIN_OUT": 1,
        "PIN_STAT": 2,
        "DPLL_CFG": 3,
        "PHY_CFG": 4,
        "STUFF_CFG": 5,
        "PHY_CTRL": 6,
        "PHY_CTRL_STAT": 6,
        "MATCH_CFG": 7,
        "CRC_POLY_LO": 8,
        "CRC_POLY_HI": 9,
        "CRC_LO": 10,
        "CRC_HI": 11,
        "TX_DATA": 12,
        "RX_DATA": 13,
        "DL_REG": 14,
        "STAMP_REG": 15,
    }
    for k, v in expected_csrs.items():
        if k not in CSR_NAMES:
            raise AssertionError(f"CSR_NAMES missing {k}")
        assert_eq(CSR_NAMES[k], v, f"CSR_NAMES[{k}]")
    assert issubclass(AsmError, ValueError), "AsmError must subclass ValueError"


def test_promise1_syntax_comments_labels_equ_org_word():
    src = """
    ; semicolon comment
    # hash comment
    .equ A, 10
    .equ B, 0x10
    .equ C, 0b1010
    .equ D, (A + B) - C
    .equ E, (0x0F << 4) | 0x05
    .equ F, (0xFF & 0x0F) ^ 0x03
    .equ G, (~0) & 0xFF
    .equ H, (0x80 >> 3)

    start:
        nop
    inline_lbl: NOP ; trailing comment
        .word D
        .word E
        .word F
        .word G
        .word H
        .org 10
        .word 0x1234
        halt
    """
    words = assemble(src)
    assert_eq(len(words), 12, "length after .org 10 and .word + halt")
    assert_eq(words[0], 0xB800, "nop")
    assert_eq(words[1], 0xB800, "inline_lbl NOP")
    assert_eq(words[2], (10 + 16) - 10, "D")
    assert_eq(words[3], (0x0F << 4) | 0x05, "E")
    assert_eq(words[4], (0xFF & 0x0F) ^ 0x03, "F")
    assert_eq(words[5], (~0) & 0xFF, "G")
    assert_eq(words[6], 0x80 >> 3, "H")
    assert_eq(words[7:10], [0xB800, 0xB800, 0xB800], ".org NOP padding")
    assert_eq(words[10], 0x1234, ".word 0x1234")
    assert_eq(words[11], 0xB400, "halt")

    # Empty source
    assert_eq(assemble(""), [], "empty source")
    assert_eq(assemble("   \n; comment\n# another\n"), [], "comments only")

    # Case insensitivity
    w_lower = assemble("mov r0, r1\nadd r2, r3\ncsrw pin_out, r0\n")
    w_upper = assemble("MOV R0, R1\nADD R2, R3\nCSRW PIN_OUT, R0\n")
    assert_eq(w_lower, w_upper, "case insensitivity")

    # .org backward error
    assert_raises(AsmError, lambda: assemble("nop\nnop\n.org 1\n"), ".org backward")
    # .org > 512 error
    assert_raises(AsmError, lambda: assemble(".org 513\n"), ".org > 512")


def test_promise2_alu_0x0():
    # MOV/ADD/SUB/AND/OR/XOR/NOT/CMP Rd, Rs (fn=0..7, imm4=0)
    ops = ["MOV", "ADD", "SUB", "AND", "OR", "XOR", "NOT", "CMP"]
    for fn, op in enumerate(ops):
        for rd in range(4):
            for rs in range(4):
                exp = (0x0 << 12) | (rd << 10) | (rs << 8) | (fn << 4) | 0
                got = assemble(f"{op} R{rd}, R{rs}")
                assert_eq(got, [exp], f"{op} R{rd}, R{rs}")

    # SHL/SHR Rd, imm4 (fn=8/9, rs=0, imm4=1..15) and SHL/SHR Rd, Rs (imm4=0)
    for fn, op in [(8, "SHL"), (9, "SHR")]:
        for rd in range(4):
            for imm in range(1, 16):
                exp = (rd << 10) | (fn << 4) | imm
                got = assemble(f"{op} R{rd}, {imm}")
                assert_eq(got, [exp], f"{op} R{rd}, {imm}")
            for rs in range(4):
                exp = (rd << 10) | (rs << 8) | (fn << 4)
                got = assemble(f"{op} R{rd}, R{rs}")
                assert_eq(got, [exp], f"{op} R{rd}, R{rs}")

    # ADDI/SUBI/ANDI/ORI Rd, imm4 (fn=A..D, rs=0)
    for fn, op in [(0xA, "ADDI"), (0xB, "SUBI"), (0xC, "ANDI"), (0xD, "ORI")]:
        for rd in range(4):
            for imm in [0, 1, 7, 15]:
                exp = (rd << 10) | (fn << 4) | imm
                got = assemble(f"{op} R{rd}, {imm}")
                assert_eq(got, [exp], f"{op} R{rd}, {imm}")

    # CRCSTEP Rs (fn=E, rd=0, imm4=0)
    for rs in range(4):
        exp = (rs << 8) | (0xE << 4)
        assert_eq(assemble(f"CRCSTEP R{rs}"), [exp], f"CRCSTEP R{rs}")

    # BSWAP Rd, Rs (fn=F, imm4=0), BITREV Rd, Rs (fn=F, imm4=1)
    for rd in range(4):
        for rs in range(4):
            assert_eq(assemble(f"BSWAP R{rd}, R{rs}"), [(rd << 10) | (rs << 8) | 0xF0], f"BSWAP R{rd}, R{rs}")
            assert_eq(assemble(f"BITREV R{rd}, R{rs}"), [(rd << 10) | (rs << 8) | 0xF1], f"BITREV R{rd}, R{rs}")


def test_promise2_ldi_0x1():
    for hi, op in [(0, "LDI"), (1, "LDIH"), (2, "LDIN"), (3, "ADDI8")]:
        for rd in range(4):
            for imm in [0, 1, 0x7F, 0xFF]:
                exp = (0x1 << 12) | (rd << 10) | (hi << 8) | imm
                assert_eq(assemble(f"{op} R{rd}, {imm}"), [exp], f"{op} R{rd}, {imm}")

    # LI pseudo-op
    assert_eq(assemble("LI R1, 0x0042"), [0x1442], "LI 1-word low")
    assert_eq(assemble("LI R1, 0xFF42"), [0x1642], "LI 1-word LDIN")
    assert_eq(assemble("LI R1, 0x1234"), [0x1434, 0x1512], "LI 2-word")


def test_promise2_time_dl_0x2():
    for rd in range(4):
        assert_eq(assemble(f"TIME R{rd}"), [0x2000 | (rd << 10)], f"TIME R{rd}")
        assert_eq(assemble(f"SETDL R{rd}"), [0x2100 | (rd << 10)], f"SETDL R{rd}")
        assert_eq(assemble(f"ADDDL R{rd}"), [0x2200 | (rd << 10)], f"ADDDL R{rd}")
    assert_eq(assemble("SETDL #1"), [0x2101], "SETDL #1")
    assert_eq(assemble("SETDL #255"), [0x21FF], "SETDL #255")
    assert_eq(assemble("ADDDL #1"), [0x2201], "ADDDL #1")
    assert_eq(assemble("ADDDL #255"), [0x22FF], "ADDDL #255")
    assert_eq(assemble("WAITDL"), [0x2300], "WAITDL")
    assert_eq(assemble("SYNCDL"), [0x2700], "SYNCDL")
    assert_eq(assemble("SUBDL"), [0x2B00], "SUBDL")
    assert_eq(assemble("GETSTAMP"), [0x2F00], "GETSTAMP")


def test_promise2_pin_0x3():
    assert_eq(assemble("PIN 0xF, 0xA"), [0x30FA], "PIN")
    assert_eq(assemble("PIN.AT 0xF, 0xA"), [0x38FA], "PIN.AT")
    assert_eq(assemble("PINOD 0x3, 0x1"), [0x3431], "PINOD")
    assert_eq(assemble("PINOD.AT 0x3, 0x1"), [0x3C31], "PINOD.AT")
    assert_eq(assemble("PINOE 0x5, 0x2"), [0x3152], "PINOE")
    assert_eq(assemble("PINOE.AT 0x5, 0x2"), [0x3952], "PINOE.AT")
    assert_eq(assemble("PINBIT R2"), [0x3202], "PINBIT")
    assert_eq(assemble("PINBIT.AT R2"), [0x3A02], "PINBIT.AT")
    assert_eq(assemble("PINBIT.SHR R2"), [0x3212], "PINBIT.SHR")
    assert_eq(assemble("PINBIT.AT.SHR R2"), [0x3A12], "PINBIT.AT.SHR")
    assert_eq(assemble("PINBITOD R2"), [0x3602], "PINBITOD")
    assert_eq(assemble("PINBITOD.AT R2"), [0x3E02], "PINBITOD.AT")
    assert_eq(assemble("PINBITOD.SHR R2"), [0x3612], "PINBITOD.SHR")
    assert_eq(assemble("PINBITOD.AT.SHR R2"), [0x3E12], "PINBITOD.AT.SHR")
    assert_eq(assemble("PINRD R1, 0x7"), [0x3371], "PINRD")
    assert_eq(assemble("PINRD.AT R1, 0x7"), [0x3B71], "PINRD.AT")


def test_promise2_waite_csr_pkt_stream_ctrl_0x4_to_0xC():
    # WAITEV
    assert_eq(assemble("WAITEV P0, LOW"), [0x4000], "WAITEV P0, LOW")
    assert_eq(assemble("WAITEV RX, RISE, 5, TO"), [(0x4 << 12) | (1 << 11) | (2 << 9) | (5 << 5) | 5], "WAITEV RX, RISE, 5, TO")
    assert_eq(assemble("WAIT_EV RXEOF, FALL, 31"), [(0x4 << 12) | (3 << 9) | (12 << 5) | 31], "WAIT_EV RXEOF, FALL, 31")
    assert_eq(assemble("WAITEV.TO SE0, HIGH"), [(0x4 << 12) | (1 << 11) | (1 << 9) | (4 << 5)], "WAITEV.TO SE0, HIGH")

    # CSRR / CSRW
    assert_eq(assemble("CSRR R2, TX_DATA"), [0x58C0], "CSRR R2, TX_DATA")
    assert_eq(assemble("CSRW PIN_OUT, R3"), [0x6C10], "CSRW PIN_OUT, R3")
    assert_eq(assemble("CSRW PIN_OUT, #5"), [0x6215], "CSRW PIN_OUT, #5")

    # PKTLD / PKTST
    assert_eq(assemble("PKTLD R1, [R2]"), [(0x7 << 12) | (1 << 8) | (2 << 6)], "PKTLD")
    assert_eq(assemble("PKTLD R1, [R2]+"), [(0x7 << 12) | (1 << 10) | (1 << 8) | (2 << 6)], "PKTLD+")
    assert_eq(assemble("PKTST [R2], R3"), [(0x7 << 12) | (1 << 11) | (3 << 8) | (2 << 6)], "PKTST")
    assert_eq(assemble("PKTST [R2]+, R3"), [(0x7 << 12) | (1 << 11) | (1 << 10) | (3 << 8) | (2 << 6)], "PKTST+")

    # 0x8 PUSH / POP / TRIG / SEND
    assert_eq(assemble("PUSH R1"), [(0x8 << 12) | (1 << 8)], "PUSH")
    assert_eq(assemble("PUSH R1, BLOCK"), [(0x8 << 12) | (1 << 8) | 1], "PUSH BLOCK")
    assert_eq(assemble("POP R2"), [(0x8 << 12) | (1 << 10) | (2 << 8)], "POP")
    assert_eq(assemble("POP R2, BLOCK"), [(0x8 << 12) | (1 << 10) | (2 << 8) | 1], "POP BLOCK")
    assert_eq(assemble("TRIG 3"), [(0x8 << 12) | (2 << 10) | (3 << 6)], "TRIG")
    assert_eq(assemble("TRIG 3, IRQ, NO_TRIG"), [(0x8 << 12) | (2 << 10) | (3 << 6) | 3], "TRIG IRQ NO_TRIG")
    assert_eq(assemble("SEND 2, R1"), [(0x8 << 12) | (3 << 10) | (1 << 8) | (2 << 6)], "SEND")
    assert_eq(assemble("SEND 2, R1, BLOCK"), [(0x8 << 12) | (3 << 10) | (1 << 8) | (2 << 6) | 1], "SEND BLOCK")

    # 0x9 JMP, 0xA CALL, 0xB RET/HALT/NOP/IRQ
    assert_eq(assemble("JMP 0"), [0x9000], "JMP 0")
    assert_eq(assemble("JMP 511"), [0x91FF], "JMP 511")
    assert_eq(assemble("CALL 10"), [0xA00A], "CALL 10")
    assert_eq(assemble("RET"), [0xB000], "RET")
    assert_eq(assemble("HALT"), [0xB400], "HALT")
    assert_eq(assemble("NOP"), [0xB800], "NOP")
    assert_eq(assemble("IRQ"), [0xBC00], "IRQ")

    # 0xC branches
    conds = ["BZ", "BNZ", "BC", "BNC", "BN", "BNN", "BRX", "BTX"]
    for c, op in enumerate(conds):
        exp = (0xC << 12) | (c << 9) | (3 & 0x1FF)
        assert_eq(assemble(f"{op} 3"), [exp], f"{op} 3")
        src = f"l0: nop\n{op} l0\n"
        w = assemble(src)
        assert_eq(w[1], (0xC << 12) | (c << 9) | ((-1) & 0x1FF), f"{op} backward label")


def test_disassemble_and_to_hex():
    words = [0xB800, 0xB400, 0xB000, 0xBC00, 0x1442]
    assert_eq(to_hex(words), "B800\nB400\nB000\nBC00\n1442", "to_hex")
    assert_eq(to_hex([]), "", "to_hex empty")
    lines = disassemble(words)
    assert_eq(len(lines), len(words), "disassemble length")
    for w, line in zip(words, lines):
        assert_eq(disassemble_word(w), line, f"disassemble_word({w:#06x})")
    # Round-trip simple instructions
    rt_src = "NOP\nHALT\nRET\nIRQ\nADD R1, R2\nLDI R3, 0xAB\nCSRR R0, TX_DATA\n"
    w1 = assemble(rt_src)
    s2 = "\n".join(disassemble(w1))
    w2 = assemble(s2)
    assert_eq(w2, w1, "round-trip assemble->disassemble->assemble")


def test_errors_and_limits():
    assert_raises(AsmError, lambda: assemble("FOOBAR R0, R1"), "unknown mnemonic")
    assert_raises(AsmError, lambda: assemble("JMP undefined_label"), "undefined label")
    assert_raises(AsmError, lambda: assemble("LDI R0, 256"), "LDI imm8 overflow")
    assert_raises(AsmError, lambda: assemble("ADD R4, R0"), "invalid register R4")
    # >512 words
    src_512 = "\n".join(["NOP"] * 512)
    assert_eq(len(assemble(src_512)), 512, "exactly 512 words")
    src_513 = "\n".join(["NOP"] * 513)
    assert_raises(AsmError, lambda: assemble(src_513), "513 words")


def test_random_round_trip():
    rng = random.Random(12345)
    ops = [
        lambda: f"ADD R{rng.randint(0,3)}, R{rng.randint(0,3)}",
        lambda: f"SUB R{rng.randint(0,3)}, R{rng.randint(0,3)}",
        lambda: f"LDI R{rng.randint(0,3)}, {rng.randint(0,255)}",
        lambda: f"LDIH R{rng.randint(0,3)}, {rng.randint(0,255)}",
        lambda: f"ADDI R{rng.randint(0,3)}, {rng.randint(0,15)}",
        lambda: f"JMP {rng.randint(0,511)}",
        lambda: f"CALL {rng.randint(0,511)}",
        lambda: "NOP",
        lambda: "RET",
        lambda: "HALT",
    ]
    prog = "\n".join(rng.choice(ops)() for _ in range(100))
    w1 = assemble(prog)
    d1 = disassemble(w1)
    w2 = assemble("\n".join(d1))
    assert_eq(w2, w1, "random 100-insn round-trip")


def test_edge_bounds_and_disassemble_all():
    # Exact boundary checks (> vs >=, off-by-one)
    # LI pseudo-op boundaries
    assert_eq(assemble("LI R0, 0"), [0x1000], "LI 0")
    assert_eq(assemble("LI R0, 0xFF"), [0x10FF], "LI 0xFF")
    assert_eq(assemble("LI R1, 0x100"), [0x1400, 0x1501], "LI 0x100")
    assert_eq(assemble("LI R2, 0xFEFF"), [0x18FF, 0x19FE], "LI 0xFEFF")
    assert_eq(assemble("LI R3, 0xFF00"), [0x1E00], "LI 0xFF00")
    assert_eq(assemble("LI R3, 0xFFFF"), [0x1EFF], "LI 0xFFFF")
    assert_raises(AsmError, lambda: assemble("LI R0, 0x10000"), "LI 0x10000")

    # .org exact bounds
    assert_eq(len(assemble(".org 0\nNOP")), 1, ".org 0")
    assert_eq(len(assemble(".org 511\nNOP")), 512, ".org 511 + NOP")
    assert_eq(len(assemble(".org 512")), 512, ".org 512 empty")
    assert_raises(AsmError, lambda: assemble(".org 512\nNOP"), ".org 512 + NOP")
    assert_raises(AsmError, lambda: assemble("NOP\n.org 0"), ".org backward to 0")

    # .word exact bounds
    assert_eq(assemble(".word 0"), [0], ".word 0")
    assert_eq(assemble(".word 0xFFFF"), [0xFFFF], ".word 0xFFFF")
    assert_raises(AsmError, lambda: assemble(".word 0x10000"), ".word 0x10000")

    # imm4 / imm8 / addr9 / opt5 / pol2 / src4 / tgt2 exact bounds
    assert_raises(AsmError, lambda: assemble("ADDI R0, 16"), "ADDI 16")
    assert_raises(AsmError, lambda: assemble("SUBI R0, 16"), "SUBI 16")
    assert_raises(AsmError, lambda: assemble("ANDI R0, 16"), "ANDI 16")
    assert_raises(AsmError, lambda: assemble("ORI R0, 16"), "ORI 16")
    assert_raises(AsmError, lambda: assemble("SHL R0, 16"), "SHL 16")
    assert_raises(AsmError, lambda: assemble("SHR R0, 16"), "SHR 16")
    assert_raises(AsmError, lambda: assemble("LDIH R0, 256"), "LDIH 256")
    assert_raises(AsmError, lambda: assemble("LDIN R0, 256"), "LDIN 256")
    assert_raises(AsmError, lambda: assemble("ADDI8 R0, 256"), "ADDI8 256")
    assert_raises(AsmError, lambda: assemble("SETDL #256"), "SETDL #256")
    assert_raises(AsmError, lambda: assemble("ADDDL #256"), "ADDDL #256")
    assert_raises(AsmError, lambda: assemble("JMP 512"), "JMP 512")
    assert_raises(AsmError, lambda: assemble("CALL 512"), "CALL 512")
    assert_raises(AsmError, lambda: assemble("WAITEV 16, 0"), "WAITEV src 16")
    assert_raises(AsmError, lambda: assemble("WAITEV 0, 4"), "WAITEV pol 4")
    assert_raises(AsmError, lambda: assemble("WAITEV 0, 0, 32"), "WAITEV opt 32")
    assert_raises(AsmError, lambda: assemble("CSRR R0, 16"), "CSRR csr 16")
    assert_raises(AsmError, lambda: assemble("CSRW 16, R0"), "CSRW csr 16")
    assert_raises(AsmError, lambda: assemble("CSRW 0, #16"), "CSRW imm4 16")
    assert_raises(AsmError, lambda: assemble("TRIG 4"), "TRIG tgt 4")
    assert_raises(AsmError, lambda: assemble("SEND 4, R0"), "SEND tgt 4")

    # WAITEV all symbolic names and opt=31
    src_names = {
        "P0": 0, "P1": 1, "P2": 2, "P3": 3, "SE0": 4, "RX": 5, "TXNF": 6,
        "TXIDLE": 7, "SYNC": 8, "CERR": 9, "SERR": 10, "TRIG": 11, "RXEOF": 12,
    }
    for name, val in src_names.items():
        w = assemble(f"WAITEV {name}, RISE, 31, TO")
        exp = (0x4 << 12) | (1 << 11) | (2 << 9) | (val << 5) | 31
        assert_eq(w, [exp], f"WAITEV {name}, RISE, 31, TO")

    # WAIT_EV alias
    assert_eq(assemble("WAIT_EV P1, FALL, 5"), [(0x4 << 12) | (3 << 9) | (1 << 5) | 5], "WAIT_EV alias")

    # Bitwise .equ shifts and masks (catches >> <-> << and & <-> |)
    assert_eq(assemble(".equ X, (0x1234 >> 4)\n.word X"), [0x0123], ".equ >>")
    assert_eq(assemble(".equ Y, (0x0012 << 8)\n.word Y"), [0x1200], ".equ <<")
    assert_eq(assemble(".equ Z, (0x0F0F & 0x00FF)\n.word Z"), [0x000F], ".equ &")
    assert_eq(assemble(".equ W, (0x0F00 | 0x000F)\n.word W"), [0x0F0F], ".equ |")

    # Duplicate label error
    assert_raises(AsmError, lambda: assemble("dup: nop\ndup: halt\n"), "duplicate label")

    # Round-trip disassemble_word across opcodes 0x0..0xC
    samples = [
        "MOV R1, R2", "ADD R3, R0", "SUB R2, R1", "AND R0, R3",
        "OR R1, R1", "XOR R2, R3", "NOT R3, R2", "CMP R0, R1",
        "SHL R1, 5", "SHR R2, 7", "SHL R1, R2", "SHR R3, R0",
        "ADDI R0, 15", "SUBI R1, 1", "ANDI R2, 10", "ORI R3, 5",
        "CRCSTEP R2", "BSWAP R1, R3", "BITREV R0, R2",
        "LDI R0, 0x12", "LDIH R1, 0x34", "LDIN R2, 0x56", "ADDI8 R3, 0x78",
        "TIME R1", "SETDL R2", "ADDDL R3", "WAITDL", "SYNCDL", "SUBDL", "GETSTAMP",
        "CSRR R1, PIN_STAT", "CSRW DPLL_CFG, R2", "CSRW PHY_CFG, #9",
        "PKTLD R0, [R1]", "PKTLD R2, [R3]+", "PKTST [R1], R0", "PKTST [R3]+, R2",
        "PUSH R1", "PUSH R2, BLOCK", "POP R0", "POP R3, BLOCK",
        "TRIG 1", "TRIG 2, IRQ", "TRIG 3, NO_TRIG", "TRIG 0, IRQ, NO_TRIG",
        "SEND 1, R2", "SEND 3, R0, BLOCK",
        "JMP 0", "JMP 511", "CALL 1", "CALL 510",
        "RET", "HALT", "NOP", "IRQ",
    ]
    for insn in samples:
        w = assemble(insn)
        assert_eq(len(w), 1, f"len({insn})")
        d = disassemble_word(w[0])
        w2 = assemble(d)
        assert_eq(w2, w, f"round-trip {insn} -> {d!r}")

    # Branch offset round-trip (positive and negative)
    for op in ["BZ", "BNZ", "BC", "BNC", "BN", "BNN", "BRX", "BTX"]:
        for off in [1, 5, 255, -1, -5, -256]:
            w = assemble(f"{op} {off}")
            d = disassemble_word(w[0])
            w2 = assemble(d)
            assert_eq(w2, w, f"round-trip {op} {off} -> {d!r}")


check("api_and_csr_names", test_api_and_csr_names)
check("promise1_syntax_comments_labels_equ_org_word", test_promise1_syntax_comments_labels_equ_org_word)
check("promise2_alu_0x0", test_promise2_alu_0x0)
check("promise2_ldi_0x1", test_promise2_ldi_0x1)
check("promise2_time_dl_0x2", test_promise2_time_dl_0x2)
check("promise2_pin_0x3", test_promise2_pin_0x3)
check("promise2_waite_csr_pkt_stream_ctrl_0x4_to_0xC", test_promise2_waite_csr_pkt_stream_ctrl_0x4_to_0xC)
check("disassemble_and_to_hex", test_disassemble_and_to_hex)
check("errors_and_limits", test_errors_and_limits)
check("random_round_trip", test_random_round_trip)
check("edge_bounds_and_disassemble_all", test_edge_bounds_and_disassemble_all)
