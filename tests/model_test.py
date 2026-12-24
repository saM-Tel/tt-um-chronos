import random
import time
import model


def check(name, fn):
    try:
        fn()
        print(f"PASS {name}")
    except Exception as e:
        print(f"FAIL {name}: {e}")


# ---------------------------------------------------------------------------
# Encoding helpers (from docs/spec.md)
# ---------------------------------------------------------------------------

def spi_cmd(is_write, region, addr):
    return ((is_write & 1) << 15) | ((region & 7) << 12) | (addr & 0xFFF)


def i_alu(rd, rs, fn, imm4=0):
    return (0x0 << 12) | ((rd & 3) << 10) | ((rs & 3) << 8) | ((fn & 15) << 4) | (imm4 & 15)


def i_ldi(rd, hi, imm8):
    return (0x1 << 12) | ((rd & 3) << 10) | ((hi & 3) << 8) | (imm8 & 0xFF)


def i_time(rd, mode, imm8=0):
    return (0x2 << 12) | ((rd & 3) << 10) | ((mode & 3) << 8) | (imm8 & 0xFF)


def i_pin(at_dl, is_oe, pmode, mask, val):
    return (0x3 << 12) | ((at_dl & 1) << 11) | ((is_oe & 1) << 10) | ((pmode & 3) << 8) | ((mask & 15) << 4) | (val & 15)


def i_waitev(to_en, pol, src, opt=0):
    return (0x4 << 12) | ((to_en & 1) << 11) | ((pol & 3) << 9) | ((src & 15) << 5) | (opt & 31)


def i_csrr(rd, csr):
    return (0x5 << 12) | ((rd & 3) << 10) | ((csr & 15) << 4)


def i_csrw(rs, imm_en, csr, imm4=0):
    return (0x6 << 12) | ((rs & 3) << 10) | ((imm_en & 1) << 9) | ((csr & 15) << 4) | (imm4 & 15)


def i_pkt(is_wr, auto_inc, rd, addr_r):
    return (0x7 << 12) | ((is_wr & 1) << 11) | ((auto_inc & 1) << 10) | ((rd & 3) << 8) | ((addr_r & 3) << 6)


def i_fifo(fn, rd=0, tgt=0, imm6=0):
    return (0x8 << 12) | ((fn & 3) << 10) | ((rd & 3) << 8) | ((tgt & 3) << 6) | (imm6 & 63)


def i_jmp(addr):
    return (0x9 << 12) | (addr & 0x1FF)


def i_call(addr):
    return (0xA << 12) | (addr & 0x1FF)


def i_sys(fn):
    return (0xB << 12) | ((fn & 3) << 10)


def i_bcc(cond, off9):
    return (0xC << 12) | ((cond & 7) << 9) | (off9 & 0x1FF)


def i_djnz(rd, addr):
    return (0xD << 12) | ((rd & 3) << 10) | (addr & 0x1FF)


def i_bpin(pin, pol, addr):
    return (0xE << 12) | ((pin & 3) << 10) | ((pol & 1) << 9) | (addr & 0x1FF)


def i_bstat(flag, addr):
    return (0xF << 12) | ((flag & 7) << 9) | (addr & 0x1FF)


def i_load16(rd, val):
    return [i_ldi(rd, 0, val & 0xFF), i_ldi(rd, 1, (val >> 8) & 0xFF)]


def phy_cfg(
    line_mode=0, pin_drive=0, sync_mode=0, lsb_first=0,
    cpol=0, cpha=0, duplex=0, auto_crc_tx=0, auto_crc_rx=0,
    diff_rx=0, rx_on_p0=0, force_se0=0,
):
    return (
        (line_mode & 7)
        | ((pin_drive & 3) << 3)
        | ((sync_mode & 3) << 5)
        | ((lsb_first & 1) << 7)
        | ((cpol & 1) << 8)
        | ((cpha & 1) << 9)
        | ((duplex & 1) << 10)
        | ((auto_crc_tx & 1) << 11)
        | ((auto_crc_rx & 1) << 12)
        | ((diff_rx & 1) << 13)
        | ((rx_on_p0 & 1) << 14)
        | ((force_se0 & 1) << 15)
    )


def stuff_cfg(stuff_len=0, stuff_mode=0, word_bits=7, crc_dir=0, crc_width=15, match_en=0):
    return (
        (stuff_len & 7)
        | ((stuff_mode & 1) << 3)
        | ((word_bits & 15) << 4)
        | ((crc_dir & 1) << 8)
        | ((crc_width & 31) << 9)
        | ((match_en & 1) << 14)
    )


def crc_step_ref(state, poly, width, crc_dir, din):
    din &= 1
    if crc_dir:
        fb = (state ^ din) & 1
        return ((state >> 1) ^ (poly if fb else 0)) & 0xFFFFFFFF
    fb = ((state >> width) ^ din) & 1
    mask = 0xFFFFFFFF >> (31 - width)
    return ((((state << 1) & 0xFFFFFFFF) ^ (poly if fb else 0)) & mask)


def crc_word_ref(state, poly, width, crc_dir, word, nbits, lsb_first):
    for i in range(nbits):
        b = ((word >> i) & 1) if lsb_first else ((word >> (nbits - 1 - i)) & 1)
        state = crc_step_ref(state, poly, width, crc_dir, b)
    return state


def bitrev16(x):
    r = 0
    for i in range(16):
        if (x >> i) & 1:
            r |= 1 << (15 - i)
    return r


# ---------------------------------------------------------------------------
# SPI / Chip Driver
# ---------------------------------------------------------------------------

class Host:
    def __init__(self, m=None, half=2):
        self.m = m if m is not None else model.Model()
        self.half = half
        self.ui_hi = 0
        self.uio_in = 0
        self.ena = 1
        self.last = {"uo_out": 0, "uio_out": 0, "uio_oe": 0}
        self.cycles = 0

    def tick(self, cs_n=1, sck=0, mosi=0):
        ui = ((self.ui_hi & 0x1F) << 3) | ((mosi & 1) << 2) | ((sck & 1) << 1) | (cs_n & 1)
        out = self.m.step({"ui_in": ui, "uio_in": self.uio_in & 0xFF, "ena": self.ena})
        self.last = out
        self.cycles += 1
        return out

    def idle(self, n=4):
        out = self.last
        for _ in range(n):
            out = self.tick(1, 0, 0)
        return out

    def xfer(self, words, half=None):
        h = self.half if half is None else half
        w0 = words[0]
        for _ in range(4):
            self.tick(0, 0, (w0 >> 15) & 1)
        res = []
        for wi, w in enumerate(words):
            rx = 0
            for b in range(15, -1, -1):
                bit = (w >> b) & 1
                if not (wi == 0 and b == 15):
                    for _ in range(h):
                        self.tick(0, 0, bit)
                miso = 0
                for i in range(h):
                    o = self.tick(0, 1, bit)
                    if i == h - 1:
                        assert o["uo_out"] is not None, "uo_out is None during SPI"
                        miso = o["uo_out"] & 1
                rx = (rx << 1) | miso
            res.append(rx)
        for _ in range(h):
            self.tick(0, 0, 0)
        self.idle(4)
        return res

    def w(self, region, addr, words, half=None):
        if isinstance(words, int):
            words = [words]
        return self.xfer([spi_cmd(1, region, addr)] + list(words), half=half)

    def r_full(self, region, addr, count=1, half=None, turnaround_mosi=0):
        res = self.xfer([spi_cmd(0, region, addr), turnaround_mosi] + [0] * count, half=half)
        return res[0], res[1], res[2:]

    def r(self, region, addr, count=1, half=None):
        _, _, data = self.r_full(region, addr, count=count, half=half)
        return data[0] if count == 1 else data

    def wg(self, addr, val):
        return self.w(0, addr, val)

    def rg(self, addr, count=1):
        return self.r(0, addr, count)

    def wc(self, lane, csr, val):
        return self.w(1, (lane << 10) | (csr & 15), val)

    def rc(self, lane, csr, count=1):
        return self.r(1, (lane << 10) | (csr & 15), count)

    def load_imem(self, lane, prog, start=0):
        self.w(4 + lane, start, prog)

    def run_and_wait_halt(self, lane_mask, max_polls=30, step_idle=40):
        self.wg(0, lane_mask)
        for _ in range(max_polls):
            self.idle(step_idle)
            st = self.rg(0)
            if (st & lane_mask) == 0:
                return st
        raise AssertionError(f"lanes {lane_mask:#x} did not halt; LANE_RUN={self.rg(0):#x}")


def _valid_byte_or_none(v):
    return v is None or (isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= 255)


def _valid_input_dict(d):
    assert isinstance(d, dict), f"expected dict, got {type(d).__name__}"
    assert set(d.keys()) == {"ui_in", "uio_in", "ena"}, f"bad input keys: {set(d.keys())}"
    for k in ("ui_in", "uio_in"):
        v = d[k]
        assert isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= 255, f"{k}={v!r} out of range"
    e = d["ena"]
    assert isinstance(e, int) and not isinstance(e, bool) and e in (0, 1), f"ena={e!r} out of range"


# ---------------------------------------------------------------------------
# Promise 1: Reset State and LANE_RESET
# ---------------------------------------------------------------------------

def test_p1_reset_state():
    h = Host()
    # Check immediate cycle-0 outputs after fresh Model()
    o0 = h.tick(1, 0, 0)
    assert o0 == {"uo_out": 0, "uio_out": 0, "uio_oe": 0}, f"cycle 0 after reset: {o0!r}"

    # Verify global register reset values
    w0, w1, g = h.r_full(0, 0, count=16)
    assert w0 == 0xC100, f"Word 0 after reset={w0:#06x}, expected 0xC100"
    assert w1 == 0x0000, f"Word 1 turnaround={w1:#06x}, expected 0x0000"
    assert g[0] == 0x0000, f"LANE_RUN={g[0]:#x}"
    assert g[1] == 0x0000, f"LANE_RESET={g[1]:#x}"
    assert g[2] == 0x0000, f"PIPE_CFG={g[2]:#x}"
    assert g[3] == 0x0000, f"IRQ_CTRL={g[3]:#x}"
    for lane in range(4):
        assert g[4 + lane] == 0x0000, f"LANE{lane}_PC={g[4+lane]:#x}"
    assert g[9] == 0x0000, f"PIN_LIVE={g[9]:#x}"
    assert g[0xA] == 0xC405, f"CHIP_ID={g[0xA]:#x}"
    assert g[0xB] == 0x0000, f"TRIG_FORCE={g[0xB]:#x}"
    for rsvd in range(0xC, 0x10):
        assert g[rsvd] == 0x0000, f"Global rsvd {rsvd:#x}={g[rsvd]:#x}"

    # Verify all 4 lanes CSR reset values
    for lane in range(4):
        csrs = h.rc(lane, 0, count=12)
        for idx, val in enumerate(csrs):
            if idx == 3:
                assert val == 0x0010, f"lane {lane} DPLL_CFG reset={val:#06x}, expected 0x0010"
            elif idx == 6:
                assert val == 0x0030, f"lane {lane} PHY_CTRL_STAT reset={val:#06x}, expected 0x0030"
            else:
                assert val == 0x0000, f"lane {lane} CSR {idx} reset={val:#06x}, expected 0"
        assert h.rc(lane, 12) == 0, f"lane {lane} TX_DATA count != 0"
        assert h.rc(lane, 13) == 0, f"lane {lane} RX_DATA empty != 0"
        assert h.rc(lane, 14) == 0, f"lane {lane} DL_REG != 0"
        assert h.rc(lane, 15) == 0, f"lane {lane} STAMP_REG != 0"

    # Mutate state heavily across lanes, globals, pins, FIFOs, IRQs
    h.wg(2, 0xFFE4)  # PIPE_CFG + LOOPBACK_EN
    h.wg(3, 0x00FF)  # IRQ_MASK
    h.wg(0xB, 0x0F)  # TRIG_FORCE
    for lane in range(4):
        h.wc(lane, 0, 0x3210)
        h.wc(lane, 1, 0x00FF)
        h.wc(lane, 3, 0x1234)
        h.wc(lane, 12, 0xBEEF)
        h.wc(lane, 13, 0xCAFE)
        h.wc(lane, 14, 0x55AA)
        h.load_imem(lane, [i_sys(3), i_sys(1)])  # IRQ; HALT
    h.run_and_wait_halt(0x0F)

    # Test LANE_RESET selectively on lanes 1 and 3 only (IMEM must be preserved!)
    h.wg(1, 0x0A)
    h.idle(4)
    st = h.rg(0)
    # halted_inst[3:0] is bits [7:4]: lanes 0 and 2 still halted (0x5), 1 and 3 cleared
    assert ((st >> 4) & 0xF) == 0x5, f"halted_inst after selective LANE_RESET: {(st>>4)&0xF:#x}"
    assert h.rc(1, 3) == 0x0010, f"lane 1 DPLL_CFG after LANE_RESET={h.rc(1,3):#x}"
    assert h.rc(3, 3) == 0x0010, f"lane 3 DPLL_CFG after LANE_RESET={h.rc(3,3):#x}"
    assert h.rc(1, 14) == 0 and h.rc(1, 12) == 0 and h.rc(1, 6) == 0x0030
    assert h.rg(4 + 1) == 0 and h.rg(4 + 3) == 0
    # Unselected lanes 0 and 2 untouched
    assert h.rc(0, 3) == 0x1234 and h.rc(2, 14) == 0x55AA
    assert h.rg(4 + 0) == 2 and h.rg(4 + 2) == 2
    # IMEM preserved on lane 1
    assert h.r(4 + 1, 0, count=2) == [i_sys(3), i_sys(1)], "LANE_RESET corrupted IMEM"

    # Full reset() must match fresh Model()
    h.m.reset()
    m_fresh = model.Model()
    idle = {"ui_in": 0x01, "uio_in": 0x00, "ena": 1}
    for i in range(16):
        assert h.m.step(idle) == m_fresh.step(idle), f"post-reset mismatch at cycle {i}"
    h.m.reset()
    h.m.reset()
    m_fresh2 = model.Model()
    for i in range(8):
        assert h.m.step(idle) == m_fresh2.step(idle), f"post-double-reset mismatch at cycle {i}"


# ---------------------------------------------------------------------------
# Promise 2: Step Inputs, Synchronizers, Pin Matrix, Loopback, TIME
# ---------------------------------------------------------------------------

def test_p2_inputs_pins_and_time():
    # ena does not gate internal logic
    m0 = model.Model()
    m1 = model.Model()
    for i in range(120):
        ui = (i * 13 + 1) & 0xFF
        uio = (i * 7 + 3) & 0xFF
        o0 = m0.step({"ui_in": ui, "uio_in": uio, "ena": 0})
        o1 = m1.step({"ui_in": ui, "uio_in": uio, "ena": 1})
        assert o0 == o1, f"ena affected output at cycle {i}: {o0} vs {o1}"

    # 2-stage synchronizer latency on CS_N fall -> HOST_MISO becomes 1 at cycle 3
    m = model.Model()
    outs = [m.step({"ui_in": 0x00, "uio_in": 0x00, "ena": 1}) for _ in range(5)]
    assert (outs[0]["uo_out"] & 1) == 0
    assert (outs[1]["uo_out"] & 1) == 0
    assert (outs[2]["uo_out"] & 1) == 0
    assert (outs[3]["uo_out"] & 1) == 1, f"expected HOST_MISO=1 at cycle 3 after CS_N fall, got {outs[3]}"
    # Now raise CS_N=1: after 3 cycles HOST_MISO must return to 0
    outs_hi = [m.step({"ui_in": 0x01, "uio_in": 0x00, "ena": 1}) for _ in range(4)]
    assert (outs_hi[3]["uo_out"] & 1) == 0, f"expected HOST_MISO=0 after CS_N rise, got {outs_hi[3]}"

    # Test PIN_LIVE for uio_in[7:0], ui_in[7:3] -> PIN_IN[12:8], uo_out[4:2] -> PIN_IN[15:13]
    h = Host()
    h.uio_in = 0xA5
    h.ui_hi = 0x15  # ui_in[7:3] = 10101
    h.idle(4)
    pl = h.rg(9)
    assert (pl & 0xFF) == 0xA5, f"PIN_LIVE[7:0]={pl&0xFF:#x}, expected 0xA5"
    assert ((pl >> 8) & 0x1F) == 0x15, f"PIN_LIVE[12:8]={(pl>>8)&0x1F:#x}, expected 0x15"
    assert ((pl >> 13) & 0x7) == 0x0, f"PIN_LIVE[15:13]={(pl>>13)&7:#x}, expected 0"

    # Drive logical outputs 8..13 (uo_out[2..7]) and 14..15 (no external pin)
    # Lane 0: P0=8(uo2), P1=9(uo3), P2=10(uo4), P3=11(uo5)
    h.wc(0, 0, (11 << 12) | (10 << 8) | (9 << 4) | 8)
    h.wc(0, 1, 0x00F5)  # oe=1111, val=0101 -> uo2=1, uo3=0, uo4=1, uo5=0
    # Lane 1: P0=12(uo6), P1=13(uo7), P2=14(none), P3=15(none)
    h.wc(1, 0, (15 << 12) | (14 << 8) | (13 << 4) | 12)
    h.wc(1, 1, 0x00FF)  # oe=1111, val=1111 -> uo6=1, uo7=1; 14,15 ignored
    o = h.idle(4)
    assert (o["uo_out"] >> 2) == 0b110101, f"uo_out[7:2]={(o['uo_out']>>2):#08b}, expected 0b110101"
    # Readback of uo_out[4:2] = 0b101 on PIN_IN[15:13]
    pl = h.rg(9)
    assert ((pl >> 13) & 0x7) == 0b101, f"PIN_IN[15:13]={(pl>>13)&7:#x}, expected 0b101"

    # Wired-AND dominant low resolution on uo_out[2..7] AND uio[0..7]
    # Lane 2 maps P0=8(uo2, driven 1 by L0) with oe=1, val=0 -> must pull uo2 to 0!
    # Lane 2 maps P1=12(uo6, driven 1 by L1) with oe=0, val=0 -> must NOT pull uo6 low!
    # Lane 2 maps P2=0(uio0), P3=1(uio1) -> oe=1, val=1
    # Lane 3 maps P0=0(uio0) -> oe=1, val=0 (dominant low!), P1=1(uio1) -> oe=0, val=0 (does not pull low!)
    # Lane 3 maps P2=2(uio2), P3=2(uio2) -> same lane two Pj targeting uio2: P2=(1,1), P3=(1,0) -> dominant low!
    h.wc(2, 0, (1 << 12) | (0 << 8) | (12 << 4) | 8)
    h.wc(2, 1, 0b1101_1100)  # oe: P3=1,P2=1,P1=0,P0=1; val: P3=1,P2=1,P1=0,P0=0
    h.wc(3, 0, (2 << 12) | (2 << 8) | (1 << 4) | 0)
    h.wc(3, 1, 0b1101_0100)  # oe: P3=1,P2=1,P1=0,P0=1; val: P3=0,P2=1,P1=0,P0=0
    o = h.idle(4)
    assert (o["uo_out"] >> 2) == 0b110100, f"wired-AND uo_out[7:2]={(o['uo_out']>>2):#08b}, expected 0b110100"
    assert o["uio_oe"] == 0b00000111, f"uio_oe={o['uio_oe']:#010b}, expected 0b00000111"
    assert o["uio_out"] == 0b00000010, f"uio_out={o['uio_out']:#010b}, expected 0b00000010"

    # LOOPBACK_EN: bits 0..7 enable internal wired-AND pull-up readback
    # uio0 driven low (oe=1,val=0), uio1 driven high (oe=1,val=1), uio2 driven low (oe=1,val=0), uio3..7 undriven -> pull-up=1
    h.uio_in = 0x00
    h.wg(2, 0xFF00)  # LOOPBACK_EN = 0xFF
    h.idle(4)
    pl = h.rg(9)
    # Expected PIN_IN[7:0]: bit 0=0, bit 1=1, bit 2=0, bits 3..7=1 -> 0b11111010 = 0xFA
    assert (pl & 0xFF) == 0xFA, f"LOOPBACK PIN_IN[7:0]={pl&0xFF:#04x}, expected 0xFA"
    # Disable LOOPBACK_EN on lower nibble -> lower nibble reads uio_in=0x05, upper stays loopback 0xF
    h.uio_in = 0x05
    h.wg(2, 0xF000)
    h.idle(4)
    pl = h.rg(9)
    assert (pl & 0xFF) == 0xF5, f"mixed LOOPBACK PIN_IN[7:0]={pl&0xFF:#04x}, expected 0xF5"

    # TIME counter: free-running, writable via TIME_NOW (0x8), wraps 0xFFFF -> 0x0000
    t1 = h.rg(8)
    h.idle(50)
    t2 = h.rg(8)
    assert ((t2 - t1) & 0xFFFF) > 50, f"TIME did not advance: t1={t1}, t2={t2}"
    h.wg(8, 0xFFE0)
    t_wrap = h.rg(8)
    # Between write end and read initiation is ~100 cycles, so TIME wrapped past 0xFFFF!
    assert t_wrap < 0x0200, f"TIME did not wrap 0xFFFF->0x0000: got {t_wrap:#06x}"


# ---------------------------------------------------------------------------
# Promise 3: Host SPI Protocol, All Regions, Bursts, IRQs, Status
# ---------------------------------------------------------------------------

def test_p3_host_spi_and_globals():
    h = Host(half=2)  # max SPI speed clk/4

    # Test both half=2 and half=3 on CHIP_ID
    w0, w1, d = h.r_full(0, 0xA, count=1, half=2, turnaround_mosi=0xFFFF)
    assert w0 == 0xC100 and w1 == 0x0000 and d == [0xC405], f"half=2 read failed: {w0:#x}, {w1:#x}, {d}"
    w0, w1, d = h.r_full(0, 0xA, count=1, half=3, turnaround_mosi=0xAAAA)
    assert w0 == 0xC100 and w1 == 0x0000 and d == [0xC405], f"half=3 read failed: {w0:#x}, {w1:#x}, {d}"

    # Read-only global regs ignore writes
    h.wg(0xA, 0x1234)
    assert h.rg(0xA) == 0xC405, "CHIP_ID was overwritten"
    h.wg(9, 0xFFFF)
    assert h.rg(9) == 0x0000, "PIN_LIVE was overwritten"
    h.wg(0xC, 0xAAAA)
    h.wg(0xF, 0x5555)
    assert h.rg(0xC, count=4) == [0, 0, 0, 0], "reserved global regs non-zero"

    # Global burst wrap 0xE -> 0xF -> 0x0 -> 0x1 -> 0x2
    h.wg(2, 0x1234)
    vals = h.rg(0xE, count=5)
    assert vals == [0, 0, 0, 0, 0x1234], f"global burst wrap mismatch: {vals}"

    # Region 3 (reserved): writes ignored, reads 0
    h.w(3, 0, [0x1234, 0x5678])
    assert h.r(3, 0, count=2) == [0, 0], "Region 3 returned non-zero"

    # Region 2 (Packet SRAM Port A): burst write/read across 511 -> 0 wrap
    pat = [0x1111, 0x2222, 0x3333, 0x4444]
    h.w(2, 510, pat)
    assert h.r(2, 510, count=4) == pat, "Packet SRAM wrap 510..1 failed"
    assert h.r(2, 0, count=2) == [0x3333, 0x4444], "Packet SRAM addr 0..1 after wrap failed"

    # Regions 4..7 (Lane 0..3 IMEM): burst write/read across 511 -> 0 wrap
    for lane in range(4):
        p = [0xA000 + lane * 0x100 + k for k in range(4)]
        h.w(4 + lane, 510, p)
        assert h.r(4 + lane, 510, count=4) == p, f"Lane {lane} IMEM wrap failed"
        assert h.r(4 + lane, 0, count=2) == p[2:], f"Lane {lane} IMEM addr 0..1 failed"

    # Lane CSR burst wrap 14 -> 15 -> 0 -> 1 keeping lane=2 constant
    h.w(1, (2 << 10) | 14, [0xBEEF, 0xDEAD, 0x4321, 0xFFFF])
    # CSR 14 = 0xBEEF, CSR 15 (STAMP) read-only = 0, CSR 0 = 0x4321, CSR 1 = 0x00FF (upper 8 bits 0!)
    rd_wrap = h.r(1, (2 << 10) | 14, count=4)
    assert rd_wrap == [0xBEEF, 0x0000, 0x4321, 0x00FF], f"CSR wrap failed: {[hex(x) for x in rd_wrap]}"
    # Lane 3 CSR 0 must still be 0 (lane field held constant during burst!)
    assert h.rc(3, 0) == 0, "CSR burst leaked into lane 3"

    # CSR 5 bit 15 reserved
    h.wc(2, 5, 0xFFFF)
    assert h.rc(2, 5) == 0x7FFF, f"CSR 5 bit 15 not masked: {h.rc(2,5):#x}"

    # CSR 12 (TX_DATA) burst write does NOT increment address; FIFO depth 4, 5th ignored
    h.w(1, (1 << 10) | 12, [0x1001, 0x1002, 0x1003, 0x1004, 0x1005])
    assert h.rc(1, 12) == 4, f"TX_FIFO count={h.rc(1,12)}, expected 4"
    st6 = h.rc(1, 6)
    assert (st6 & (1 << 3)) != 0 and (st6 & (1 << 4)) == 0, f"TX_FULL/EMPTY wrong: {st6:#x}"
    assert (st6 & (1 << 2)) != 0, f"TX_BUSY must be 1 when !TX_EMPTY: {st6:#x}"
    # CSR 13 must NOT have been written by CSR 12 burst
    assert ((st6 >> 13) & 7) == 0, f"CSR 12 burst incremented into CSR 13: rx_count={(st6>>13)&7}"

    # CSR 13 (RX_DATA) burst write does NOT increment; FIFO depth 4, 5th ignored
    h.w(1, (1 << 10) | 13, [0x2001, 0x2002, 0x2003, 0x2004, 0x2005])
    assert ((h.rc(1, 6) >> 13) & 7) == 4, "RX_FIFO count != 4"
    assert (h.rc(1, 6) & (1 << 6)) != 0, "RX_FULL not set"
    # CSR 14 must NOT have been written by CSR 13 burst
    assert h.rc(1, 14) == 0, "CSR 13 burst incremented into CSR 14"

    # CSR 13 (RX_DATA) burst READ pops ONLY ONE word and repeats it (no prefetch!)
    rx_burst = h.r(1, (1 << 10) | 13, count=3)
    assert rx_burst == [0x2001, 0x2001, 0x2001], f"RX_DATA burst read did not repeat: {[hex(x) for x in rx_burst]}"
    assert ((h.rc(1, 6) >> 13) & 7) == 3, "RX_DATA burst popped more than 1 word"
    assert h.rc(1, 13) == 0x2002
    assert h.rc(1, 13) == 0x2003
    assert h.rc(1, 13) == 0x2004
    assert h.rc(1, 13) == 0x0000  # empty reads 0

    # Mid-word CS_N abort must not commit partial write
    h.wg(2, 0x7777)
    for _ in range(4):
        h.tick(0, 0, 1)
    # Send only 16 bits (CMD = write global 2) + 8 bits of data, then abort CS_N=1
    cmd = spi_cmd(1, 0, 2)
    for b in range(15, -1, -1):
        bit = (cmd >> b) & 1
        h.tick(0, 0, bit); h.tick(0, 0, bit)
        h.tick(0, 1, bit); h.tick(0, 1, bit)
    for b in range(7, -1, -1):
        h.tick(0, 0, 0); h.tick(0, 0, 0)
        h.tick(0, 1, 0); h.tick(0, 1, 0)
    h.idle(4)
    assert h.rg(2) == 0x7777, f"aborted SPI write corrupted reg: {h.rg(2):#x}"

    # Accessing Lane IMEM while lane_run[L] == 1 ignores writes and returns 0 on reads
    # Also test LANE_PC write ignored while running, and Word 0 status {halted, run}
    h.load_imem(0, [i_jmp(0), 0x1234])  # infinite loop at PC=0
    h.wg(4, 0xFFFF)  # LANE0_PC masked to 9 bits = 0x1FF
    assert h.rg(4) == 0x01FF, f"LANE0_PC not masked to 9 bits: {h.rg(4):#x}"
    h.wg(4, 0)
    h.wg(0, 0x01)  # start lane 0
    h.idle(6)
    w0, _, imem_rd = h.r_full(4, 0, count=2)
    assert w0 == 0xC101, f"Word 0 while lane 0 running={w0:#x}, expected 0xC101"
    assert imem_rd == [0, 0], f"IMEM read while running returned {imem_rd}"
    h.w(4, 0, [0xBEEF, 0xCAFE])  # must be ignored
    h.wg(4, 0x0055)  # LANE0_PC write while running must be ignored
    assert h.rg(4) == 0, f"LANE0_PC changed while running: {h.rg(4)}"
    h.wg(0, 0x00)  # stop lane 0
    assert h.r(4, 0, count=2) == [i_jmp(0), 0x1234], "IMEM write while running was not ignored"

    # IRQ_CTRL, HOST_IRQ (uo_out[1]), LANE_RUN readback all 4 nibbles
    # Put 1 word in lane 2 RX_FIFO -> rx_not_empty[2] = 1 -> IRQ_STATUS[6] = 1
    h.wc(2, 13, 0xABCD)
    # Lane 1 still has 4 words in TX_FIFO -> tx_busy[1] = 1
    # Run lane 3 to HALT -> halted_inst[3] = 1, IRQ_STATUS[3] = 1
    h.load_imem(3, [i_sys(1)])
    h.run_and_wait_halt(0x08)
    # Start lane 0 again -> lane_run[0] = 1
    h.wg(0, 0x01)
    h.idle(4)
    # LANE_RUN readback: rx_not_empty=0b0100(4), tx_busy=0b0010(2), halted=0b1000(8), run=0b0001(1) -> 0x4281
    lr = h.rg(0)
    assert lr == 0x4281, f"LANE_RUN readback={lr:#06x}, expected 0x4281"
    w0, _, _ = h.r_full(0, 0)
    assert w0 == 0xC181, f"Word 0={w0:#06x}, expected 0xC181"
    h.wg(0, 0x00)
    # RX_FLUSH (CSR 6 bit 4) empties RX_FIFO
    h.wc(1, 13, [0x1111, 0x2222])
    assert ((h.rc(1, 6) >> 13) & 7) == 2
    h.wc(1, 6, 1 << 4)
    assert ((h.rc(1, 6) >> 13) & 7) == 0 and (h.rc(1, 6) & (1 << 5)) != 0, "RX_FLUSH did not empty RX_FIFO"

    # Check IRQ_STATUS = 0b0100_1000 = 0x48 (bit 6 = !rx_empty[2], bit 3 = sticky lane 3)
    irq_reg = h.rg(3)
    assert (irq_reg >> 8) == 0x48, f"IRQ_STATUS={irq_reg>>8:#04x}, expected 0x48"
    assert ((h.last["uo_out"] >> 1) & 1) == 0, "HOST_IRQ should be 0 when IRQ_MASK=0"
    # Mask bit 3 (sticky) -> HOST_IRQ = 1
    h.wg(3, 0x0008)
    assert ((h.idle(2)["uo_out"] >> 1) & 1) == 1, "HOST_IRQ should be 1 for masked sticky IRQ"
    # Clear sticky bit 3 via W1C bit 11 -> HOST_IRQ = 0
    h.wg(3, 0x0808)
    assert ((h.idle(2)["uo_out"] >> 1) & 1) == 0, "HOST_IRQ should be 0 after clearing sticky IRQ"
    assert (h.rg(3) >> 8) == 0x40, f"IRQ_STATUS after clear={h.rg(3)>>8:#04x}, expected 0x40"
    # Mask bit 6 (live !rx_empty[2]) -> HOST_IRQ = 1
    h.wg(3, 0x0040)
    assert ((h.idle(2)["uo_out"] >> 1) & 1) == 1, "HOST_IRQ should be 1 for live !rx_empty"
    # Pop lane 2 RX_FIFO -> live bit 6 drops -> HOST_IRQ = 0
    assert h.rc(2, 13) == 0xABCD
    assert ((h.idle(2)["uo_out"] >> 1) & 1) == 0, "HOST_IRQ should drop when RX_FIFO emptied"

    # PIN_STAT (CSR 2) edge detection & W1C clearing (fresh Host so LOOPBACK_EN=0)
    h2 = Host()
    h2.wc(0, 0, 0x3210)  # P0..P3 = uio0..3
    h2.uio_in = 0x00
    h2.idle(4)
    h2.wc(0, 2, 0x0FF0)  # clear any sticky edges
    assert h2.rc(0, 2) == 0x0000
    h2.uio_in = 0x05  # P0, P2 rise
    h2.idle(4)
    ps = h2.rc(0, 2)
    assert ps == 0x0055, f"PIN_STAT after rise={ps:#06x}, expected 0x0055"
    h2.uio_in = 0x01  # P2 falls
    h2.idle(4)
    ps = h2.rc(0, 2)
    assert ps == 0x0451, f"PIN_STAT after fall={ps:#06x}, expected 0x0451"
    h2.wc(0, 2, 0x0010)  # clear only rise_sticky[0]
    assert h2.rc(0, 2) == 0x0441, f"PIN_STAT partial rise clear={h2.rc(0,2):#06x}"
    h2.wc(0, 2, 0x0400)  # clear fall_sticky[2]
    assert h2.rc(0, 2) == 0x0041, f"PIN_STAT fall clear={h2.rc(0,2):#06x}"


# ---------------------------------------------------------------------------
# Promise 4a: ISA — ALU, LDI, Control Flow, Branches, CSR_R/W
# ---------------------------------------------------------------------------

def test_p4a_isa_alu_ldi_ctrl():
    h = Host()

    # Helper to emit: store R[reg] into PKT_MEM at [R3++], and also pack Z,N,C flags!
    # We'll test flags using Bcc instructions that set bits in R2.
    def emit_read_flags_to_r2(prog):
        # Sets R2 = (Z<<0) | (C<<1) | (N<<2) without clobbering R0, R1, R3
        # Careful: LDI updates Z, N (not C!), so check Z, N first or via branches!
        # Use a fixed-offset sequence:
        #   0: Bcc !Z, +2 -> skip next
        #   1: ... wait, we can't use LDI before checking N!
        # Instead, use CALL to a tiny flag-reader subroutine!
        pass

    # Program 1: Comprehensive ALU + LDI + flags test, storing results to Packet SRAM
    # Subroutine at addr 400: pack_flags -> returns R2 = {13'b0, N, C, Z} (clobbers R2 only, preserves R0,R1,R3!)
    # Wait: LDI/ORI clobber Z, N! So test N, Z, C via nested branches BEFORE touching R2!
    # Tree of 8 leaves for (Z, C, N):
    #   400: Bcc Z (0), +4 -> 404 (Z=1)
    #   401: Bcc C (2), +1 -> 402 (Z=0,C=1) else? Wait: Bcc +1 jumps to 402 which is next! Use +2!
    # Let's build a clean exact 8-way branch tree at addr 400:
    sub = []
    def a(inst):
        sub.append(inst)
    # 400: if Z goto 408
    a(i_bcc(0, 8))          # 400
    # Z=0: 401: if C goto 405
    a(i_bcc(2, 4))          # 401
    # Z=0, C=0: 402: if N goto 404
    a(i_bcc(4, 2))          # 402
    a(i_ldi(2, 0, 0)); a(i_sys(0))  # 403, 404? Wait: 402+2=404! Let's pad carefully!
    sub.clear()
    # 400..431: each leaf is 2 instructions (LDI R2, val; RET)
    # 400: Bcc Z -> +10 (410)
    # 401: Bcc C -> +5  (406)
    # 402: Bcc N -> +2  (404)
    # 403: JMP 420 (Z=0,C=0,N=0 -> 0)
    # 404: JMP 422 (Z=0,C=0,N=1 -> 4)
    # 405: NOP
    # 406: Bcc N -> +2  (408)
    # 407: JMP 424 (Z=0,C=1,N=0 -> 2)
    # 408: JMP 426 (Z=0,C=1,N=1 -> 6)
    # 409: NOP
    # 410: Bcc C -> +5  (415)
    # 411: Bcc N -> +2  (413)
    # 412: JMP 428 (Z=1,C=0,N=0 -> 1)
    # 413: JMP 430 (Z=1,C=0,N=1 -> 5)
    # 414: NOP
    # 415: Bcc N -> +2  (417)
    # 416: JMP 432 (Z=1,C=1,N=0 -> 3)
    # 417: JMP 434 (Z=1,C=1,N=1 -> 7)
    # 418: NOP; 419: NOP
    # 420..435: 8 leaves
    sub = [
        i_bcc(0, 10), i_bcc(2, 5), i_bcc(4, 2), i_jmp(420), i_jmp(422), i_sys(2),
        i_bcc(4, 2), i_jmp(424), i_jmp(426), i_sys(2),
        i_bcc(2, 5), i_bcc(4, 2), i_jmp(428), i_jmp(430), i_sys(2),
        i_bcc(4, 2), i_jmp(432), i_jmp(434), i_sys(2), i_sys(2),
        i_ldi(2, 0, 0), i_sys(0),
        i_ldi(2, 0, 4), i_sys(0),
        i_ldi(2, 0, 2), i_sys(0),
        i_ldi(2, 0, 6), i_sys(0),
        i_ldi(2, 0, 1), i_sys(0),
        i_ldi(2, 0, 5), i_sys(0),
        i_ldi(2, 0, 3), i_sys(0),
        i_ldi(2, 0, 7), i_sys(0),
    ]
    h.load_imem(0, sub, start=400)

    prog = []
    expected = []

    def rec(val_reg, exp_val, exp_flags):
        prog.append(i_call(400))          # R2 = {N, C, Z}
        prog.append(i_pkt(1, 1, val_reg, 3))
        prog.append(i_pkt(1, 1, 2, 3))
        expected.extend([exp_val & 0xFFFF, exp_flags])

    prog.append(i_ldi(3, 0, 0))  # R3 = pkt_addr = 0

    # LDI hi=0, 1, 2, 3
    prog.append(i_ldi(0, 0, 0x00)); rec(0, 0x0000, 0b001)  # Z=1, C=0, N=0
    prog.append(i_ldi(0, 0, 0x5A)); rec(0, 0x005A, 0b000)
    prog.append(i_ldi(0, 1, 0xA5)); rec(0, 0xA55A, 0b100)  # N=1
    prog.append(i_ldi(0, 2, 0x34)); rec(0, 0xFF34, 0b100)  # {FF, 34}
    prog.append(i_ldi(0, 3, 0xCC)); rec(0, 0x0000, 0b011)  # 0xFF34+0xCC=0x10000 -> Z=1, C=1, N=0
    prog.append(i_ldi(0, 3, 0x05)); rec(0, 0x0005, 0b000)  # C cleared to 0!

    # ADD (carry=0 and carry=1)
    prog += i_load16(0, 0x8000) + i_load16(1, 0x8000)
    prog.append(i_alu(0, 1, 1)); rec(0, 0x0000, 0b011)  # C=1, Z=1
    # MOV preserves C=1!
    prog += i_load16(1, 0x8001)  # LDI hi=0/1 leaves C=1!
    prog.append(i_alu(0, 1, 0)); rec(0, 0x8001, 0b110)  # N=1, C=1 preserved!

    # SUB (a>b, a==b, a<b)
    prog += i_load16(0, 0x0010) + i_load16(1, 0x0005)
    prog.append(i_alu(0, 1, 2)); rec(0, 0x000B, 0b010)  # C=1 (no borrow)
    prog += i_load16(0, 0x1234) + i_load16(1, 0x1234)
    prog.append(i_alu(0, 1, 2)); rec(0, 0x0000, 0b011)  # C=1, Z=1
    prog += i_load16(0, 0x0000) + i_load16(1, 0x0001)
    prog.append(i_alu(0, 1, 2)); rec(0, 0xFFFF, 0b100)  # C=0, N=1

    # AND, OR, XOR, NOT (all preserve C=0)
    prog += i_load16(0, 0xF0A5) + i_load16(1, 0x0FF0)
    prog.append(i_alu(0, 1, 3)); rec(0, 0x00A0, 0b000)  # AND
    prog.append(i_alu(0, 1, 4)); rec(0, 0x0FF0, 0b000)  # OR
    prog.append(i_alu(0, 1, 5)); rec(0, 0x0000, 0b001)  # XOR -> 0
    prog.append(i_alu(0, 1, 6)); rec(0, 0xF00F, 0b100)  # NOT -> N=1

    # CMP (updates Z, C, N; rd unchanged!)
    prog += i_load16(0, 0x0005) + i_load16(1, 0x0005)
    prog.append(i_alu(0, 1, 7)); rec(0, 0x0005, 0b011)  # eq: C=1, Z=1, R0 untouched
    prog += i_load16(1, 0x0006)
    prog.append(i_alu(0, 1, 7)); rec(0, 0x0005, 0b100)  # lt: C=0, N=1

    # SHL (imm4 != 0, imm4 == 0 with rs[3:0] > 0, imm4 == 0 with rs[3:0] == 0 preserving C!)
    prog += i_load16(0, 0x8001)
    prog.append(i_alu(0, 0, 8, 1)); rec(0, 0x0002, 0b010)  # C=1 (bit 15 shifted out!)
    prog += i_load16(1, 0x00F0)  # rs[3:0] == 0, upper bits non-zero!
    prog.append(i_alu(0, 1, 8, 0)); rec(0, 0x0002, 0b010)  # sh==0 -> rd and C=1 unchanged!
    prog += i_load16(1, 0x00F4)  # rs[3:0] == 4
    prog.append(i_alu(0, 1, 8, 0)); rec(0, 0x0020, 0b000)  # C=0 (bit 12 was 0)

    # SHR (imm4 != 0, imm4 == 0 with rs[3:0] > 0, imm4 == 0 with rs[3:0] == 0 preserving C!)
    prog += i_load16(0, 0x8005)
    prog.append(i_alu(0, 0, 9, 1)); rec(0, 0x4002, 0b010)  # logical right shift, C=1 (bit 0)
    prog += i_load16(1, 0x00F0)  # sh == 0
    prog.append(i_alu(0, 1, 9, 0)); rec(0, 0x4002, 0b010)  # C=1 preserved!
    prog += i_load16(1, 0x00F2)  # sh == 2
    prog.append(i_alu(0, 1, 9, 0)); rec(0, 0x1000, 0b100 & 0 | 0b010)  # wait: bit 1 of 0x4002 is 1 -> C=1!

    # ADDI, SUBI, ANDI, ORI
    prog += i_load16(0, 0xFFF8)
    prog.append(i_alu(0, 0, 0xA, 0xF)); rec(0, 0x0007, 0b010)  # carry=1
    prog.append(i_alu(0, 0, 0xB, 0x7)); rec(0, 0x0000, 0b011)  # 7-7=0, C=1, Z=1
    prog.append(i_alu(0, 0, 0xB, 0x1)); rec(0, 0xFFFF, 0b100)  # 0-1=FFFF, C=0, N=1
    prog.append(i_alu(0, 0, 0xC, 0xA)); rec(0, 0x000A, 0b000)  # ANDI clears upper 12 bits!
    prog.append(i_alu(0, 0, 0xD, 0x5)); rec(0, 0x000F, 0b000)  # ORI

    # SWP: imm4[0]==0 byte-swap, imm4[0]==1 bit-reverse
    prog += i_load16(1, 0x1284)
    prog.append(i_alu(0, 1, 0xF, 0)); rec(0, 0x8412, 0b100)
    prog.append(i_alu(0, 1, 0xF, 1)); rec(0, bitrev16(0x1284), 0b000)

    # CSR_W (imm_en=0 and imm_en=1) and CSR_R (updates Z, N)
    prog.append(i_csrw(0, 1, 14, 0x0))  # DL = 0
    prog.append(i_csrr(0, 14)); rec(0, 0x0000, 0b001)  # Z=1, N=0
    prog += i_load16(1, 0x8123)
    prog.append(i_csrw(1, 0, 14, 0))    # DL = 0x8123
    prog.append(i_csrr(0, 14)); rec(0, 0x8123, 0b100)  # N=1

    # CRCSTEP leaves rd and flags unchanged!
    prog.append(i_csrw(0, 1, 8, 0x7))   # CRC_POLY_LO = 7
    prog.append(i_csrw(0, 1, 10, 0x0))  # CRC_LO = 0
    prog += i_load16(0, 0x0000)         # sets Z=1, N=0
    prog += i_load16(1, 0x0001)         # wait: sets Z=0! Let's load R1 first then R0=0
    prog.pop(); prog.pop(); prog.pop(); prog.pop()
    prog += i_load16(1, 0x0001)
    prog += i_load16(0, 0x0000)         # Z=1, C=0, N=0
    prog.append(i_alu(0, 1, 0xE, 0))    # CRCSTEP R1 -> R0 stays 0, Z stays 1!
    rec(0, 0x0000, 0b001)

    prog.append(i_sys(1))  # HALT
    assert len(prog) < 390, f"prog too long: {len(prog)}"
    h.load_imem(0, prog, start=0)
    h.run_and_wait_halt(0x01, step_idle=80)
    got = h.r(2, 0, count=len(expected))
    for idx in range(0, len(expected), 2):
        assert got[idx] == expected[idx], f"ALU/LDI case {idx//2} val={got[idx]:#06x}, expected {expected[idx]:#06x}"
        assert got[idx + 1] == expected[idx + 1], f"ALU/LDI case {idx//2} flags={got[idx+1]:#05b}, expected {expected[idx+1]:#05b}"

    # Program 2: 4-deep nested CALL/RET, DJNZ (including 0->0xFFFF!), Bcc all 8 conds + 9-bit wrap, BPIN all 4 pins
    h.wg(1, 0x01)  # reset lane 0
    h.idle(2)
    h.wc(0, 0, 0x3210)  # P0..P3 = uio0..3
    h.uio_in = 0b1010   # P0=0, P1=1, P2=0, P3=1
    h.idle(4)

    # 4-deep CALL/RET at addrs 100..130, adding 1, 2, 4, 8 to R0
    h.load_imem(0, [i_alu(0, 0, 0xA, 1), i_call(104), i_sys(0)], start=100)
    h.load_imem(0, [i_alu(0, 0, 0xA, 2), i_call(108), i_sys(0)], start=104)
    h.load_imem(0, [i_alu(0, 0, 0xA, 4), i_call(112), i_sys(0)], start=108)
    h.load_imem(0, [i_alu(0, 0, 0xA, 8), i_sys(0)], start=112)

    # Wrap-around Bcc test near addr 510: 511: Bcc !Z, +56 -> (511+56)&511 = 55!
    h.load_imem(0, [i_ldi(1, 0, 1), i_bcc(1, 56)], start=510)

    p2 = [
        # 0: 4-deep nested CALL/RET
        i_ldi(0, 0, 0),
        i_call(100),              # R0 = 15
        # 2: DJNZ normal loop: R1 = 3 -> loops 3 times, adds 10 each time -> R0 = 45, R1 = 0
        i_ldi(1, 0, 3),
        i_alu(0, 0, 0xA, 10),     # addr 3
        i_djnz(1, 3),             # addr 4: branches to 3 while next!=0
        # 5: DJNZ from 0 -> 0xFFFF MUST branch!
        i_djnz(1, 7),             # addr 5: R1=0 -> 0xFFFF != 0, branches to 7 (skips 6)
        i_alu(0, 0, 0xA, 15),     # addr 6: must be skipped!
        # 7: Verify R1 == 0xFFFF by adding 1 -> 0
        i_alu(1, 0, 0xA, 1),      # R1 = 0, Z=1, C=1
        # 8..13: Bcc conds 0..5 (!Z not taken, Z taken, !C not taken, C taken, N not taken, !N taken)
        i_bcc(1, 2),              # 8: !Z not taken
        i_bcc(0, 2),              # 9: Z taken -> 11
        i_alu(0, 0, 0xA, 15),     # 10: skipped
        i_bcc(3, 2),              # 11: !C not taken
        i_bcc(2, 2),              # 12: C taken -> 14
        i_alu(0, 0, 0xA, 15),     # 13: skipped
        i_bcc(4, 2),              # 14: N not taken
        i_bcc(5, 2),              # 15: !N taken -> 17
        i_alu(0, 0, 0xA, 15),     # 16: skipped
        # 17: Bcc cond 6 (!RX_EMPTY): currently empty -> not taken; push 1 word to RX_FIFO -> taken!
        i_bcc(6, 2),              # 17: not taken
        i_csrw(0, 1, 13, 1),      # 18: push 1 to RX_FIFO
        i_bcc(6, 2),              # 19: taken -> 21
        i_alu(0, 0, 0xA, 15),     # 20: skipped
        # 21: Bcc cond 7 (!TX_FULL): currently not full -> taken; fill 4 words -> not taken!
        i_bcc(7, 2),              # 21: taken -> 23
        i_alu(0, 0, 0xA, 15),     # 22: skipped
        i_csrw(0, 1, 12, 1),      # 23
        i_csrw(0, 1, 12, 2),      # 24
        i_csrw(0, 1, 12, 3),      # 25
        i_csrw(0, 1, 12, 4),      # 26: TX_FULL now!
        i_bcc(7, 2),              # 27: not taken!
        i_alu(0, 0, 0xA, 1),      # 28: R0 = 46!
        # 29..40: BPIN all 4 pins (uio_in = 0b1010 -> P0=0, P1=1, P2=0, P3=1)
        i_bpin(0, 1, 53),         # 29: not taken
        i_bpin(0, 0, 32),         # 30: taken -> 32
        i_jmp(53),                # 31: skipped
        i_bpin(1, 0, 53),         # 32: not taken
        i_bpin(1, 1, 35),         # 33: taken -> 35
        i_jmp(53),                # 34: skipped
        i_bpin(2, 1, 53),         # 35: not taken
        i_bpin(2, 0, 38),         # 36: taken -> 38
        i_jmp(53),                # 37: skipped
        i_bpin(3, 0, 53),         # 38: not taken
        i_bpin(3, 1, 41),         # 39: taken -> 41
        i_jmp(53),                # 40: skipped
        # 41: Backward Bcc test (off9 = -1 & 0x1FF = 511)
        i_ldi(1, 0, 2),           # 41
        i_alu(1, 0, 0xB, 1),      # 42: R1--
        i_bcc(1, (-1) & 0x1FF),   # 43: if !Z jump to 42!
        # 44: Jump to 510 to test 9-bit wrap across 511 -> 55
        i_jmp(510),               # 44
    ]
    # Pad up to 53 (error trap) and 55 (success)
    while len(p2) < 53:
        p2.append(i_sys(2))
    p2.append(i_ldi(0, 0, 0xEE))  # 53: error
    p2.append(i_sys(1))           # 54: HALT
    p2.append(i_alu(0, 0, 0xA, 2))  # 55: R0 = 48!
    p2.append(i_csrw(0, 0, 14, 0))  # 56: DL = R0
    p2.append(i_sys(1))             # 57: HALT (PC becomes 58!)

    h.load_imem(0, p2, start=0)
    h.run_and_wait_halt(0x01, step_idle=60)
    assert h.rc(0, 14) == 48, f"ctrl flow test R0={h.rc(0,14)}, expected 48"
    assert h.rg(4) == 58, f"PC after HALT={h.rg(4)}, expected 58"


# ---------------------------------------------------------------------------
# Promise 4b: TIME/DL, WAITDL, PIN/PIN.AT, WAIT_EV, BSTAT
# ---------------------------------------------------------------------------

def test_p4b_time_pin_waitev_bstat():
    h = Host()

    # 1. TIME, SETDL (imm/reg), ADDDL (imm/reg), SYNCDL, SUBDL, WAITDL (future, wrap, exact, past/LATE)
    h.wg(8, 0xFFC0)  # set TIME near 0xFFFF so WAITDL wraps across 0xFFFF -> 0x0000!
    prog = [
        i_ldi(3, 0, 0),            # 0: pkt addr = 0
        i_time(0, 1, 90),          # 1: SETDL imm8=90 -> DL = TIME + 90 (wraps past 0xFFFF!)
        i_csrr(1, 14),             # 2: R1 = DL
        i_time(0, 3, 0),           # 3: WAITDL (waits ~88 cycles, crosses 0xFFFF->0x0000, LATE stays 0!)
        i_time(0, 0, 0),           # 4: TIME R0 -> must equal DL + 1!
        i_alu(0, 1, 2),            # 5: R0 = TIME - DL -> must be 1!
        i_pkt(1, 1, 0, 3),         # 6: store [0] = 1
        i_csrr(0, 6),              # 7: PHY_CTRL_STAT (LATE bit 12 must be 0!)
        i_pkt(1, 1, 0, 3),         # 8: store [1]
        # Exact deadline: SETDL imm8=1 then immediately WAITDL -> diff==0 on first cycle, LATE stays 0!
        i_time(0, 1, 1),           # 9: DL = T + 1
        i_time(0, 3, 0),           # 10: WAITDL at T+1 -> diff==0 -> immediate, LATE=0!
        i_time(2, 3, 0),           # 11: SUBDL -> R0 = (T+2) - (T+1) = 1!
        i_pkt(1, 1, 0, 3),         # 12: store [2] = 1
        i_csrr(0, 6),              # 13: LATE still 0!
        i_pkt(1, 1, 0, 3),         # 14: store [3]
        # ADDDL imm8 and reg, SETDL reg
        i_ldi(1, 0, 20),           # 15
        i_time(1, 1, 0),           # 16: SETDL R1 -> DL = 20
        i_time(0, 2, 15),          # 17: ADDDL imm8=15 -> DL = 35
        i_time(1, 2, 0),           # 18: ADDDL R1 -> DL = 55
        i_csrr(0, 14),             # 19: R0 = 55
        i_pkt(1, 1, 0, 3),         # 20: store [4] = 55
        # Strictly past deadline: SYNCDL then WAITDL -> diff==1 -> sets LATE=1!
        i_time(1, 3, 0),           # 21: SYNCDL (DL = T)
        i_time(0, 3, 0),           # 22: WAITDL at T+1 -> LATE=1!
        i_csrr(0, 6),              # 23: LATE bit 12 must be 1!
        i_pkt(1, 1, 0, 3),         # 24: store [5]
        i_sys(1),                  # 25: HALT
    ]
    h.load_imem(0, prog)
    h.run_and_wait_halt(0x01, step_idle=60)
    res = h.r(2, 0, count=6)
    assert res[0] == 1, f"WAITDL wrap delta={res[0]}, expected 1"
    assert (res[1] & (1 << 12)) == 0, f"WAITDL future set LATE: {res[1]:#x}"
    assert res[2] == 1, f"SUBDL after exact WAITDL={res[2]}, expected 1"
    assert (res[3] & (1 << 12)) == 0, f"WAITDL exact (diff=0) set LATE: {res[3]:#x}"
    assert res[4] == 55, f"SETDL/ADDDL={res[4]}, expected 55"
    assert (res[5] & (1 << 12)) != 0, f"WAITDL past did not set LATE: {res[5]:#x}"

    # 2. PIN and PIN.AT all pmodes (00 pp/od, 01 oe, 10 bitbang pp/od + shift, 11 masked read)
    h.wg(1, 0x01)
    h.wc(0, 0, 0x3210)  # P0..P3 = uio0..3
    h.uio_in = 0b1010   # P3=1, P2=0, P1=1, P0=0
    h.idle(4)
    prog_pin = [
        i_ldi(3, 0, 0),
        # pmode=00, is_oe=0 (push-pull): mask=0b0101, val=0b0101 -> oe=0101, val=0101
        i_pin(0, 0, 0, 0b0101, 0b0101),
        i_csrr(0, 1), i_pkt(1, 1, 0, 3),  # [0] = 0x55
        # pmode=00, is_oe=1 (open-drain): mask=0b1111, val=0b0101 -> P0,P2 val=1->oe=0; P1,P3 val=0->oe=1,val=0
        i_pin(0, 1, 0, 0b1111, 0b0101),
        i_csrr(0, 1), i_pkt(1, 1, 0, 3),  # [1] = oe=1010(A), val=0101(5) -> 0xA5
        # pmode=01 (direct OE): mask=0b0011, val=0b0001 -> P0 oe=1, P1 oe=0, val unchanged!
        i_pin(0, 0, 1, 0b0011, 0b0001),
        i_csrr(0, 1), i_pkt(1, 1, 0, 3),  # [2] = oe=1001(9), val=0101(5) -> 0x95
        # pmode=10 (bit-bang P0 from R1[0]): R1 = 0b1010
        i_ldi(1, 0, 0b1010),
        # is_oe=0 (pp), mask[0]=1 (shift): bit0=0 -> P0 oe=1,val=0, R1->0b101
        i_pin(0, 0, 2, 0b0001, 1),
        i_csrr(0, 1), i_pkt(1, 1, 0, 3),  # [3] = oe=1001, val=0100 -> 0x94
        i_pkt(1, 1, 1, 3),                # [4] = R1 = 5
        # is_oe=1 (od), mask[0]=0 (no shift): bit0=1 -> P0 oe=0, val=0, R1 stays 5
        i_pin(0, 1, 2, 0b0000, 1),
        i_csrr(0, 1), i_pkt(1, 1, 0, 3),  # [5] = oe=1000, val=0100 -> 0x84
        i_pkt(1, 1, 1, 3),                # [6] = R1 = 5
        # pmode=11 (masked pin read of uio_in=0b1010 with mask=0b1100 -> 0b1000 = 8)
        i_pin(0, 0, 3, 0b1100, 2),        # R2 = 8, Z=0, N=0
        i_pkt(1, 1, 2, 3),                # [7] = 8
        # pmode=11 with mask=0b0101 -> 0b0000 -> Z=1
        i_pin(0, 0, 3, 0b0101, 2),
        i_bcc(0, 2), i_ldi(2, 0, 99),     # if Z=1 skips LDI 99
        i_pkt(1, 1, 2, 3),                # [8] = 0
        # PIN.AT (at_dl=1): future deadline, must wait until DL without setting LATE
        i_time(0, 1, 12),                 # DL = T + 12
        i_csrr(1, 14),
        i_pin(1, 0, 0, 0b0001, 0b0001),   # waits until DL
        i_time(0, 0, 0),
        i_alu(0, 1, 2),                   # TIME - DL == 1
        i_pkt(1, 1, 0, 3),                # [9] = 1
        i_csrr(0, 6), i_pkt(1, 1, 0, 3),  # [10]: LATE == 0
        # PIN.AT past deadline -> sets LATE=1
        i_time(1, 3, 0),                  # SYNCDL
        i_pin(1, 0, 0, 0b0001, 0b0000),   # past -> LATE=1
        i_csrr(0, 6), i_pkt(1, 1, 0, 3),  # [11]: LATE == 1
        i_sys(1),
    ]
    h.load_imem(0, prog_pin)
    h.run_and_wait_halt(0x01, step_idle=40)
    r = h.r(2, 0, count=12)
    assert r[:10] == [0x55, 0xA5, 0x95, 0x94, 5, 0x84, 5, 8, 0, 1], f"PIN results={r[:10]}"
    assert (r[10] & (1 << 12)) == 0, f"PIN.AT future set LATE: {r[10]:#x}"
    assert (r[11] & (1 << 12)) != 0, f"PIN.AT past did not set LATE: {r[11]:#x}"

    # 3. WAIT_EV (timeout, STAMP, opt[1] DL update, pin pol/edge/any-edge, SE0, FIFO, trig_flag, always-1) & BSTAT all 8 flags
    h.wg(1, 0x01)
    h.wc(0, 0, 0x3210)  # P0..P3 = uio0..3
    h.uio_in = 0x03     # P0=1, P1=1, P2=0, P3=0
    h.idle(4)
    prog_ev = [
        i_ldi(3, 0, 0),
        # Test timeout on src=11 (trig_flag=0): to_en=1, opt[1]=1 (DL<=TIME)
        i_time(0, 1, 10),           # DL = T + 10
        i_waitev(1, 0, 11, 2),      # wait trig_flag w/ timeout & DL<=TIME -> wakes by timeout, Z=1, LATE=0!
        i_ldi(1, 0, 0),             # wait: LDI clobbers Z! Check Z BEFORE LDI!
    ]
    prog_ev = [
        i_ldi(3, 0, 0),
        i_time(0, 1, 10),
        i_waitev(1, 0, 11, 2),      # timeout! Z=1, STAMP=TIME, DL=TIME, LATE=0
        i_bcc(0, 2), i_jmp(100),    # must take Z=1 -> skip error
        i_time(3, 3, 0),            # GETSTAMP -> R0 = STAMP
        i_csrr(1, 14),              # R1 = DL (must equal STAMP because opt[1]=1!)
        i_alu(0, 1, 2),             # R0 = STAMP - DL == 0
        i_pkt(1, 1, 0, 3),          # [0] = 0
        i_csrr(0, 6), i_pkt(1, 1, 0, 3),  # [1]: LATE must still be 0!
        # src=13, 14, 15 always 1 -> wake immediately with Z=0, opt[1]=0 preserves DL
        i_csrw(0, 1, 14, 0xA),      # DL = 0xA
        i_waitev(0, 0, 13, 0),      # Z=0
        i_bcc(1, 2), i_jmp(100),    # must take !Z
        i_waitev(0, 0, 14, 0),
        i_bcc(1, 2), i_jmp(100),
        i_waitev(0, 0, 15, 0),
        i_bcc(1, 2), i_jmp(100),
        i_csrr(0, 14), i_pkt(1, 1, 0, 3),  # [2] = 0xA (DL preserved!)
        # Simultaneous ev_hit=1 and deadline_reached=1 -> Z MUST be 0!
        i_time(1, 3, 0),            # SYNCDL (already reached on next cycle)
        i_waitev(1, 0, 15, 0),      # ev_hit=1 & deadline_reached=1 -> Z=0!
        i_bcc(1, 2), i_jmp(100),
        # src=0 pol=01 (P0 high -> hit), src=2 pol=00 (P2 low -> hit), src=6 (!TX_FULL -> hit), src=7 (!TX_BUSY -> hit)
        i_waitev(0, 1, 0, 0),
        i_waitev(0, 0, 2, 0),
        i_waitev(0, 0, 6, 0),
        i_waitev(0, 0, 7, 0),
        # Wait for external pin rising edge on P2 (src=2, pol=10)
        i_waitev(0, 2, 2, 0),
        # Wait for external pin falling edge on P2 (src=2, pol=11)
        i_waitev(0, 3, 2, 0),
        # Wait for any edge on P3 (src=3, opt[0]=1) twice (rise then fall)
        i_waitev(0, 0, 3, 1),
        i_waitev(0, 0, 3, 1),
        # Wait for SE0 (src=4: P0==0 && P1==0)
        i_waitev(0, 0, 4, 0),
        # Wait for !RX_EMPTY (src=5) and composite (src=12)
        i_waitev(0, 0, 5, 0),
        i_waitev(0, 0, 12, 0),
        # Wait for trig_flag (src=11), then verify trig_flag was cleared via BSTAT 7 (must NOT branch!)
        i_waitev(0, 0, 11, 0),
        i_bstat(7, 100),            # trig_flag must be 0 now!
        # Now wait for a second trig_flag via polling BSTAT 7 (branch taken -> clears trig_flag!)
        # addr_poll:
    ]
    poll_addr = len(prog_ev)
    prog_ev += [
        i_bstat(7, poll_addr + 2),
        i_jmp(poll_addr),
        i_bstat(7, 100),            # must NOT branch second time (BSTAT 7 cleared trig_flag!)
        # BSTAT 6 (deadline_reached): future -> not taken; SYNCDL -> taken!
        i_time(0, 1, 50),
        i_bstat(6, 100),            # future -> not taken
        i_time(1, 3, 0),            # SYNCDL -> reached!
        i_bstat(6, len(prog_ev) + 8),  # taken!
        i_jmp(100),
        # BSTAT 5 (TX_BUSY): empty -> not taken; push 1 -> taken!
        i_bstat(5, 100),
        i_csrw(0, 1, 12, 1),
        i_bstat(5, len(prog_ev) + 12),
        i_jmp(100),
        # BSTAT 0 (LATE): currently 0 -> not taken; WAITDL past -> LATE=1 -> taken!
        i_bstat(0, 100),
        i_time(1, 3, 0),
        i_time(0, 3, 0),            # sets LATE=1
        i_bstat(0, len(prog_ev) + 17),
        i_jmp(100),
        i_ldi(0, 0, 0x77),
        i_pkt(1, 1, 0, 3),          # [3] = 0x77 (all passed!)
        i_sys(1),
    ]
    while len(prog_ev) < 100:
        prog_ev.append(i_sys(2))
    prog_ev += [i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1)]  # 100: error trap

    h.load_imem(0, prog_ev)
    h.wg(0, 0x01)
    h.idle(30)
    # Drive P2 rise, then P2 fall
    h.uio_in = 0x07; h.idle(8)
    h.uio_in = 0x03; h.idle(8)
    # Drive P3 rise, then P3 fall (any edge x2)
    h.uio_in = 0x0B; h.idle(8)
    h.uio_in = 0x03; h.idle(8)
    # Drive SE0 (P0=0, P1=0)
    h.uio_in = 0x00; h.idle(8)
    # Push RX_FIFO word for src=5 & src=12
    h.wc(0, 13, 0x5555); h.idle(8)
    # Pulse TRIG_FORCE twice (1st for WAIT_EV src=11, 2nd for BSTAT 7)
    h.wg(0xB, 0x01); h.idle(12)
    h.wg(0xB, 0x01); h.idle(40)
    assert (h.rg(0) & 1) == 0, f"WAIT_EV/BSTAT lane did not halt, PC={h.rg(4)}"
    ev_res = h.r(2, 0, count=4)
    assert ev_res[0] == 0, f"WAIT_EV STAMP!=DL: {ev_res[0]}"
    assert (ev_res[1] & (1 << 12)) == 0, f"WAIT_EV timeout set LATE: {ev_res[1]:#x}"
    assert ev_res[2] == 0x000A, f"WAIT_EV opt[1]=0 clobbered DL: {ev_res[2]:#x}"
    assert ev_res[3] == 0x0077, f"WAIT_EV/BSTAT hit error trap: {ev_res[3]:#x}"


# ---------------------------------------------------------------------------
# Promise 4c: PKT_MEM Arbitration, FIFO PUSH/POP, TRIG, SEND, Hardware Pipes
# ---------------------------------------------------------------------------

def test_p4c_pkt_fifo_pipe_router():
    h = Host()

    # 1. PKT_MEM write (1-cycle), read (2-cycle, Z/N), auto_inc=0/1, addr_r==rd edge case
    h.w(2, 10, [0x0000, 0x8123, 0x4567])
    prog_pkt = [
        i_ldi(1, 0, 10),
        # Read [10]=0x0000 into R0 with auto_inc=1 -> R1 becomes 11, Z=1, N=0
        i_pkt(0, 1, 0, 1),
        i_bcc(0, 2), i_jmp(40),     # must take Z=1
        # Read [11]=0x8123 into R0 with auto_inc=1 -> R1 becomes 12, Z=0, N=1
        i_pkt(0, 1, 0, 1),
        i_bcc(4, 2), i_jmp(40),     # must take N=1
        # Read [12]=0x4567 into R1 (addr_r == rd!) with auto_inc=1 -> R1 MUST become 0x4567, NOT 13!
        i_pkt(0, 1, 1, 1),
        # Write R1 (0x4567) to [20] with auto_inc=0, then R0 (0x8123) to [21]
        i_ldi(2, 0, 20),
        i_pkt(1, 0, 1, 2),          # [20] = 0x4567, R2 stays 20!
        i_alu(2, 0, 0xA, 1),        # R2 = 21
        i_pkt(1, 0, 0, 2),          # [21] = 0x8123
        # Measure exact cycle count of uncontested write (1 cycle) vs read (2 cycles)
        i_ldi(2, 0, 22),            # use address 22 so [21] is preserved
        i_time(0, 0, 0),            # T0
        i_pkt(1, 0, 1, 2),          # write at T0+1 (1 cycle) to [22]
        i_time(3, 0, 0),            # T0+2 -> delta = 2
        i_alu(3, 0, 2),             # R3 = 2
        i_pkt(1, 0, 3, 2),          # [22] = 2 (R2 stays 22, already initialized)
        i_time(0, 0, 0),            # T1
        i_pkt(0, 1, 1, 2),          # read [22] at T1+1 (2 cycles: T1+1, T1+2), auto_inc -> R2 = 23
        i_time(3, 0, 0),            # T1+3 -> delta = 3
        i_alu(3, 0, 2),             # R3 = 3
        i_pkt(1, 1, 3, 2),          # [23] = 3
        i_sys(1),
    ]
    while len(prog_pkt) < 40:
        prog_pkt.append(i_sys(2))
    prog_pkt += [i_ldi(0, 0, 0xEE), i_ldi(2, 0, 20), i_pkt(1, 0, 0, 2), i_sys(1)]
    h.load_imem(0, prog_pkt)
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 20, count=4) == [0x4567, 0x8123, 2, 3], f"PKT_MEM single-lane failed: {h.r(2, 20, count=4)}"

    # 2. 4-lane simultaneous PKT_MEM round-robin arbitration!
    # Fresh chip so rr_ptr == 0
    h = Host()
    for lane in range(4):
        p = [
            i_ldi(0, 0, 0x10 + lane),
            i_ldi(1, 0, lane),
            i_pkt(1, 0, 0, 1),      # all 4 request on exact same cycle!
            i_time(2, 0, 0),        # record completion TIME
            i_csrw(2, 0, 14, 0),    # save in DL_REG
            i_sys(1),
        ]
        h.load_imem(lane, p)
    h.run_and_wait_halt(0x0F, step_idle=30)
    times = [h.rc(l, 14) for l in range(4)]
    assert [t - times[0] for t in times] == [0, 1, 2, 3], f"RR order 0,1,2,3 failed: {times}"
    assert h.r(2, 0, count=4) == [0x10, 0x11, 0x12, 0x13]

    # Now rr_ptr wrapped to 0. Let lanes 0,1,2 request -> rr_ptr becomes 3!
    # Then lanes 0 and 3 request simultaneously -> lane 3 MUST beat lane 0!
    h.wg(1, 0x0F)
    for lane in (0, 1, 2):
        h.load_imem(lane, [i_ldi(0, 0, 0x20 + lane), i_ldi(1, 0, 10 + lane), i_pkt(1, 0, 0, 1), i_sys(1)])
    h.run_and_wait_halt(0x07, step_idle=20)
    # Now rr_ptr == 3! Start lanes 0 and 3 simultaneously:
    h.wg(1, 0x09)
    for lane in (0, 3):
        h.load_imem(lane, [i_ldi(0, 0, 0x30 + lane), i_ldi(1, 0, 20 + lane), i_pkt(1, 0, 0, 1), i_time(2, 0, 0), i_csrw(2, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x09, step_idle=20)
    t0, t3 = h.rc(0, 14), h.rc(3, 14)
    assert ((t0 - t3) & 0xFFFF) == 1, f"RR rotation failed (expected L3 before L0): t3={t3}, t0={t0}"

    # Test PKT_MEM read contention (2-cycle ack holds Port B arbiter during read-response!)
    h.wg(1, 0x03)
    h.w(2, 30, [0xBEEF, 0xCAFE])
    for lane in (0, 1):
        h.load_imem(lane, [
            i_ldi(1, 0, 30 + lane),
            i_pkt(0, 0, 0, 1),      # read [30+lane]
            i_time(2, 0, 0),
            i_csrw(0, 0, 10, 0),    # save read val in CRC_LO
            i_csrw(2, 0, 14, 0),    # save completion TIME in DL_REG
            i_sys(1),
        ])
    h.run_and_wait_halt(0x03, step_idle=25)
    assert h.rc(0, 10) == 0xBEEF and h.rc(1, 10) == 0xCAFE, "PKT_MEM concurrent read data mismatch"
    rd_dt = abs(((h.rc(1, 14) - h.rc(0, 14) + 0x8000) & 0xFFFF) - 0x8000)
    assert rd_dt == 2, f"PKT_MEM concurrent read delta={rd_dt}, expected 2 cycles"

    # 3. FIFO PUSH/POP (blocking & non-blocking), TRIG (imm6[1:0]), SEND (blocking, non-blocking, priority), Background Pipes!
    h = Host()
    # Test TRIG imm6[1:0] = 00, 01, 10, 11
    # Lane 0: TRIG tgt=1 imm6=0b00 (sets L1 trig_flag, NO L0 IRQ)
    h.load_imem(0, [i_fifo(2, 0, 1, 0b00), i_sys(2), i_jmp(1)])
    h.wg(0, 0x01); h.idle(10); h.wg(0, 0x00)
    assert ((h.rg(3) >> 8) & 1) == 0, "TRIG imm6=00 set IRQ"
    # Verify L1 got trig_flag via BSTAT 7
    h.load_imem(1, [i_bstat(7, 3), i_ldi(0, 0, 0xEE), i_sys(1), i_ldi(0, 0, 0x11), i_csrw(0, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x02, step_idle=20)
    assert h.rc(1, 14) == 0x11, "TRIG imm6=00 did not set target trig_flag"

    # Lane 0: TRIG tgt=1 imm6=0b11 (imm6[1]=1 suppresses trig_out, imm6[0]=1 sets L0 IRQ!)
    h.wg(1, 0x03); h.wg(3, 0x0F00)
    h.load_imem(0, [i_fifo(2, 0, 1, 0b11), i_jmp(1)])
    h.wg(0, 0x01); h.idle(10); h.wg(0, 0x00)
    assert ((h.rg(3) >> 8) & 1) == 1, "TRIG imm6=11 did not set L0 IRQ"
    h.load_imem(1, [i_bstat(7, 3), i_ldi(0, 0, 0x22), i_csrw(0, 0, 14, 0), i_sys(1), i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x02, step_idle=20)
    assert h.rc(1, 14) == 0x22, "TRIG imm6=11 wrongly set target trig_flag"

    # Background hardware pipe: L0.RX -> L1.TX, L1.RX -> L2.TX, L2.RX -> L3.TX, L3.RX -> L0.TX
    # Plus multi-source priority (L0 & L1 -> L2) and backpressure when L2.TX_FIFO full!
    h = Host()
    # PIPE_CFG: PIPE_DST[0]=1, PIPE_DST[1]=2, PIPE_DST[2]=3, PIPE_DST[3]=0 -> 0b00_11_10_01 = 0x39
    h.wg(2, 0x0039)
    for lane in range(4):
        h.wc(lane, 6, (1 << 7) | (1 << 6))  # PIPE_RX_EN=1, PIPE_TX_EN=1
    # Push 2 words into each lane's RX_FIFO -> should pipe to next lane's TX_FIFO!
    for lane in range(4):
        h.wc(lane, 13, 0x100 + lane)
        h.wc(lane, 13, 0x200 + lane)
    h.idle(12)
    for lane in range(4):
        assert ((h.rc(lane, 6) >> 13) & 7) == 0, f"lane {lane} RX_FIFO not drained by pipe"
        assert h.rc(lane, 12) == 2, f"lane {lane} TX_FIFO count={h.rc(lane,12)}, expected 2"

    # Backpressure: fill L2.TX_FIFO to 4 words, push 2 more into L1.RX_FIFO -> stays in L1.RX_FIFO until flushed!
    h.wc(2, 12, 0x300); h.wc(2, 12, 0x301)
    assert h.rc(2, 12) == 4
    h.wc(1, 13, 0x400); h.wc(1, 13, 0x401)
    h.idle(8)
    assert ((h.rc(1, 6) >> 13) & 7) == 2, "pipe dropped words despite dst TX_FIFO full"
    h.wc(2, 6, (1 << 7) | (1 << 6) | (1 << 3))  # TX_FLUSH on L2 -> drains 4 words, then pipe moves 2 words from L1!
    h.idle(8)
    assert ((h.rc(1, 6) >> 13) & 7) == 0, "pipe did not resume after TX_FLUSH"
    assert h.rc(2, 12) == 2, f"L2 TX_FIFO count after resume={h.rc(2,12)}, expected 2"

    # SEND priority: L0 & L1 simultaneously SEND blocking to L2 -> L0 wins cycle T, L1 wins cycle T+1
    # Also test SEND beats background pipe when L2 has 1 slot left!
    h = Host()
    h.wg(2, 0x0080)  # PIPE_DST[3] = 2 (bits 7:6 = 2)
    h.wc(2, 12, [0xA1, 0xA2, 0xA3])  # 3 words in L2.TX_FIFO -> 1 slot left!
    h.wc(3, 13, 0x3333)              # 1 word in L3.RX_FIFO ready to pipe to L2
    h.wc(3, 6, 1 << 7)               # PIPE_RX_EN[3] = 1
    # L2 enables PIPE_TX_EN[2]=1 on cycle 0; L0 executes SEND tgt=2 on cycle 1 (same cycle pipe is eligible!)
    h.load_imem(2, [i_ldi(0, 0, 1 << 6), i_csrw(0, 0, 6, 0), i_sys(1)])
    h.load_imem(0, [i_sys(2), i_ldi(0, 0, 0x77), i_fifo(3, 0, 2, 1), i_sys(1)])
    h.run_and_wait_halt(0x05, step_idle=20)
    assert h.rc(2, 12) == 4, "L2 TX_FIFO should be full"
    # L3.RX_FIFO must STILL hold 0x3333 because L0's SEND beat L3's background pipe!
    assert ((h.rc(3, 6) >> 13) & 7) == 1, "background pipe wrongly beat SEND!"

    # L0 & L1 simultaneous blocking SEND to L2 + non-blocking SEND drop + blocking PUSH/POP
    h = Host()
    h.load_imem(0, [i_ldi(0, 0, 0x11), i_fifo(3, 0, 2, 1), i_time(1, 0, 0), i_csrw(1, 0, 14, 0), i_sys(1)])
    h.load_imem(1, [i_ldi(0, 0, 0x22), i_fifo(3, 0, 2, 1), i_time(1, 0, 0), i_csrw(1, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x03, step_idle=20)
    t0, t1 = h.rc(0, 14), h.rc(1, 14)
    assert ((t1 - t0) & 0xFFFF) == 1, f"SEND tie-break failed (expected L0 before L1): t0={t0}, t1={t1}"
    assert h.rc(2, 12) == 2
    # Non-blocking POP on empty returns 0 (Z=1, N=0); blocking POP stalls until pushed; blocking PUSH stalls until flushed
    h.wg(1, 0x01)
    h.load_imem(0, [
        i_ldi(0, 0, 0xFF),
        i_fifo(1, 0, 0, 0),         # non-blocking POP empty -> R0=0, Z=1
        i_bcc(0, 2), i_jmp(20),     # must take Z=1
        i_fifo(1, 0, 0, 1),         # blocking POP -> waits for host push!
        i_csrw(0, 0, 14, 0),        # DL = popped value
        # Fill TX_FIFO (4 words) + 5th blocking PUSH -> stalls until host TX_FLUSH!
        i_fifo(0, 0, 0, 0),
        i_fifo(0, 0, 0, 0),
        i_fifo(0, 0, 0, 0),
        i_fifo(0, 0, 0, 0),
        i_fifo(0, 0, 0, 0),         # non-blocking 5th push dropped!
        i_fifo(0, 0, 0, 1),         # blocking 6th push stalls until TX_FLUSH!
        i_sys(1),
    ])
    h.wg(0, 0x01); h.idle(15)
    assert (h.rg(0) & 1) == 1, "blocking POP did not stall"
    h.wc(0, 13, 0x9876); h.idle(20)
    assert h.rc(0, 14) == 0x9876, f"blocking POP got {h.rc(0,14):#x}"
    assert (h.rg(0) & 1) == 1, "blocking PUSH did not stall on full TX_FIFO"
    assert h.rc(0, 12) == 4
    h.wc(0, 6, 1 << 3)  # TX_FLUSH -> unblocks PUSH!
    h.idle(20)
    assert (h.rg(0) & 1) == 0, "blocking PUSH did not complete after TX_FLUSH"
    assert h.rc(0, 12) == 1, f"expected 1 word pushed after TX_FLUSH, got {h.rc(0,12)}"


# ---------------------------------------------------------------------------
# Promise 4d: PHY — PIN_DRIVE, Fractional DPLL, All LINE_MODE & SYNC_MODE,
#             Clocked/Ext-Clock SPI (4 modes), WORD_BITS, DIFF_RX/SE0, RX_OVF
# ---------------------------------------------------------------------------

def _run_loopback(h, lane, cfg_phy, cfg_stuff, dpll_val, tx_words, n_rx, pin_out_init=0, match_cfg=0):
    """Run single-lane loopback via LOOPBACK_EN on pin 0 (P0=0, P2=0) and return (rx_words, status, crc_lo, crc_hi)."""
    h.wg(1, 1 << lane)
    h.wg(2, 0x0100)  # LOOPBACK_EN[0] = 1
    h.wc(lane, 0, 0x0000)  # P0..P3 = uio0
    h.wc(lane, 1, pin_out_init)
    h.wc(lane, 3, dpll_val)
    h.wc(lane, 4, cfg_phy)
    h.wc(lane, 5, cfg_stuff)
    h.wc(lane, 7, match_cfg)
    h.wc(lane, 6, (1 << 2) | (1 << 3) | (1 << 4) | (1 << 5))  # PHY_RST + FLUSH + CLR_ERR
    for w in tx_words:
        h.wc(lane, 12, w)
    # Program: PHY_RST, then enable TX_EN|RX_EN, receive n_rx words to PKT_MEM[0..n_rx-1], disable TX_EN/RX_EN, HALT
    prog = [
        i_ldi(3, 0, 0),
        i_ldi(1, 0, n_rx),
        i_csrw(0, 1, 6, 0x4),       # PHY_RST
        i_csrw(0, 1, 6, 0x3),       # TX_EN | RX_EN
        # loop at addr 4:
        i_waitev(0, 0, 5, 0),       # 4: wait !RX_EMPTY
        i_fifo(1, 0, 0, 0),         # 5: POP R0
        i_pkt(1, 1, 0, 3),          # 6: PKT_MEM[R3++] = R0
        i_djnz(1, 4),               # 7: loop n_rx times
        i_csrw(0, 1, 6, 0x0),       # 8: disable TX_EN, RX_EN
        i_sys(1),                   # 9: HALT
    ]
    h.load_imem(lane, prog)
    h.run_and_wait_halt(1 << lane, max_polls=60, step_idle=80)
    rx = h.r(2, 0, count=n_rx)
    if n_rx == 1:
        rx = [rx]
    return rx, h.rc(lane, 6), h.rc(lane, 10), h.rc(lane, 11)


def test_p4d_phy_modes_dpll_spi():
    # 1. PIN_DRIVE idle states & FORCE_SE0 & Open-Drain & Differential
    h = Host()
    h.wc(0, 0, 0x3210)  # P0=0, P1=1, P2=2, P3=3
    h.wc(0, 1, 0x0001)  # P0_val=1, P0_oe=0
    # PIN_DRIVE=2, FORCE_SE0=1, TX_EN=0 -> MUST still force P0=0, P1=0, oe=1!
    h.wc(0, 4, phy_cfg(pin_drive=2, force_se0=1))
    o = h.idle(3)
    assert (o["uio_oe"] & 0x03) == 0x03 and (o["uio_out"] & 0x03) == 0x00, f"FORCE_SE0 failed: {o}"
    # Clear FORCE_SE0, enable TX_EN=1 (idle, PIN_OUT_val[0]=1) -> P0=1, P1=0, oe=11
    h.wc(0, 4, phy_cfg(pin_drive=2, force_se0=0))
    h.wc(0, 6, 0x01)
    o = h.idle(3)
    assert (o["uio_oe"] & 0x03) == 0x03 and (o["uio_out"] & 0x03) == 0x01, f"Diff idle val=1 failed: {o}"
    # PIN_DRIVE=1 (Open-Drain), idle val=1 -> oe=0; idle val=0 -> oe=1, val=0
    h.wc(0, 4, phy_cfg(pin_drive=1))
    o = h.idle(3)
    assert (o["uio_oe"] & 0x01) == 0, f"OD idle val=1 should have oe=0: {o}"
    h.wc(0, 1, 0x0000)
    o = h.idle(3)
    assert (o["uio_oe"] & 0x01) == 1 and (o["uio_out"] & 0x01) == 0, f"OD idle val=0 failed: {o}"
    # PIN_DRIVE=3 (Clocked), CPOL=1 -> idle P1=1, oe=1
    h.wc(0, 4, phy_cfg(pin_drive=3, cpol=1))
    o = h.idle(3)
    assert (o["uio_oe"] & 0x03) == 0x03 and ((o["uio_out"] >> 1) & 1) == 1, f"Clocked CPOL=1 idle failed: {o}"

    # 2. Fractional-N DPLL exact TX pulse width verification!
    # PERIOD=2, FRAC=8 (0.5) -> half-bit widths alternate 2 and 3 cycles -> full bit (2 half-bits) = 5 cycles!
    # Send 0xAA (10101010 MSB-first, NRZ, 8-bit): every bit toggles!
    # Delay 12 cycles in IMEM before PHY_RST + TX_EN so TX starts cleanly after SPI write returns!
    dpll_prog = [
        i_ldi(0, 0, 12),
        i_djnz(0, 1),
        i_csrw(0, 1, 6, 0x4),  # PHY_RST
        i_csrw(0, 1, 6, 0x1),  # TX_EN=1
        i_sys(1),
    ]
    h = Host()
    h.wc(0, 0, 0x0000)
    h.wc(0, 1, 0x0000)
    h.wc(0, 3, (2 << 4) | 8)  # PERIOD=2, FRAC=8
    h.wc(0, 4, phy_cfg(line_mode=0, pin_drive=0, lsb_first=0))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    h.wc(0, 12, 0xAA)
    h.load_imem(0, dpll_prog)
    h.wg(0, 0x01)
    # Sample uio_out[0] for 90 cycles and measure run lengths of 1s and 0s!
    trace = [h.tick(1, 0, 0)["uio_out"] & 1 for _ in range(90)]
    runs = []
    cur, cnt = trace[0], 1
    for b in trace[1:]:
        if b == cur:
            cnt += 1
        else:
            runs.append((cur, cnt))
            cur, cnt = b, 1
    # Bit 7 is 4 cycles (2+2 before first frac carry), bits 6..1 are 5 cycles (3+2)!
    assert len(runs) >= 8, f"Fractional DPLL too few transitions: runs={runs}"
    assert runs[1][0] == 1 and runs[1][1] in (4, 5), f"Fractional DPLL first bit={runs[1]}, runs={runs}"
    bit_runs = [w for _, w in runs[2:8]]
    assert bit_runs == [5, 5, 5, 5, 5, 5], f"Fractional DPLL (2.5*2=5) bit widths={bit_runs}, runs={runs}"

    # PERIOD=0 treated as PERIOD=1 -> full bit = 2 cycles!
    h.wg(1, 0x01)
    h.wc(0, 0, 0x0000); h.wc(0, 3, 0x0000)  # PERIOD=0, FRAC=0
    h.wc(0, 4, phy_cfg(line_mode=0, pin_drive=0, lsb_first=0))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    h.wc(0, 12, 0xAA)
    h.wg(0, 0x01)
    trace0 = [h.tick(1, 0, 0)["uio_out"] & 1 for _ in range(60)]
    runs0 = []
    cur, cnt = trace0[0], 1
    for b in trace0[1:]:
        if b == cur:
            cnt += 1
        else:
            runs0.append((cur, cnt))
            cur, cnt = b, 1
    assert len(runs0) >= 8 and [w for _, w in runs0[1:8]] == [2, 2, 2, 2, 2, 2, 2], f"PERIOD=0 bit widths={runs0}"

    # 3. All LINE_MODEs (0 NRZ cpol=0/1, 1 NRZI-0, 2 NRZI-1, 3 Manchester cpol=0/1, 4 Diff-Man, 5 PWM-3slot cpol=0/1, 6 & 7 as NRZ)
    #    Plus PIN_DRIVE=1 (Open-Drain TX->RX), PIN_DRIVE=2 (Diff TX->DIFF_RX), RX_ON_P0=0 (P2), WORD_BITS & LSB_FIRST!
    h = Host()
    cases = [
        # (name, line_mode, pin_drive, sync_mode, cpol, lsb, word_bits, words)
        ("NRZ_MSB_8",    0, 0, 1, 0, 0, 7,  [0xA5, 0x3C]),
        ("NRZ_CPOL1",    0, 0, 1, 1, 1, 7,  [0x5A, 0xC3]),
        ("NRZ_OD",       0, 1, 0, 0, 0, 7,  [0xA5, 0x5A]),
        ("NRZ_1BIT",     0, 0, 0, 0, 0, 0,  [1, 0, 1, 1]),
        ("NRZ_12BIT_L",  0, 0, 1, 0, 1, 11, [0xABD, 0x543]),
        ("NRZ_16BIT_M",  0, 0, 1, 0, 0, 15, [0xA55A, 0x1234]),
        ("NRZI0_CDR",    1, 0, 1, 0, 1, 7,  [0x5A, 0x0F]),
        ("NRZI1_CDR",    2, 0, 1, 0, 0, 7,  [0xA5, 0xF0]),
        ("DIFFMAN_8",    4, 0, 0, 0, 0, 7,  [0xB4, 0x2D]),
        ("PWM3_CPOL0",   5, 0, 0, 0, 0, 7,  [0xD2, 0x4B]),
        ("PWM3_CPOL1",   5, 0, 0, 1, 1, 7,  [0x96, 0x71]),
        ("MODE6_NRZ",    6, 0, 0, 0, 0, 7,  [0x69]),
        ("MODE7_NRZ",    7, 0, 0, 0, 1, 7,  [0xE1]),
    ]
    for name, lm, pd, sm, cp, lsb, wb, words in cases:
        cfg_p = phy_cfg(line_mode=lm, pin_drive=pd, sync_mode=sm, lsb_first=lsb, cpol=cp, rx_on_p0=1)
        cfg_s = stuff_cfg(word_bits=wb)
        rx, st, _, _ = _run_loopback(h, 0, cfg_p, cfg_s, 10 << 4, words, len(words), pin_out_init=0)
        assert rx == words, f"{name}: got {[hex(x) for x in rx]}, expected {[hex(x) for x in words]} (st={st:#x})"

    # RX_ON_P0=0 (reads P2, distinct from P0!) + PIN_DRIVE=2 (Diff TX) -> DIFF_RX=1 (P0, P1)
    h = Host()
    h.wg(2, 0x0300)  # LOOPBACK_EN on pins 0, 1
    h.wc(0, 0, (3 << 12) | (2 << 8) | (1 << 4) | 0)  # P0=0, P1=1, P2=2
    h.wc(0, 3, 8 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, pin_drive=2, sync_mode=0, lsb_first=0, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    h.wc(0, 12, [0xA5, 0x3C])
    h.load_imem(0, [
        i_ldi(3, 0, 0), i_ldi(1, 0, 2), i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x3),
        i_waitev(0, 0, 5, 0), i_fifo(1, 0, 0, 0), i_pkt(1, 1, 0, 3), i_djnz(1, 4),
        i_csrw(0, 1, 6, 0x0), i_sys(1),
    ])
    h.run_and_wait_halt(0x01, max_polls=60, step_idle=60)
    assert h.r(2, 0, count=2) == [0xA5, 0x3C], f"Diff TX->DIFF_RX failed: {h.r(2, 0, count=2)}"
    assert (h.rc(0, 6) & (1 << 10)) == 0, "Diff TX unexpectedly set SE0_DET"
    # Verify RX_ON_P0=0 reads P2 (pin 2) while P0 (pin 0) has opposite value!
    h.wg(1, 0x01); h.wg(2, 0x0000)
    h.wc(0, 0, (3 << 12) | (2 << 8) | (1 << 4) | 0)
    h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=0, diff_rx=0))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    h.uio_in = 0x04  # P2=1, P0=0 -> let settle through 2-stage sync before RX_EN
    h.idle(4)
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
    h.idle(80)
    assert h.rc(0, 13) == 0xFF, "RX_ON_P0=0 did not read from P2"

    # 4. Manchester (LINE_MODE=3) with SYNC_MODE=2 (Mid-Bit Window-Locked CDR), both CPOL=0 and CPOL=1, plus CODE_ERR!
    for cp in (0, 1):
        # Idle=cp so first bit '1' has sym0=0^cp=cp (no boundary edge), sym1=1^cp=~cp (FIRST edge is mid-bit!)
        # Use sync byte 0xFF with MATCH_EN=1 so CDR locks cleanly on first bit, then payload arrives!
        cfg_p = phy_cfg(line_mode=3, pin_drive=0, sync_mode=2, lsb_first=0, cpol=cp, rx_on_p0=1)
        cfg_s = stuff_cfg(word_bits=7, match_en=1)
        rx, st, _, _ = _run_loopback(h, 0, cfg_p, cfg_s, 10 << 4, [0xFF, 0xA5, 0x3C], 2, pin_out_init=(0x10 | cp), match_cfg=0xFFFF)
        assert rx == [0xA5, 0x3C], f"Manchester SYNC_MODE=2 CPOL={cp}: got {[hex(x) for x in rx]}, st={st:#x}"
        assert (st & (1 << 7)) != 0, f"Manchester SYNC_HIT not set (CPOL={cp})"
        assert (st & (1 << 9)) == 0, f"Manchester unexpected CODE_ERR (CPOL={cp})"

    # CODE_ERR test (h0 == h1 on Manchester RX) + RX_OVF + CLR_ERR
    h = Host()
    h.wc(0, 0, 0x0000)
    h.wc(0, 3, 6 << 4)
    h.wc(0, 4, phy_cfg(line_mode=3, sync_mode=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    h.wc(0, 6, 1 << 2)
    h.wc(0, 6, 1 << 1)
    h.uio_in = 0x00  # constant 0 -> h0==0, h1==0 -> CODE_ERR!
    h.idle(30)
    st = h.rc(0, 6)
    assert (st & (1 << 9)) != 0, f"CODE_ERR not set on flat Manchester input: {st:#x}"
    assert (st & (1 << 5)) != 0, "CODE_ERR should NOT push bit/word into RX_FIFO"
    h.wc(0, 6, 1 << 5)  # CLR_ERR
    assert (h.rc(0, 6) & (1 << 9)) == 0, "CLR_ERR did not clear CODE_ERR"

    # RX_OVF test: receive 5 1-bit words without popping
    h = Host()
    h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))  # 1-bit words -> 8 cycles/word
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
    h.uio_in = 0x01
    h.idle(60)
    st = h.rc(0, 6)
    assert (st & (1 << 11)) != 0, f"RX_OVF not set: {st:#x}"
    assert ((st >> 13) & 7) == 4, f"RX_FIFO count={((st>>13)&7)}, expected 4"

    # DIFF_RX=1 & SE0_DET (and suppression of bit shifting during SE0)
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
    h.uio_in = 0x00  # P0=0, P1=0 -> SE0!
    h.idle(40)
    st = h.rc(0, 6)
    assert (st & (1 << 10)) != 0, f"SE0_DET not set: {st:#x}"
    assert (st & (1 << 5)) != 0, "SE0 did not suppress bit shifting"
    h.uio_in = 0x01  # J state (P0=1, P1=0)
    h.idle(4)
    h.wc(0, 6, (1 << 5) | (1 << 1))  # CLR_ERR, keep RX_EN=1
    h.idle(20)
    st = h.rc(0, 6)
    assert (st & (1 << 10)) == 0, "SE0_DET falsely triggered on P0=1,P1=0"
    assert (st & (1 << 5)) == 0, "DIFF_RX did not shift bits when not in SE0"

    # 5. Full-Duplex Clocked SPI Controller (Lane 0: PIN_DRIVE=3, DUPLEX=1) <->
    #    External-Clock SPI Peripheral (Lane 1: SYNC_MODE=3, DUPLEX=1) across ALL 4 (CPOL, CPHA) modes!
    for cpol in (0, 1):
        for cpha in (0, 1):
            h = Host()
            h.wg(2, 0x0700)  # LOOPBACK_EN on pins 0, 1, 2
            # Lane 0 (Master): P0=0(MOSI), P1=1(SCK), P2=2(MISO)
            h.wc(0, 0, (3 << 12) | (2 << 8) | (1 << 4) | 0)
            h.wc(0, 3, 6 << 4)
            h.wc(0, 4, phy_cfg(line_mode=0, pin_drive=3, sync_mode=0, lsb_first=0, cpol=cpol, cpha=cpha, duplex=1))
            h.wc(0, 5, stuff_cfg(word_bits=7))
            # Lane 1 (Slave): P0=2(MISO), P1=1(SCK), P2=0(MOSI)
            h.wc(1, 0, (3 << 12) | (0 << 8) | (1 << 4) | 2)
            h.wc(1, 3, 6 << 4)
            h.wc(1, 4, phy_cfg(line_mode=0, pin_drive=0, sync_mode=3, lsb_first=0, cpol=cpol, cpha=cpha, duplex=1))
            h.wc(1, 5, stuff_cfg(word_bits=7))
            # Reset both PHYs, enable Master TX_EN|RX_EN while TX_FIFO empty (SCK idles at CPOL),
            # then load & enable Slave, then push Master TX words!
            h.wc(0, 6, 1 << 2)
            h.wc(1, 6, 1 << 2)
            h.wc(0, 6, 0x03)
            h.idle(4)
            h.wc(1, 12, [0x5A, 0xC3])
            h.wc(1, 6, 0x03)  # Slave TX_EN | RX_EN (for CPHA=0, immediately drives first bit!)
            h.idle(4)
            h.wc(0, 12, [0xA5, 0x3C])
            h.idle(250)
            m_rx = [h.rc(0, 13), h.rc(0, 13)]
            s_rx = [h.rc(1, 13), h.rc(1, 13)]
            assert m_rx == [0x5A, 0xC3], f"SPI Mode ({cpol},{cpha}) Master RX={[hex(x) for x in m_rx]}, expected [0x5a, 0xc3]"
            assert s_rx == [0xA5, 0x3C], f"SPI Mode ({cpol},{cpha}) Slave RX={[hex(x) for x in s_rx]}, expected [0xa5, 0x3c]"


# ---------------------------------------------------------------------------
# Promise 4e: PHY Bit-Stuffing, Sync Matcher, and 32-bit Galois CRC Engine
# ---------------------------------------------------------------------------

def test_p4e_stuffing_sync_crc():
    # 1. Bit-stuffing STUFF_MODE=0 (ones-only) & STUFF_MODE=1 (same-bit CAN) + STUFF_ERR
    h = Host()
    # Ones-only (STUFF_LEN=3, STUFF_MODE=0): 0xFF has 8 ones -> stuffs 0s and unstuffs back to 0xFF!
    rx, st, _, _ = _run_loopback(
        h, 0,
        phy_cfg(line_mode=0, sync_mode=0, lsb_first=1, rx_on_p0=1),
        stuff_cfg(stuff_len=3, stuff_mode=0, word_bits=7),
        8 << 4, [0xFF, 0x7F], 2,
    )
    assert rx == [0xFF, 0x7F] and (st & (1 << 8)) == 0, f"ones-only stuffing failed: rx={rx}, st={st:#x}"

    # Same-bit CAN-style (STUFF_LEN=2, STUFF_MODE=1): 0x00 and 0xFF!
    rx, st, _, _ = _run_loopback(
        h, 0,
        phy_cfg(line_mode=0, sync_mode=0, lsb_first=0, rx_on_p0=1),
        stuff_cfg(stuff_len=2, stuff_mode=1, word_bits=7),
        8 << 4, [0x00, 0xFF, 0xAA], 3,
    )
    assert rx == [0x00, 0xFF, 0xAA] and (st & (1 << 8)) == 0, f"same-bit stuffing failed: rx={rx}, st={st:#x}"

    # STUFF_ERR injection for both modes (0: ones-only, 1: same-bit)
    for smode, pin_val in ((0, 1), (1, 0)):
        h = Host()
        h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
        h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1))
        h.wc(0, 5, stuff_cfg(stuff_len=3, stuff_mode=smode, word_bits=7))
        h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
        h.uio_in = pin_val
        h.idle(60)
        st = h.rc(0, 6)
        assert (st & (1 << 8)) != 0, f"STUFF_ERR not set for stuff_mode={smode}: st={st:#x}"

    # 2. Sync-word matcher (MATCH_EN=1, full & partial MATCH_MASK, LSB_FIRST=0 & 1)
    #    Combined with AUTO_CRC_TX / AUTO_CRC_RX and bit-stuffing!
    #    Verify: sync word & stuff bits are NOT fed into CRC, and RX CRC == reference CRC!
    for lsb in (0, 1):
        h = Host()
        poly = 0x00001021
        init_crc = 0xFFFF
        # Lane 0 TX sends [garbage=0x13, sync=0x7E, payload0=0xFF, payload1=0xA5]
        # Wait: if TX has AUTO_CRC_TX=1 on all words, TX CRC includes garbage+sync.
        # So test RX AUTO_CRC_RX with MATCH_EN=1 + partial mask (0xFE mask matching 0x7E with 0x7F!),
        # and verify RX receives ONLY [0xFF, 0xA5], MATCH_EN auto-clears, SYNC_HIT=1, and RX CRC == ref CRC of [0xFF, 0xA5]!
        h.wg(2, 0x0100)  # LOOPBACK_EN[0] = 1
        # Lane 0 TX (no stuffing on garbage/sync, wait: TX stuffs all words if STUFF_LEN>0, so let's test sync+CRC cleanly first!)
        # Actually with STUFF_LEN=0 on sync test: Lane 0 sends [0x12, 0x7F, 0xA5, 0x3C], Lane 1 matches (val=0x7E, mask=0xFE)!
        for l in (0, 1):
            h.wc(l, 0, 0x0000)
            h.wc(l, 3, 8 << 4)
        h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, lsb_first=lsb))
        h.wc(0, 5, stuff_cfg(word_bits=7))
        h.wc(1, 4, phy_cfg(line_mode=0, sync_mode=0, lsb_first=lsb, auto_crc_rx=1, rx_on_p0=1))
        h.wc(1, 5, stuff_cfg(word_bits=7, crc_dir=0, crc_width=15, match_en=1))
        h.wc(1, 7, 0xFE7E)  # MATCH_MASK=0xFE, MATCH_VAL=0x7E (matches 0x7F!)
        h.wc(1, 8, poly & 0xFFFF); h.wc(1, 9, poly >> 16)
        h.wc(1, 10, init_crc); h.wc(1, 11, 0)
        h.wc(0, 12, [0x12, 0x7F, 0xA5, 0x3C])
        # Start L0 TX and L1 RX together atomically (align PHY_RST + EN on same cycle)
        h.load_imem(0, [i_sys(2), i_sys(2), i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x1), i_waitev(0, 0, 7, 0), i_csrw(0, 1, 6, 0x0), i_sys(1)])
        h.load_imem(1, [
            i_ldi(3, 0, 0), i_ldi(1, 0, 2),
            i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x2),
            i_waitev(0, 0, 5, 0), i_fifo(1, 0, 0, 0), i_pkt(1, 1, 0, 3), i_djnz(1, 4),
            i_csrw(0, 1, 6, 0x0), i_sys(1),
        ])
        h.run_and_wait_halt(0x03, max_polls=60, step_idle=80)
        rx_words = h.r(2, 0, count=2)
        assert rx_words == [0xA5, 0x3C], f"Sync matcher lsb={lsb}: got {[hex(x) for x in rx_words]}"
        assert (h.rc(1, 6) & (1 << 7)) != 0, f"SYNC_HIT not set (lsb={lsb})"
        assert (h.rc(1, 5) & (1 << 14)) == 0, f"MATCH_EN did not auto-clear (lsb={lsb})"
        ref_crc = init_crc
        for w in (0xA5, 0x3C):
            ref_crc = crc_word_ref(ref_crc, poly, 15, 0, w, 8, lsb)
        got_crc = h.rc(1, 10) | (h.rc(1, 11) << 16)
        assert got_crc == ref_crc, f"AUTO_CRC_RX after sync lsb={lsb}: got {got_crc:#x}, expected {ref_crc:#x}"

    # 3. AUTO_CRC_TX == AUTO_CRC_RX == ref_crc WITH bit-stuffing active (proves stuff bits do NOT step CRC!)
    h = Host()
    poly32_ref = 0xEDB88320
    init32 = 0xFFFFFFFF
    h.wc(0, 8, poly32_ref & 0xFFFF); h.wc(0, 9, poly32_ref >> 16)
    h.wc(0, 10, init32 & 0xFFFF); h.wc(0, 11, init32 >> 16)
    # Test AUTO_CRC_TX on Lane 0 TX -> Lane 1 RX with STUFF_LEN=3, STUFF_MODE=0, CRC-32 reflected!
    h.wg(2, 0x0100)
    for l in (0, 1):
        h.wc(l, 0, 0x0000); h.wc(l, 3, 8 << 4)
        h.wc(l, 8, poly32_ref & 0xFFFF); h.wc(l, 9, poly32_ref >> 16)
        h.wc(l, 10, init32 & 0xFFFF); h.wc(l, 11, init32 >> 16)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, lsb_first=1, auto_crc_tx=1))
    h.wc(0, 5, stuff_cfg(stuff_len=3, stuff_mode=0, word_bits=7, crc_dir=1, crc_width=31))
    h.wc(1, 4, phy_cfg(line_mode=0, sync_mode=0, lsb_first=1, auto_crc_rx=1, rx_on_p0=1))
    h.wc(1, 5, stuff_cfg(stuff_len=3, stuff_mode=0, word_bits=7, crc_dir=1, crc_width=31))
    h.wc(0, 12, [0xFF, 0x7E])
    h.load_imem(0, [i_sys(2), i_sys(2), i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x1), i_waitev(0, 0, 7, 0), i_csrw(0, 1, 6, 0x0), i_sys(1)])
    h.load_imem(1, [
        i_ldi(3, 0, 0), i_ldi(1, 0, 2),
        i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x2),
        i_waitev(0, 0, 5, 0), i_fifo(1, 0, 0, 0), i_pkt(1, 1, 0, 3), i_djnz(1, 4),
        i_csrw(0, 1, 6, 0x0), i_sys(1),
    ])
    h.run_and_wait_halt(0x03, max_polls=60, step_idle=80)
    ref32 = init32
    for w in (0xFF, 0x7E):
        ref32 = crc_word_ref(ref32, poly32_ref, 31, 1, w, 8, 1)
    tx_crc = h.rc(0, 10) | (h.rc(0, 11) << 16)
    rx_crc = h.rc(1, 10) | (h.rc(1, 11) << 16)
    assert h.r(2, 0, count=2) == [0xFF, 0x7E]
    assert tx_crc == ref32, f"AUTO_CRC_TX w/ stuffing={tx_crc:#010x}, expected {ref32:#010x}"
    assert rx_crc == ref32, f"AUTO_CRC_RX w/ stuffing={rx_crc:#010x}, expected {ref32:#010x}"

    # 4. Manual CRCSTEP across CRC_DIR=0 (widths 0, 7, 15, 31) and CRC_DIR=1 (CRC-16 reflected, CRC-5 USB)
    h = Host()
    crc_cases = [
        (0, 0,  0x00000001, 0x00000001, 0xA5B3),  # 1-bit parity MSB-first
        (0, 7,  0x00000007, 0x00000000, 0xBEEF),  # CRC-8
        (0, 15, 0x00001021, 0x0000FFFF, 0x1234),  # CRC-16-CCITT
        (0, 31, 0x04C11DB7, 0xFFFFFFFF, 0xCAFE),  # CRC-32 MSB-first
        (1, 15, 0x0000A001, 0x0000FFFF, 0x5678),  # CRC-16 reflected
        (1, 4,  0x00000014, 0x0000001F, 0x07FF),  # CRC-5 USB reflected
    ]
    for cdir, cw, poly, init, data in crc_cases:
        h.wg(1, 0x01)
        h.wc(0, 5, stuff_cfg(crc_dir=cdir, crc_width=cw))
        h.wc(0, 8, poly & 0xFFFF); h.wc(0, 9, poly >> 16)
        h.wc(0, 10, init & 0xFFFF); h.wc(0, 11, init >> 16)
        # Step 16 bits LSB-first from R0 via CRCSTEP R0 + SHR R0, 1
        prog = i_load16(0, data) + [
            i_ldi(1, 0, 16),
            i_alu(0, 0, 0xE, 0),    # addr 3: CRCSTEP R0
            i_alu(0, 0, 9, 1),      # addr 4: SHR R0, 1
            i_djnz(1, 3),           # addr 5: loop 16 times
            i_sys(1),
        ]
        h.load_imem(0, prog)
        h.run_and_wait_halt(0x01, step_idle=30)
        got = h.rc(0, 10) | (h.rc(0, 11) << 16)
        ref = crc_word_ref(init, poly, cw, cdir, data, 16, 1)
        assert got == ref, f"CRCSTEP dir={cdir} w={cw}: got {got:#010x}, expected {ref:#010x}"


    # 5. Test WAIT_EV src=8 (SYNC_HIT), src=9 (CODE_ERR), src=10 (STUFF_ERR) & BSTAT flags 1..4 (SYNC_HIT, CODE_ERR, STUFF_ERR, SE0_DET)
    def _bstat_waitev_prog(bstat_flag, ev_src, ok_val):
        return [
            i_bstat(bstat_flag, 9),   # 0: not taken yet -> error at 9
            i_csrw(0, 1, 6, 0x4),     # 1: PHY_RST
            i_csrw(0, 1, 6, 0x2),     # 2: RX_EN
            i_waitev(0, 0, ev_src, 0),  # 3: wait event
            i_bstat(bstat_flag, 6),   # 4: must be taken -> 6
            i_jmp(9),                 # 5: error
            i_ldi(0, 0, ok_val),      # 6: ok
            i_csrw(0, 0, 14, 0),      # 7: DL = ok_val
            i_sys(1),                 # 8: HALT
            i_ldi(0, 0, 0xEE),        # 9: error trap
            i_csrw(0, 0, 14, 0),      # 10
            i_sys(1),                 # 11: HALT
        ]

    # SYNC_HIT (BSTAT 1 & WAIT_EV src=8)
    h = Host()
    h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=7, match_en=1))
    h.wc(0, 7, 0xFFFF)  # match 0xFF
    h.uio_in = 0x01
    h.load_imem(0, _bstat_waitev_prog(1, 8, 0x11))
    h.run_and_wait_halt(0x01, max_polls=30, step_idle=30)
    assert h.rc(0, 14) == 0x11, "WAIT_EV src=8 / BSTAT 1 (SYNC_HIT) failed"

    # CODE_ERR (BSTAT 2 & WAIT_EV src=9)
    h = Host()
    h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=3, sync_mode=0, rx_on_p0=1))
    h.uio_in = 0x00
    h.load_imem(0, _bstat_waitev_prog(2, 9, 0x22))
    h.run_and_wait_halt(0x01, max_polls=30, step_idle=30)
    assert h.rc(0, 14) == 0x22, "WAIT_EV src=9 / BSTAT 2 (CODE_ERR) failed"

    # STUFF_ERR (BSTAT 3 & WAIT_EV src=10)
    h = Host()
    h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(stuff_len=2, stuff_mode=0, word_bits=7))
    h.uio_in = 0x01
    h.load_imem(0, _bstat_waitev_prog(3, 10, 0x33))
    h.run_and_wait_halt(0x01, max_polls=30, step_idle=30)
    assert h.rc(0, 14) == 0x33, "WAIT_EV src=10 / BSTAT 3 (STUFF_ERR) failed"

    # SE0_DET (BSTAT 4)
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, diff_rx=1))
    h.uio_in = 0x00
    h.load_imem(0, _bstat_waitev_prog(4, 12, 0x44))
    h.run_and_wait_halt(0x01, max_polls=30, step_idle=30)
    assert h.rc(0, 14) == 0x44, "BSTAT 4 (SE0_DET) failed"


# ---------------------------------------------------------------------------
# Promise 5: CYCLES constant
# ---------------------------------------------------------------------------

def test_p5_cycles_constant():
    c = model.CYCLES
    assert isinstance(c, int) and not isinstance(c, bool), f"CYCLES is {type(c).__name__}, expected int"
    assert 100 <= c <= 50000, f"CYCLES={c} outside [100, 50000]"


# ---------------------------------------------------------------------------
# Promise 6: inputs(seed, cycles) generator
# ---------------------------------------------------------------------------

def test_p6_inputs_generator():
    assert list(model.inputs(1, 0)) == [], "inputs(1, 0) should be empty"
    one = list(model.inputs(1, 1))
    assert len(one) == 1, f"inputs(1, 1) returned {len(one)} items"
    _valid_input_dict(one[0])

    seen = set()
    all_ui = set()
    all_uio = set()
    saw_cs_low = False
    saw_cs_high = False
    saw_nonzero_out = False
    for seed in range(1, 17):
        seq = list(model.inputs(seed, 80))
        assert len(seq) == 80, f"seed {seed}: got {len(seq)} items"
        m = model.Model()
        for d in seq:
            _valid_input_dict(d)
            all_ui.add(d["ui_in"])
            all_uio.add(d["uio_in"])
            if (d["ui_in"] & 1) == 0:
                saw_cs_low = True
            else:
                saw_cs_high = True
            out = m.step(d)
            assert set(out.keys()) == {"uo_out", "uio_out", "uio_oe"}
            for v in out.values():
                assert _valid_byte_or_none(v), f"seed {seed}: bad output {out!r}"
                if v not in (None, 0):
                    saw_nonzero_out = True
        key = tuple((d["ui_in"], d["uio_in"], d["ena"]) for d in seq)
        key2 = tuple((d["ui_in"], d["uio_in"], d["ena"]) for d in model.inputs(seed, 80))
        assert key == key2, f"seed {seed}: non-deterministic"
        seen.add(key)

    assert len(seen) == 16, f"expected 16 distinct sequences for seeds 1..16, got {len(seen)}"
    assert saw_cs_low and saw_cs_high, "inputs(1..16) should exercise both CS_N=0 and CS_N=1"
    assert len(all_ui) > 4, f"expected varied ui_in values, got {len(all_ui)}"
    assert saw_nonzero_out, "running seeds 1..16 through Model() produced only zeros"

    # Large seeds must be deterministic and distinct
    big_keys = set()
    for big_seed in (987654321, 987654322, 0xFFFFFFFF, 10**12 + 7, 10**12 + 8):
        big = list(model.inputs(big_seed, 30))
        assert len(big) == 30
        for d in big:
            _valid_input_dict(d)
        assert big == list(model.inputs(big_seed, 30)), f"large seed {big_seed} non-deterministic"
        big_keys.add(tuple((d["ui_in"], d["uio_in"], d["ena"]) for d in big))
    assert len(big_keys) == 5, "large seeds collided"


# ---------------------------------------------------------------------------
# Promise 7: Random Program Verification, Replay Determinism, Performance
# ---------------------------------------------------------------------------

def test_p7_random_replay_and_performance():
    # 1. Randomized 160-instruction ALU/LDI/CRC/PKT_MEM program compared against reference interpreter!
    rng = random.Random(20261224)
    h = Host()
    poly = 0x04C11DB7
    crc = 0x12345678
    h.wc(0, 5, stuff_cfg(crc_dir=0, crc_width=31))
    h.wc(0, 8, poly & 0xFFFF); h.wc(0, 9, poly >> 16)
    h.wc(0, 10, crc & 0xFFFF); h.wc(0, 11, crc >> 16)

    regs = [0, 0, 0, 0]
    Z, C, N = 0, 0, 0
    prog = []
    for _ in range(160):
        kind = rng.randrange(18)
        rd = rng.randrange(4)
        rs = rng.randrange(4)
        if kind < 4:  # LDI hi=0..3
            hi = kind
            imm = rng.randrange(256)
            prog.append(i_ldi(rd, hi, imm))
            if hi == 0:
                regs[rd] = imm
            elif hi == 1:
                regs[rd] = (imm << 8) | (regs[rd] & 0xFF)
            elif hi == 2:
                regs[rd] = 0xFF00 | imm
            else:
                s = regs[rd] + imm
                C = (s >> 16) & 1
                regs[rd] = s & 0xFFFF
            Z = int(regs[rd] == 0)
            N = (regs[rd] >> 15) & 1
        elif kind < 16:  # ALU fn=0..F (skip CMP/CRCSTEP handled below)
            fn = rng.randrange(16)
            imm4 = rng.randrange(16)
            prog.append(i_alu(rd, rs, fn, imm4))
            a, b = regs[rd], regs[rs]
            if fn == 0:
                regs[rd] = b; Z = int(b == 0); N = (b >> 15) & 1
            elif fn == 1:
                s = a + b; C = (s >> 16) & 1; regs[rd] = s & 0xFFFF; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 2:
                s = a + ((~b) & 0xFFFF) + 1; C = (s >> 16) & 1; regs[rd] = s & 0xFFFF; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 3:
                regs[rd] = a & b; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 4:
                regs[rd] = a | b; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 5:
                regs[rd] = a ^ b; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 6:
                regs[rd] = (~b) & 0xFFFF; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 7:
                s = a + ((~b) & 0xFFFF) + 1; C = (s >> 16) & 1; r = s & 0xFFFF; Z = int(r == 0); N = (r >> 15) & 1
            elif fn == 8:
                sh = (b & 15) if imm4 == 0 else imm4
                if sh > 0:
                    C = (a >> (16 - sh)) & 1
                    regs[rd] = (a << sh) & 0xFFFF
                Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 9:
                sh = (b & 15) if imm4 == 0 else imm4
                if sh > 0:
                    C = (a >> (sh - 1)) & 1
                    regs[rd] = (a >> sh) & 0xFFFF
                Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 0xA:
                s = a + imm4; C = (s >> 16) & 1; regs[rd] = s & 0xFFFF; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 0xB:
                s = a + ((~imm4) & 0xFFFF) + 1; C = (s >> 16) & 1; regs[rd] = s & 0xFFFF; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 0xC:
                regs[rd] = a & imm4; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 0xD:
                regs[rd] = a | imm4; Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
            elif fn == 0xE:
                crc = crc_step_ref(crc, poly, 31, 0, b & 1)
            elif fn == 0xF:
                regs[rd] = bitrev16(b) if (imm4 & 1) else (((b & 0xFF) << 8) | (b >> 8))
                Z = int(regs[rd] == 0); N = (regs[rd] >> 15) & 1
        else:
            # Conditional skip via Bcc testing Z, !Z, C, !C, N, !N!
            cond = rng.randrange(6)
            taken = [Z, 1 - Z, C, 1 - C, N, 1 - N][cond]
            prog.append(i_bcc(cond, 2))
            imm = rng.randrange(1, 16)
            prog.append(i_alu(rd, 0, 0xA, imm))
            if not taken:
                s = regs[rd] + imm
                C = (s >> 16) & 1
                regs[rd] = s & 0xFFFF
                Z = int(regs[rd] == 0)
                N = (regs[rd] >> 15) & 1

    # Dump R0..R3 to Packet SRAM [0..3] (save R3 to DL_REG first so we can use R3 as addr)
    prog += [
        i_csrw(3, 0, 14, 0),
        i_ldi(3, 0, 0),
        i_pkt(1, 1, 0, 3),
        i_pkt(1, 1, 1, 3),
        i_pkt(1, 1, 2, 3),
        i_sys(1),
    ]
    h.load_imem(0, prog)
    h.run_and_wait_halt(0x01, step_idle=60)
    got_regs = h.r(2, 0, count=3) + [h.rc(0, 14)]
    got_crc = h.rc(0, 10) | (h.rc(0, 11) << 16)
    assert got_regs == regs, f"random program regs={[hex(x) for x in got_regs]}, expected {[hex(x) for x in regs]}"
    assert got_crc == crc, f"random program crc={got_crc:#010x}, expected {crc:#010x}"

    # 2. Performance & Replay Determinism on inputs()
    n = 1000
    seq = list(model.inputs(1, n))
    m1 = model.Model()
    t0 = time.perf_counter()
    outs1 = [m1.step(d) for d in seq]
    dt = time.perf_counter() - t0
    assert dt < 0.5, f"1000 cycles took {dt:.4f}s (expected < 0.1s)"

    m1.reset()
    outs2 = [m1.step(d) for d in seq]
    assert outs1 == outs2, "replay after reset() differed"

    m2 = model.Model()
    outs3 = [m2.step(d) for d in seq]
    assert outs1 == outs3, "fresh Model() differed"

    seq_c = list(model.inputs(2, model.CYCLES))
    assert len(seq_c) == model.CYCLES
    m2.reset()
    for i, d in enumerate(seq_c):
        _valid_input_dict(d)
        out = m2.step(d)
        assert set(out.keys()) == {"uo_out", "uio_out", "uio_oe"}
        for k, v in out.items():
            assert _valid_byte_or_none(v), f"seed 2 cycle {i}: {k}={v!r} out of range"


if __name__ == "__main__":
    check("p1_reset_state", test_p1_reset_state)
    check("p2_inputs_pins_and_time", test_p2_inputs_pins_and_time)
    check("p3_host_spi_and_globals", test_p3_host_spi_and_globals)
    check("p4a_isa_alu_ldi_ctrl", test_p4a_isa_alu_ldi_ctrl)
    check("p4b_time_pin_waitev_bstat", test_p4b_time_pin_waitev_bstat)
    check("p4c_pkt_fifo_pipe_router", test_p4c_pkt_fifo_pipe_router)
    check("p4d_phy_modes_dpll_spi", test_p4d_phy_modes_dpll_spi)
    check("p4e_stuffing_sync_crc", test_p4e_stuffing_sync_crc)
    check("p5_cycles_constant", test_p5_cycles_constant)
    check("p6_inputs_generator", test_p6_inputs_generator)
    check("p7_random_replay_and_performance", test_p7_random_replay_and_performance)
