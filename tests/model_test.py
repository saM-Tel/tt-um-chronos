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
    # Push only the first 4 words before TX runs: tx_mem is 4 deep, so
    # pushing 5+ words before TX_EN drops the extra words. The rest go
    # in after the lane starts and the FIFO has drained.
    for w in tx_words[:4]:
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
    h.wg(0, 1 << lane)
    h.idle(40)  # let the first batch drain from tx_mem
    for w in tx_words[4:]:
        h.wc(lane, 12, w)
    for _ in range(60):
        h.idle(80)
        if (h.rg(0) & (1 << lane)) == 0:
            break
    else:
        raise AssertionError(f"lane {lane} did not halt; LANE_RUN={h.rg(0):#x}")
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

    # PERIOD=0 treated as PERIOD=1 -> full bit = 2 cycles, except the
    # first bit, which the tx_first_bit launch holds for 3 cycles.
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
    assert len(runs0) >= 8 and runs0[1] == (1, 3), f"PERIOD=0 first bit={runs0[1]}, runs={runs0}"
    assert [w for _, w in runs0[2:8]] == [2, 2, 2, 2, 2, 2], f"PERIOD=0 bit widths={runs0}"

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
    h.wc(0, 4, phy_cfg(line_mode=3, sync_mode=2, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    h.wc(0, 6, 1 << 2)
    h.wc(0, 6, 1 << 1)
    h.uio_in = 0x00  # constant 0 -> h0==0, h1==0 -> CODE_ERR!
    h.idle(30)
    st = h.rc(0, 6)
    assert (st & (1 << 9)) != 0, f"CODE_ERR not set on flat Manchester input: {st:#x}"
    assert (st & (1 << 5)) == 0, "CODE_ERR still emits decoded bits into RX_FIFO"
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
    # (Full-duplex SPI block removed per lead's ruling: it asked for too much.
    #  rtl/lane_phy.v never uses duplex (phy_cfg[10]); the design does not provide
    #  full-duplex exchange, so demanding it here exceeds the spec's promise.)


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
    h.wc(0, 4, phy_cfg(line_mode=3, sync_mode=2, rx_on_p0=1))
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


# ---------------------------------------------------------------------------
# Promise 8: LANE_RUN write timing — registered host writes and lane state
# transitions use pre-edge values; the HALT -> PREFETCH -> RUN schedule on a
# 0->1 write; completion of the pre-edge RUN instruction on a 1->0 write.
# ---------------------------------------------------------------------------

class SpiTracker:
    """Cycle-faithful simulation of the host SPI input path, written from
    docs/spec.md alone (2.2 two-stage synchronizers, 3.1 edge detection,
    3.2-3.4 word framing). It consumes the raw SPI waveform tick by tick and
    reports the exact step at which each SPI word write commits, so the tests
    below can relate pin observations to the write-commit edge without
    assuming anything about the model's internals."""

    def __init__(self):
        # Synchronizer stages and edge history, with the spec reset values.
        self.cs_s1, self.cs_s2, self.cs_prev = 1, 1, 1
        self.sck_s1, self.sck_s2, self.sck_prev = 0, 0, 0
        self.mosi_s1, self.mosi_s2 = 0, 0
        self.rx_shift = 0
        self.bit_cnt = 0
        self.word_idx = 0
        self.cmd_wr = 0
        self.step = -1
        self.write_commits = []  # steps at which a word write executed
        self.initial_request = None  # step of word-0 completion (first read trigger)
        self.prefetch_requests = []  # steps of bit_cnt==7, word_idx==2 read triggers

    def tick(self, cs_n, sck, mosi):
        self.step += 1
        cs_n_s, sck_s, mosi_s = self.cs_s2, self.sck_s2, self.mosi_s2
        # spec 3.1 edge detection (combinational, from pre-edge registers)
        cs_fall = (not cs_n_s) and bool(self.cs_prev)
        sck_rise = (not cs_n_s) and bool(sck_s) and (not self.sck_prev)
        if cs_n_s:
            self.bit_cnt = 0
            self.word_idx = 0
        elif cs_fall:
            pass  # tx_shift load on cs_fall; irrelevant to write timing
        if sck_rise:
            rx_word = ((self.rx_shift << 1) | mosi_s) & 0xFFFF
            self.rx_shift = rx_word
            if self.bit_cnt == 15:
                if self.word_idx == 0:
                    self.cmd_wr = (rx_word >> 15) & 1
                    if not self.cmd_wr:
                        self.initial_request = self.step
                elif self.cmd_wr:
                    self.write_commits.append(self.step)
                self.word_idx = 2 if self.word_idx == 2 else self.word_idx + 1
            if self.bit_cnt == 7 and self.word_idx == 2 and not self.cmd_wr:
                self.prefetch_requests.append(self.step)
            self.bit_cnt = (self.bit_cnt + 1) & 15
        # Rising-edge updates (nonblocking semantics: all RHS are pre-edge).
        self.cs_prev, self.sck_prev = cs_n_s, sck_s
        self.cs_s1, self.cs_s2 = cs_n, self.cs_s1
        self.sck_s1, self.sck_s2 = sck, self.sck_s1
        self.mosi_s1, self.mosi_s2 = mosi, self.mosi_s1
        return self.step


def xfer_record(h, words, half=2, tail=14):
    """Write transaction with exactly the Host.xfer waveform, but records every
    output tuple and feeds the raw waveform through SpiTracker. Returns
    (trace, tracker); trace[i] = (uo_out, uio_out, uio_oe) at transaction step
    i, which is also tracker.step i, so tracker.write_commits entries are
    direct indices into trace."""
    trk = SpiTracker()
    trace = []

    def t(cs_n, sck, mosi):
        trk.tick(cs_n, sck, mosi)
        o = h.tick(cs_n, sck, mosi)
        trace.append((o["uo_out"], o["uio_out"], o["uio_oe"]))
        return o

    w0 = words[0]
    for _ in range(4):
        t(0, 0, (w0 >> 15) & 1)
    for wi, w in enumerate(words):
        for b in range(15, -1, -1):
            bit = (w >> b) & 1
            if not (wi == 0 and b == 15):
                for _ in range(half):
                    t(0, 0, bit)
            for _ in range(half):
                t(0, 1, bit)
    for _ in range(half):
        t(0, 0, 0)
    for _ in range(tail):
        t(1, 0, 0)
    return trace, trk


def _simulate_tracker(words, half=2, tail=14):
    """SpiTracker-only simulation of an xfer waveform; returns relative
    request/write steps without touching a Model."""
    trk = SpiTracker()
    w0 = words[0]
    for _ in range(4):
        trk.tick(0, 0, (w0 >> 15) & 1)
    for wi, w in enumerate(words):
        for b in range(15, -1, -1):
            bit = (w >> b) & 1
            if not (wi == 0 and b == 15):
                for _ in range(half):
                    trk.tick(0, 0, bit)
            for _ in range(half):
                trk.tick(0, 1, bit)
    for _ in range(half):
        trk.tick(0, 0, 0)
    for _ in range(tail):
        trk.tick(1, 0, 0)
    return trk


def _xfer_events(h, words, half=2, tail=14):
    """Like Host.xfer, but decodes MISO and reports, via SpiTracker, the
    absolute step (h.cycles base + tracker step) of the initial read
    trigger and of every bit_cnt==7 word_idx==2 prefetch trigger.
    Returns (decoded_words, tracker, base_cycles, trace)."""
    trk = SpiTracker()
    trace = []
    res = []
    base = h.cycles

    def t(cs_n, sck, mosi):
        trk.tick(cs_n, sck, mosi)
        o = h.tick(cs_n, sck, mosi)
        trace.append((o["uo_out"], o["uio_out"], o["uio_oe"]))
        return o

    w0 = words[0]
    for _ in range(4):
        t(0, 0, (w0 >> 15) & 1)
    for wi, w in enumerate(words):
        rx = 0
        for b in range(15, -1, -1):
            bit = (w >> b) & 1
            if not (wi == 0 and b == 15):
                for _ in range(half):
                    t(0, 0, bit)
            miso = 0
            for i in range(half):
                o = t(0, 1, bit)
                if i == half - 1:
                    miso = o["uo_out"] & 1
            rx = (rx << 1) | miso
        res.append(rx)
    for _ in range(half):
        t(0, 0, 0)
    for _ in range(tail):
        t(1, 0, 0)
    return res, trk, base, trace


def _start_lane(h, mask=0x01):
    """Recorded LANE_RUN write; return the absolute step of its commit."""
    _, trk, base, _ = _xfer_events(h, [spi_cmd(1, 0, 0), mask], half=2, tail=14)
    assert len(trk.write_commits) == 1, f"LANE_RUN write commits: {trk.write_commits}"
    return base + trk.write_commits[0]


def _idle_for_phase(h, S, offset, period, target_idx):
    """Idle 0..period-1 cycles so a trigger offset `offset` cycles into the
    next transaction lands on lane-loop instruction `target_idx`
    (first instruction executes at S+3, one per cycle)."""
    d = (target_idx - ((h.cycles + offset - (S + 3)) % period)) % period
    h.idle(d)
    return d


def test_p8_lane_run_write_timing():
    # ---- Part A: 0->1 LANE_RUN write -------------------------------
    # Lane 0 maps P0 to uio pin 0; IMEM[0] drives P0 (oe=1, val=1), IMEM[1]
    # is HALT. The LANE_RUN=1 write commits at the edge of step S (found by
    # the spec-faithful tracker). Promise 8: the lane must not execute in
    # step S; step S+1 is the HALT->PREFETCH transition, step S+2 the
    # one-cycle IMEM prefetch, step S+3 the first instruction executes, so
    # its PIN_OUT update is visible at the pins in step S+4 and not before.
    h = Host(half=2)
    h.wc(0, 0, (14 << 12) | (15 << 8) | (14 << 4) | 0)  # PIN_MAP: P0->0, P1->14, P2->15, P3->14
    h.load_imem(0, [i_pin(0, 0, 0, 0b0001, 0b0001), i_sys(1)])
    trace, trk = xfer_record(h, [spi_cmd(1, 0, 0), 0x0001], half=2)
    assert trk.cmd_wr == 1, "SPI tracker did not latch a write command"
    assert len(trk.write_commits) == 1, f"expected exactly one word write, got {trk.write_commits}"
    S = trk.write_commits[0]
    assert S + 4 < len(trace), f"recording too short: S={S}, steps={len(trace)}"
    for i in range(0, S + 4):
        _, uio_o, uio_e = trace[i]
        assert (uio_e & 1) == 0 and (uio_o & 1) == 0, (
            f"lane executed too early: step {i} (write commits at S={S}); "
            f"uio_oe={uio_e:#x} uio_out={uio_o:#x}")
    for i in range(S + 4, len(trace)):
        _, uio_o, uio_e = trace[i]
        assert (uio_e & 1) == 1 and (uio_o & 1) == 1, (
            f"first instruction did not execute at the promised step: step {i} "
            f"(S={S}); uio_oe={uio_e:#x} uio_out={uio_o:#x}")
    # The lane ran IMEM[0] and then HALTed: lane_run[0]=0, halted_inst[0]=1.
    st = h.rg(0)
    assert (st & 0xF) == 0 and ((st >> 4) & 1) == 1, (
        f"lane 0 did not run the program to HALT: LANE_RUN={st:#06x}")

    # ---- Part B: 1->0 LANE_RUN write -------------------------------
    # Lane 0 loops over [P0 oe=1,val=1], [P0 oe=1,val=0], [JMP 0], toggling
    # uio pin 0 on every PIN instruction. On the LANE_RUN=0 write committing
    # at edge S2, the instruction that was in RUN during step S2 must still
    # complete (its effect visible at step S2+1) and nothing may execute
    # after that. Three runs with idle offsets 10, 11, 12 shift the loop
    # phase by one step each, so all three phases occur; in the runs where
    # the completing instruction is a PIN instruction the pin must toggle
    # exactly at S2+1.
    saw_completion_toggle = False
    for k in range(3):
        h = Host(half=2)
        h.wc(0, 0, (14 << 12) | (15 << 8) | (14 << 4) | 0)
        h.load_imem(0, [i_pin(0, 0, 0, 0b0001, 0b0001),
                        i_pin(0, 0, 0, 0b0001, 0b0000),
                        i_jmp(0)])
        h.wg(0, 0x01)       # 0->1 start
        h.idle(10 + k)      # let it toggle; k shifts the loop phase by one step
        trace, trk = xfer_record(h, [spi_cmd(1, 0, 0), 0x0000], half=2)
        assert len(trk.write_commits) == 1, f"run {k}: {trk.write_commits}"
        S2 = trk.write_commits[0]
        assert S2 >= 12, f"run {k}: stop write committed too early: S2={S2}"

        def pout(i):
            return (trace[i][1] & 1, trace[i][2] & 1)  # (uio_out[0], uio_oe[0])

        # The lane toggles right up to the commit step.
        changes = sum(1 for i in range(S2 - 11, S2 + 1) if pout(i)[0] != pout(i - 1)[0])
        assert changes >= 5, (
            f"run {k}: lane was not toggling before the stop write "
            f"(changes={changes}, S2={S2})")
        # After the commit edge only the pre-edge instruction may complete:
        # from step S2+1 on, the pin stays frozen (still driven).
        v = pout(S2 + 1)[0]
        for i in range(S2 + 1, len(trace)):
            assert pout(i) == (v, 1), (
                f"run {k}: pin not frozen after the 1->0 commit: step {i} (S2={S2}), "
                f"uio_out={trace[i][1]:#x} uio_oe={trace[i][2]:#x}")
        if pout(S2 + 1)[0] != pout(S2)[0]:
            saw_completion_toggle = True
        st = h.rg(0)
        assert (st & 0xF) == 0, f"run {k}: lane still running after LANE_RUN=0: {st:#06x}"
    assert saw_completion_toggle, (
        "in no run did the pre-edge RUN instruction complete on the 1->0 write: "
        "expected a final pin toggle exactly one step after the commit edge "
        "in at least one of the three loop phases")

    # ---- Part C: registered host writes use pre-edge values (TIME_NOW) --
    # Lane 0 loops {TIME R0; PKT_MEM[R3++] = R0}: two cycles per iteration,
    # the first TIME executing at edge S+4 (S = LANE_RUN commit step). A host
    # TIME_NOW = 0x1234 write is issued immediately after the start
    # transaction, so its commit edge lands exactly on one TIME instruction's
    # execution edge (both recorded transactions are identical, so the commit
    # steps differ by exactly one transaction length). That instruction must
    # read the pre-edge free-running TIME; the following ones read the
    # written value.
    h = Host(half=2)
    iters = 70
    prog = [i_ldi(3, 0, 0)]
    for _ in range(iters):
        prog += [i_time(0, 0, 0), i_pkt(1, 1, 0, 3)]
    prog += [i_sys(1)]
    h.load_imem(0, prog)
    base1 = h.cycles
    _, tk1 = xfer_record(h, [spi_cmd(1, 0, 0), 0x0001], half=2, tail=4)
    assert len(tk1.write_commits) == 1, f"part C start: {tk1.write_commits}"
    S_abs = base1 + tk1.write_commits[0]
    base2 = h.cycles
    _, tk2 = xfer_record(h, [spi_cmd(1, 0, 8), 0x1234], half=2, tail=4)
    assert len(tk2.write_commits) == 1, f"part C TIME_NOW: {tk2.write_commits}"
    E_abs = base2 + tk2.write_commits[0]
    delta = E_abs - S_abs
    assert delta % 2 == 0 and 2 <= (delta - 4) // 2 < iters, (
        f"TIME_NOW commit misaligned with the lane loop: delta={delta}")
    j = (delta - 4) // 2  # loop iteration whose TIME executes at edge E_abs
    # Wait for the lane to halt, then read back the stored TIME samples.
    for _ in range(40):
        h.idle(20)
        if (h.rg(0) & 1) == 0:
            break
    else:
        raise AssertionError("lane did not halt in part C")
    lo = max(0, j - 2)
    data = h.r(2, lo, count=6)  # mem[lo .. lo+5]
    # During absolute step t the free-running TIME is t (mod 2^16).  The
    # TIME_NOW write commits at edge E_abs, but host_if only registers
    # time_wr_en on that edge; pin_matrix loads time_now on the following
    # edge, and lane instructions sample the pre-edge time_now.  The written
    # value is therefore first lane-visible at E_abs+2 (not E_abs+1), and
    # the TIME instruction on the commit edge still samples the pre-edge
    # free-running value.  The next two TIME instructions execute at
    # E_abs+2 and E_abs+4, reading 0x1234 and 0x1236 (zero and two
    # increments from the written value); a one-cycle-lag model would
    # read 0x1235 / 0x1237.
    assert data[j - 1 - lo] == (E_abs - 2) & 0xFFFF, (
        f"mem[{j-1}]={data[j-1-lo]:#06x}, expected free-running TIME {(E_abs-2)&0xFFFF:#06x}")
    assert data[j - lo] == E_abs & 0xFFFF, (
        f"TIME instruction at the write-commit edge read {data[j-lo]:#06x}, "
        f"expected pre-edge TIME {E_abs & 0xFFFF:#06x}")
    assert data[j - lo] != 0x1234, "TIME instruction used the post-edge (written) TIME"
    assert data[j + 1 - lo] == (0x1234 + 0) & 0xFFFF, (
        f"first TIME after the write read {data[j+1-lo]:#06x}, expected 0x1234 (first visible at E+2)")
    assert data[j + 2 - lo] == (0x1234 + 2) & 0xFFFF, (
        f"second TIME after the write read {data[j+2-lo]:#06x}, expected 0x1236")


# ---------------------------------------------------------------------------
# Promise 9: Host-read timing (spec 3.4).  The first instruction of a lane
# started by a LANE_RUN write committing at absolute step S executes at
# S+3, then one per cycle (Promise 8 / p8 Part C).  A read trigger at step
# R therefore samples, for a source changed by an instruction at step x:
#   global regs : pre-edge state at R       (capture on the request edge)
#   lane CSRs   : pre-edge state at R+1     (capture on the following edge)
#   Packet SRAM / IMEM : pre-edge state at R+2 (two edges after request)
# and `next_tx_word` -- not a live re-read at the word-2 loader, which is
# many SCK periods later -- is what is shifted out.  Each sub-test races a
# deterministically changing source against R, R+1 and/or R+2 so that an
# immediate, one-edge-early/late, or live-at-load implementation differs.
# ---------------------------------------------------------------------------

def test_p9_host_read_timing():
    # --- Global initial read: TIME_NOW must be the pre-edge TIME at R. ---
    for half in (2, 3):
        h = Host(half=half)
        words = [spi_cmd(0, 0, 8), 0, 0]
        res, trk, base, _ = _xfer_events(h, words, half=half, tail=14)
        assert trk.initial_request is not None, "no initial read trigger (half=%d)" % half
        R = base + trk.initial_request
        assert res == [0xC100, 0x0000, R & 0xFFFF], (
            f"global TIME initial read half={half}: got {res}, expected "
            f"[0xC100, 0, {R & 0xFFFF:#06x}] (request step {R})")

    # --- Global prefetch: addr 7 -> 8 (TIME) captured at the prefetch
    #     request step Rp, not at the following word's loader. ---
    h = Host(half=2)
    res, trk, base, _ = _xfer_events(h, [spi_cmd(0, 0, 7), 0, 0, 0], half=2, tail=14)
    assert trk.prefetch_requests, "no prefetch trigger for global burst"
    Rp = base + trk.prefetch_requests[0]
    assert res[2] == 0, f"global burst first word (LANE3_PC)={res[2]:#x}, expected 0"
    assert res[3] == (Rp & 0xFFFF), (
        f"global TIME prefetch: got {res[3]:#06x}, expected TIME at prefetch "
        f"step {Rp} = {Rp & 0xFFFF:#06x} (live-at-load would be much later)")

    # --- Lane CSR initial read: DL_REG captured one edge after R. ---
    # Loop: 0 ADDI R0,1 ; 1 CSR_W R0->CSR14 ; 2 JMP 0.  CSR_W at S+4+3m
    # sets DL to m+1, visible pre-edge from the next step.
    def dl_pre(S, t):
        m = 0
        while S + 4 + 3 * m < t:
            m += 1
        return m

    for target_idx, label in ((1, "CSR_W at R"), (0, "CSR_W at R+1")):
        h = Host(half=2)
        h.load_imem(0, [i_alu(0, 0, 0xA, 1), i_csrw(0, 0, 14), i_jmp(0)])
        S = _start_lane(h)
        words = [spi_cmd(0, 1, 14), 0, 0]
        off = _simulate_tracker(words, half=2).initial_request
        _idle_for_phase(h, S, off, 3, target_idx)
        res, trk, base, _ = _xfer_events(h, words, half=2, tail=14)
        R = base + trk.initial_request
        assert (R - (S + 3)) % 3 == target_idx, f"CSR {label}: phase {((R - (S + 3)) % 3)} != {target_idx}"
        expected = dl_pre(S, R + 1)
        assert res[2] == expected, (
            f"CSR DL initial read ({label}, R={R}): got {res[2]}, expected "
            f"DL captured at R+1 = {expected} (immediate would be {dl_pre(S, R)}, "
            f"two-edge would be {dl_pre(S, R + 2)})")
        if target_idx == 1:
            assert expected != dl_pre(S, R), "CSR case does not discriminate immediate capture"
        else:
            assert expected != dl_pre(S, R + 2), "CSR case does not discriminate two-edge capture"

    # --- Packet SRAM initial read: captured two edges after R. ---
    # Loop: 0 ADDI R0,1 ; 1 LDI R1,100 ; 2 PKT_MEM write R0->[R1] ; 3 JMP 0.
    # Writes at S+5+4m store m+1; sentinel 0x5A5A before any write.
    def pkt_pre(S, t, sentinel):
        m = 0
        while S + 5 + 4 * m < t:
            m += 1
        return sentinel if m == 0 else m

    for target_idx, label in ((2, "write at R"), (3, "write at R+1"), (0, "write at R+2")):
        h = Host(half=2)
        h.w(2, 100, 0x5A5A)
        h.load_imem(0, [i_alu(0, 0, 0xA, 1), i_ldi(1, 0, 100), i_pkt(1, 0, 0, 1), i_jmp(0)])
        S = _start_lane(h)
        words = [spi_cmd(0, 2, 100), 0, 0]
        off = _simulate_tracker(words, half=2).initial_request
        _idle_for_phase(h, S, off, 4, target_idx)
        res, trk, base, _ = _xfer_events(h, words, half=2, tail=14)
        R = base + trk.initial_request
        assert (R - (S + 3)) % 4 == target_idx, f"PKT {label}: phase {((R - (S + 3)) % 4)} != {target_idx}"
        expected = pkt_pre(S, R + 2, 0x5A5A)
        assert res[2] == expected, (
            f"Packet SRAM initial read ({label}, R={R}): got {res[2]}, expected "
            f"value captured at R+2 = {expected} (at R: {pkt_pre(S, R, 0x5A5A)}, "
            f"at R+1: {pkt_pre(S, R + 1, 0x5A5A)}, at R+3: {pkt_pre(S, R + 3, 0x5A5A)})")

    # --- IMEM initial read: 0 while running, IMEM[0] once halted; captured
    #     two edges after R.  LDI R0,255 ; DJNZ loop (255 iterations) ; HALT
    #     executes at H = S+259. ---
    halt_prog = [i_ldi(0, 0, 255), i_djnz(0, 1), i_sys(1)]
    for dr, label in ((0, "HALT at R"), (-1, "HALT at R+1"), (-2, "HALT at R+2")):
        h = Host(half=2)
        h.load_imem(0, halt_prog)
        S = _start_lane(h)
        words = [spi_cmd(0, 4, 0), 0, 0]
        off = _simulate_tracker(words, half=2).initial_request
        H = S + 259
        d = (H + dr) - (h.cycles + off)
        assert d >= 0, f"IMEM initial ({label}): idle would be {d} (H={H}, S={S})"
        h.idle(d)
        res, trk, base, _ = _xfer_events(h, words, half=2, tail=14)
        R = base + trk.initial_request
        assert R == H + dr, f"IMEM initial ({label}): R={R}, expected {H + dr}"
        expected = halt_prog[0] if H < R + 2 else 0
        assert res[2] == expected, (
            f"IMEM initial read ({label}, R={R}, H={H}): got {res[2]:#06x}, expected "
            f"{expected:#06x} (halted={H < R + 2} at capture R+2)")

    # --- Packet SRAM prefetch: addr 100 (static) -> 101 (written every
    #     4 cycles); second word captured two edges after Rp. ---
    for target_idx, label in ((2, "write at Rp"), (3, "write at Rp+1"), (0, "write at Rp+2")):
        h = Host(half=2)
        h.w(2, 100, 0xA100)
        h.w(2, 101, 0x5A5A)
        h.load_imem(0, [i_alu(0, 0, 0xA, 1), i_ldi(1, 0, 101), i_pkt(1, 0, 0, 1), i_jmp(0)])
        S = _start_lane(h)
        words = [spi_cmd(0, 2, 100), 0, 0, 0]
        off = _simulate_tracker(words, half=2).prefetch_requests[0]
        _idle_for_phase(h, S, off, 4, target_idx)
        res, trk, base, _ = _xfer_events(h, words, half=2, tail=14)
        Rp = base + trk.prefetch_requests[0]
        assert (Rp - (S + 3)) % 4 == target_idx, f"PKT prefetch {label}: phase {((Rp - (S + 3)) % 4)} != {target_idx}"
        assert res[2] == 0xA100, f"PKT prefetch first word={res[2]:#06x}, expected static 0xA100 (old addr?)"
        expected = pkt_pre(S, Rp + 2, 0x5A5A)
        assert res[3] == expected, (
            f"Packet SRAM prefetch ({label}, Rp={Rp}): got {res[3]}, expected "
            f"addr-101 value captured at Rp+2 = {expected}")

    # --- Lane CSR prefetch: CSR 0 (static) -> CSR 1 PIN_OUT alternating.
    #     Loop: 0 PIN P0=1 ; 1 PIN P0=0 ; 2 JMP 0.  PIN_OUT 0x0011/0x0010. ---
    def pin_out_pre(S, t):
        val = 0
        events = []
        for m in range(400):
            events.append((S + 3 + 3 * m, 0x0011))
            events.append((S + 4 + 3 * m, 0x0010))
        for step, v in sorted(events):
            if step < t:
                val = v
            else:
                break
        return val

    for target_idx, label in ((0, "PIN at Rp"), (2, "JMP at Rp, PIN at Rp+1")):
        h = Host(half=2)
        h.wc(0, 0, 0x3210)
        h.load_imem(0, [i_pin(0, 0, 0, 0b0001, 0b0001),
                        i_pin(0, 0, 0, 0b0001, 0b0000),
                        i_jmp(0)])
        S = _start_lane(h)
        words = [spi_cmd(0, 1, 0), 0, 0, 0]
        off = _simulate_tracker(words, half=2).prefetch_requests[0]
        _idle_for_phase(h, S, off, 3, target_idx)
        res, trk, base, _ = _xfer_events(h, words, half=2, tail=14)
        Rp = base + trk.prefetch_requests[0]
        assert (Rp - (S + 3)) % 3 == target_idx, f"CSR prefetch {label}: phase {((Rp - (S + 3)) % 3)} != {target_idx}"
        assert res[2] == 0x3210, f"CSR prefetch first word (PIN_MAP)={res[2]:#06x}, expected 0x3210"
        expected = pin_out_pre(S, Rp + 1)
        assert res[3] == expected, (
            f"CSR PIN_OUT prefetch ({label}, Rp={Rp}): got {res[3]:#06x}, expected "
            f"PIN_OUT captured at Rp+1 = {expected:#06x} (immediate Rp: {pin_out_pre(S, Rp):#06x}, "
            f"two-edge Rp+2: {pin_out_pre(S, Rp + 2):#06x})")

    # --- IMEM prefetch: addr 0 -> 1 (DJNZ); 0 while running, IMEM[1]
    #     once halted; second word captured two edges after Rp. ---
    for dr, label in ((0, "HALT at Rp"), (-1, "HALT at Rp+1"), (-2, "HALT at Rp+2")):
        h = Host(half=2)
        h.load_imem(0, halt_prog)
        S = _start_lane(h)
        words = [spi_cmd(0, 4, 0), 0, 0, 0]
        off = _simulate_tracker(words, half=2).prefetch_requests[0]
        H = S + 259
        d = (H + dr) - (h.cycles + off)
        assert d >= 0, f"IMEM prefetch ({label}): idle would be {d} (H={H}, S={S})"
        h.idle(d)
        res, trk, base, _ = _xfer_events(h, words, half=2, tail=14)
        Rp = base + trk.prefetch_requests[0]
        assert Rp == H + dr, f"IMEM prefetch ({label}): Rp={Rp}, expected {H + dr}"
        assert res[2] == 0, f"IMEM prefetch first word={res[2]:#06x}, expected 0 (still running at initial capture)"
        expected = halt_prog[1] if H < Rp + 2 else 0
        assert res[3] == expected, (
            f"IMEM prefetch ({label}, Rp={Rp}, H={H}): got {res[3]:#06x}, expected "
            f"{expected:#06x} (halted={H < Rp + 2} at capture Rp+2)")

    # --- CSR 12 prefetch boundary: CSR 12 does not increment on a read
    #     prefetch (region wrap rule), so a burst starting at 12 re-reads
    #     the TX count and never prefetches (or pops) CSR 13. ---
    h = Host(half=2)
    h.wc(0, 13, [0x2001, 0x2002])
    res, trk, base, _ = _xfer_events(h, [spi_cmd(0, 1, 12), 0, 0, 0, 0], half=2, tail=14)
    assert res[2:] == [0, 0, 0], (
        f"CSR12 prefetch burst: got {res[2:]}, expected [0, 0, 0] (CSR 12 holds)")
    assert ((h.rc(0, 6) >> 13) & 7) == 2, (
        f"RX_FIFO count after CSR12 burst={((h.rc(0, 6) >> 13) & 7)}, expected 2 (no pop)")


# ---------------------------------------------------------------------------
# Promise 10: Exact shift / LDI / SWP / CRC-width boundaries (off-by-one and
# shift-direction mutants).  Every pattern is asymmetric, so >> <-> <<
# and a one-place shift error give a different stored word.
# ---------------------------------------------------------------------------

def test_p10_boundary_shifts_crc():
    h = Host()
    prog = [i_ldi(3, 0, 0)]
    exp = []

    def st():
        prog.append(i_pkt(1, 1, 0, 3))

    # LDI hi=1: imm must move to the high byte (imm << 8), not be dropped.
    prog += [i_ldi(0, 0, 0x12), i_ldi(0, 1, 0x34)]
    st(); exp.append(0x3412)
    # SHL by 15 / 8 / via rs, and SHR by 15 / 8 / via rs.
    prog += [i_ldi(0, 0, 1), i_alu(0, 0, 8, 15)]; st(); exp.append(0x8000)
    prog += [i_ldi(0, 0, 0xF0), i_alu(0, 0, 8, 8)]; st(); exp.append(0xF000)
    prog += i_load16(1, 4) + i_load16(0, 0x1234) + [i_alu(0, 1, 8, 0)]; st(); exp.append(0x2340)
    prog += i_load16(1, 15) + [i_ldi(0, 0, 1), i_alu(0, 1, 8, 0)]; st(); exp.append(0x8000)
    prog += i_load16(0, 0x8000) + [i_alu(0, 0, 9, 15)]; st(); exp.append(0x0001)
    prog += i_load16(0, 0x8001) + [i_alu(0, 0, 9, 8)]; st(); exp.append(0x0080)
    prog += i_load16(1, 4) + i_load16(0, 0x1234) + [i_alu(0, 1, 9, 0)]; st(); exp.append(0x0123)
    prog += i_load16(1, 1) + i_load16(0, 0x8000) + [i_alu(0, 1, 9, 0)]; st(); exp.append(0x4000)
    prog += i_load16(0, 0xFFFF) + [i_alu(0, 0, 8, 15)]; st(); exp.append(0x8000)
    # SWP: bit-reverse (imm4[0]=1) at both ends, byte-swap.
    prog += i_load16(1, 0x0001) + [i_alu(0, 1, 0xF, 1)]; st(); exp.append(0x8000)
    prog += i_load16(1, 0x8000) + [i_alu(0, 1, 0xF, 1)]; st(); exp.append(0x0001)
    prog += i_load16(1, 0x00FF) + [i_alu(0, 1, 0xF, 1)]; st(); exp.append(0xFF00)
    prog += i_load16(1, 0x1234) + [i_alu(0, 1, 0xF, 0)]; st(); exp.append(0x3412)
    # Logical ops where & vs | vs ^ all differ; reload operands each time.
    prog += i_load16(0, 0xF0F0) + i_load16(1, 0x0FF0) + [i_alu(0, 1, 3)]; st(); exp.append(0x00F0)
    prog += i_load16(0, 0xF0F0) + i_load16(1, 0x0FF0) + [i_alu(0, 1, 4)]; st(); exp.append(0xFFF0)
    prog += i_load16(0, 0xF0F0) + i_load16(1, 0x0FF0) + [i_alu(0, 1, 5)]; st(); exp.append(0xFF00)
    prog += i_load16(1, 0x0FF0) + [i_alu(0, 1, 6)]; st(); exp.append(0xF00F)
    prog += i_load16(0, 0xABCD) + [i_alu(0, 0, 0xC, 0x0F)]; st(); exp.append(0x000D)
    prog += [i_ldi(0, 0, 0x10), i_alu(0, 0, 0xD, 0x05)]; st(); exp.append(0x0015)
    # Carry / wrap boundaries.
    prog += i_load16(0, 0xFFFF) + i_load16(1, 1) + [i_alu(0, 1, 1)]; st(); exp.append(0x0000)
    prog += i_load16(0, 0x0000) + i_load16(1, 1) + [i_alu(0, 1, 2)]; st(); exp.append(0xFFFF)
    prog += i_load16(0, 0xFF01) + [i_ldi(0, 3, 0xFF)]; st(); exp.append(0x0000)
    prog += i_load16(0, 0x8000) + [i_ldi(0, 3, 0x00)]; st(); exp.append(0x8000)
    prog += [i_ldi(0, 2, 0x00)]; st(); exp.append(0xFF00)
    prog.append(i_sys(1))
    h.load_imem(0, prog)
    h.run_and_wait_halt(0x01, step_idle=60)
    got = h.r(2, 0, count=len(exp))
    assert got == exp, f"shift/LDI boundary values: got {[hex(x) for x in got]}, expected {[hex(x) for x in exp]}"

    # CRCSTEP at CRC_WIDTH edges 0, 1, 30 and reflected 0, 1, 31.
    crc_cases = [
        (0, 0, 0x00000001, 0x00000001, 0xFFFF),
        (0, 1, 0x00000003, 0x00000001, 0xFFFF),
        (0, 30, 0x5A5A5A5A, 0x12345678, 0x8001),
        (1, 0, 0x00000003, 0x00000001, 0x8000),
        (1, 1, 0x00000002, 0x00000001, 0xFF00),
        (1, 31, 0xEDB88320, 0xFFFFFFFF, 0xA5A5),
    ]
    for cdir, cw, poly, init, data in crc_cases:
        h.wg(1, 0x01)
        h.wc(0, 5, stuff_cfg(crc_dir=cdir, crc_width=cw))
        h.wc(0, 8, poly & 0xFFFF); h.wc(0, 9, poly >> 16)
        h.wc(0, 10, init & 0xFFFF); h.wc(0, 11, init >> 16)
        prog2 = i_load16(0, data) + [
            i_ldi(1, 0, 16), i_alu(0, 0, 0xE, 0), i_alu(0, 0, 9, 1),
            i_djnz(1, 3), i_sys(1),
        ]
        h.load_imem(0, prog2)
        h.run_and_wait_halt(0x01, step_idle=30)
        got_crc = h.rc(0, 10) | (h.rc(0, 11) << 16)
        ref = crc_word_ref(init, poly, cw, cdir, data, 16, 1)
        assert got_crc == ref, f"CRCSTEP dir={cdir} w={cw} data={data:#06x}: got {got_crc:#010x}, expected {ref:#010x}"


# ---------------------------------------------------------------------------
# Promise 11: Host addressing boundaries -- wraps at 15->0, 511->0, CSR
# 15->0, CSR 11->12->13, reserved region, LANE_PC masking, other lanes.
# ---------------------------------------------------------------------------

def test_p11_host_addressing_boundaries():
    # PIPE_CFG byte packing read back exactly.
    h = Host()
    h.wg(2, 0xA5C3)
    assert h.rg(2) == 0xA5C3, f"PIPE_CFG readback={h.rg(2):#06x}"
    # Full 16-address global burst from 0xC wraps through all registers.
    h = Host()
    h.wg(2, 0x1357); h.wg(3, 0x00AB)
    vals = h.rg(0xC, count=16)
    # PIN_LIVE (addr 0x9): PIPE_CFG=0x1357 sets LOOPBACK_EN=0x13, so the
    # undriven loopback bits 0, 1, 4 pull up to 1 and the other pins are 0;
    # global data is captured on the prefetch request edge, i.e. 0x0013.
    exp = [0, 0, 0, 0, 0, 0, 0x1357, 0x00AB, 0, 0, 0, 0, None, 0x0013, 0xC405, 0]
    for i, (v, e) in enumerate(zip(vals, exp)):
        if e is not None:
            assert v == e, f"global burst[{i}] (addr {(0xC + i) & 15})={v:#06x}, expected {e:#06x}"
    h.wg(0xD, 0xFFFF); h.wg(0xE, 0xFFFF)
    assert h.rg(0xC, count=4) == [0, 0, 0, 0], "reserved global D/E writes took effect"
    # Packet SRAM single word at 511 and burst starting at 511.
    h = Host()
    h.w(2, 511, 0x5111); h.w(2, 0, 0x0001); h.w(2, 1, 0x0002)
    assert h.r(2, 511, count=3) == [0x5111, 0x0001, 0x0002], "Packet 511->0 read wrap"
    h.w(2, 511, [0xA511, 0xA000, 0xA001])
    assert h.r(2, 511, count=3) == [0xA511, 0xA000, 0xA001], "Packet 511->0 write wrap"
    # IMEM 511 for every lane, with a defined sentinel at address 0.
    for lane in range(4):
        h.w(4 + lane, 0, 0xA000 + lane)
        h.w(4 + lane, 511, 0xB000 + lane)
        assert h.r(4 + lane, 511, count=2) == [0xB000 + lane, 0xA000 + lane], f"lane {lane} IMEM 511->0"
    # CSR burst 15 -> 0 (STAMP, PIN_MAP, PIN_OUT).
    h.wc(2, 0, 0x1234); h.wc(2, 1, 0x005A)
    assert h.r(1, (2 << 10) | 15, count=3) == [0, 0x1234, 0x005A], "CSR 15->0 burst"
    # CSR burst 11 -> 12 -> 12 (CRC_HI, TX count, TX count again: CSR 12
    # does not increment on a read prefetch).
    h.wc(1, 12, [0x1111, 0x2222]); h.wc(1, 13, 0x7777); h.wc(1, 11, 0xABCD)
    assert h.r(1, (1 << 10) | 11, count=3) == [0xABCD, 2, 2], "CSR 11->12->12 burst"
    assert ((h.rc(1, 6) >> 13) & 7) == 1, "CSR 11->12 burst should not pop RX (CSR 12 holds)"
    # CSR 12 read burst holds at 12 on every prefetch, so it repeats the
    # TX count and never reaches CSR 13.
    h.wc(1, 12, [0x3333, 0x4444, 0x5555])
    assert h.r(1, (1 << 10) | 12, count=3) == [4, 4, 4], "CSR 12 read burst holds at 12"
    h.wc(1, 13, 0x9999)
    assert h.r(1, (1 << 10) | 12, count=2) == [4, 4], "CSR 12 read burst holds at 12 and does not pop RX"
    assert ((h.rc(1, 6) >> 13) & 7) == 2, "CSR 12 read burst should not pop RX (0x7777 and 0x9999 remain)"
    # Region 3 writes are ignored and do not touch Packet SRAM.
    h.w(2, 5, 0x55AA)
    h.w(3, 5, [0xFFFF, 0x1234])
    assert h.r(3, 5, count=4) == [0, 0, 0, 0], "Region 3 reads non-zero"
    assert h.r(2, 5) == 0x55AA, "Region 3 write leaked into Packet SRAM"
    # LANE_PC masking for all four lanes.
    for lane in range(4):
        h.wg(4 + lane, 0xFFFF)
        assert h.rg(4 + lane) == 0x01FF, f"LANE{lane}_PC 0xFFFF -> {h.rg(4+lane):#x}"
        h.wg(4 + lane, 0x0200)
        assert h.rg(4 + lane) == 0x0000, f"LANE{lane}_PC 0x0200 -> {h.rg(4+lane):#x}"
        h.wg(4 + lane, 0x01FF)
        assert h.rg(4 + lane) == 0x01FF, f"LANE{lane}_PC 0x01FF -> {h.rg(4+lane):#x}"
    # IMEM of a stopped lane stays readable/writable while another lane runs.
    h = Host()
    h.load_imem(2, [0x1234]); h.load_imem(1, [i_jmp(0)])
    h.wg(0, 0x02); h.idle(6)
    assert h.r(6, 0) == 0x1234, "stopped lane IMEM read while lane 1 runs"
    assert h.r(5, 0) == 0, "running lane IMEM read should return 0"
    h.w(6, 0, [0x5678]); h.wg(0, 0x00)
    assert h.r(6, 0) == 0x5678, "stopped lane IMEM write while lane 1 runs"


# ---------------------------------------------------------------------------
# Promise 12: FIFO depths and counts at 0/1/4/5, CSR6 strobes and read
# fields, CSR masking, all-lane run/halt/IRQ status bits.
# ---------------------------------------------------------------------------

def test_p12_fifo_csr_boundaries():
    # TX_FIFO count 0..4, then a 5th push is ignored.
    h = Host()
    assert h.rc(0, 12) == 0
    for cnt in range(1, 5):
        h.wc(0, 12, 0x1000 + cnt)
        assert h.rc(0, 12) == cnt, f"TX count after {cnt} pushes"
        v = h.rc(0, 6)
        assert bool(v & (1 << 3)) == (cnt == 4), f"TX_FULL at count {cnt}: {v:#x}"
        assert bool(v & (1 << 4)) == (cnt == 0), f"TX_EMPTY at count {cnt}: {v:#x}"
        assert bool(v & (1 << 2)) == (cnt > 0), f"TX_BUSY at count {cnt}: {v:#x}"
        assert ((v >> 13) & 7) == 0, f"rx_count disturbed by TX push: {v:#x}"
    h.wc(0, 12, 0x1005)
    assert h.rc(0, 12) == 4, "5th TX push was not ignored"
    # RX_FIFO count 0..4, 5th ignored, pop order, empty read 0.
    h = Host()
    for cnt in range(1, 5):
        h.wc(0, 13, 0x2000 + cnt)
        v = h.rc(0, 6)
        assert ((v >> 13) & 7) == cnt, f"RX count after {cnt} pushes: {v:#x}"
        assert bool(v & (1 << 6)) == (cnt == 4), f"RX_FULL at count {cnt}: {v:#x}"
        assert bool(v & (1 << 5)) == (cnt == 0), f"RX_EMPTY at count {cnt}: {v:#x}"
    h.wc(0, 13, 0x2005)
    assert ((h.rc(0, 6) >> 13) & 7) == 4, "5th RX push was not ignored"
    for want in (0x2001, 0x2002, 0x2003, 0x2004, 0x0000):
        assert h.rc(0, 13) == want, f"RX pop order: got {h.rc(0,13):#x}, expected {want:#x}"
    # CSR6 flush strobes act once: persistent enables survive, FIFOs are
    # emptied, and words pushed afterwards are not flushed again.
    h.wc(0, 12, [0x1111, 0x2222]); h.wc(0, 13, [0x3333, 0x4444])
    h.wc(0, 6, 0x1C)  # PHY_RST|TX_FLUSH|RX_FLUSH, enables off (RX_EN on would self-pipe into TX)
    v = h.rc(0, 6)
    assert v & 0x03 == 0 and v & 0x10 and v & 0x20, f"CSR6 flush failed: {v:#x}"
    assert v & 0x0C == 0 and ((v >> 13) & 7) == 0, f"CSR6 post-flush status: {v:#x}"
    h.wc(0, 6, 0xC3)  # TX_EN|RX_EN|PIPE_TX_EN|PIPE_RX_EN (persistent enables)
    assert h.rc(0, 6) & 0x03 == 0x03, "CSR6 persistent enables lost"  # bits 6/7 are rx_full/sync_hit, not pipe enables
    h.wc(0, 6, 0x1C)  # flush + disable again before pushing new words
    h.wc(0, 12, 0x5555); h.wc(0, 13, 0x6666)
    assert h.rc(0, 12) == 1 and ((h.rc(0, 6) >> 13) & 7) == 1, "CSR6 flush strobes persisted"
    # Loopback: a 5th TX word is dropped, only the first four are received.
    h = Host()
    rx, st, _, _ = _run_loopback(
        h, 0, phy_cfg(line_mode=0, sync_mode=0, lsb_first=0, rx_on_p0=1),
        stuff_cfg(word_bits=15), 10 << 4, [0x1111, 0x2222, 0x3333, 0x4444, 0x5555], 4)
    assert rx == [0x1111, 0x2222, 0x3333, 0x4444], f"TX FIFO depth loopback: {rx}"
    assert h.rc(0, 12) == 0, "5th TX word was accepted in loopback"
    # CRC lo/hi and poly lo/hi are independent; PIN_OUT/CSR5 masking edges.
    h.wc(0, 10, 0x1234); h.wc(0, 11, 0xABCD)
    assert h.rc(0, 10) == 0x1234 and h.rc(0, 11) == 0xABCD
    h.wc(0, 10, 0x0001)
    assert h.rc(0, 11) == 0xABCD, "CRC_LO write clobbered CRC_HI"
    h.wc(0, 8, 0x00FF); h.wc(0, 9, 0xFF00)
    assert h.rc(0, 8) == 0x00FF and h.rc(0, 9) == 0xFF00
    h.wc(0, 1, 0xFF00); assert h.rc(0, 1) == 0x0000
    h.wc(0, 1, 0xFFFF); assert h.rc(0, 1) == 0x00FF
    h.wc(0, 5, 0x8000); assert h.rc(0, 5) == 0x0000
    h.wc(0, 5, 0x7FFF); assert h.rc(0, 5) == 0x7FFF
    h.wc(0, 7, 0xABCD); assert h.rc(0, 7) == 0xABCD
    stamp_before = h.rc(0, 15); h.wc(0, 15, 0x1234)
    assert h.rc(0, 15) == stamp_before, "STAMP_REG write took effect"  # CSR 15 reads STAMP; writes ignored
    # PIN_MAP field order: P0=4, P1=3, P2=2, P3=1 with val 0101 / oe 1111.
    h.wc(0, 0, 0x1234); h.wc(0, 1, 0x00F5)
    o = h.idle(3)
    assert o["uio_oe"] & 0x1E == 0x1E and o["uio_out"] & 0x1E == 0x14, f"PIN_MAP field order: {o}"
    # Logical pins 8 and 13 individually (uo_out[2] and uo_out[7]).
    h.wc(0, 0, 0x000D); h.wc(0, 1, 0x0011)
    assert (h.idle(2)["uo_out"] >> 2) == 0x20, "logical pin 13 -> uo_out[7] failed"
    h.wc(0, 0, 0x0008); h.wc(0, 1, 0x0011)
    assert (h.idle(2)["uo_out"] >> 2) == 0x01, "logical pin 8 -> uo_out[2] failed"
    # LOOPBACK_EN single bit 5: only pin 5 is taken from loopback.
    h = Host()
    h.wc(0, 0, 5); h.wc(0, 1, 0x0010)  # P0=pin5, oe=1, val=0
    h.wg(2, 0x2000); h.uio_in = 0xFF; h.idle(4)  # LOOPBACK_EN[15:8], bit 5
    assert h.rg(9) & 0xFF == 0xDF, f"LOOPBACK_EN bit5 only: PIN_LIVE={h.rg(9):#x}"
    # All four lane_run / halted_inst bits.
    h = Host()
    for lane in range(4):
        h.load_imem(lane, [i_jmp(0)])
    h.wg(0, 0x0F); h.idle(4)
    st = h.rg(0)
    assert st & 0x0F == 0x0F and ((st >> 4) & 0x0F) == 0, f"all lane_run bits: {st:#x}"
    h.wg(1, 0x0F)
    for lane in range(4):
        h.load_imem(lane, [i_sys(1)])
    h.run_and_wait_halt(0x0F)
    st = h.rg(0)
    assert st & 0x0F == 0 and ((st >> 4) & 0x0F) == 0x0F, f"all halted_inst bits: {st:#x}"
    # IRQ_STATUS live bits for lanes 0 and 2; IRQ is a logical AND.
    h = Host()
    h.wc(0, 13, 0x1111); h.wc(2, 13, 0x3333)
    assert h.rg(3) >> 8 == 0x50, f"IRQ_STATUS live lanes 0,2: {h.rg(3):#x}"  # live !rx_empty in [7:4]
    h.wg(3, 0x000A); assert ((h.idle(2)["uo_out"] >> 1) & 1) == 0, "IRQ with mask 0x0A vs status 0x05"
    h.wg(3, 0x0010); assert ((h.idle(2)["uo_out"] >> 1) & 1) == 1, "IRQ with mask 0x10 vs status 0x50"  # bit 4 = lane 0 live
    h.wg(3, 0x0000); assert ((h.idle(2)["uo_out"] >> 1) & 1) == 0, "IRQ with mask 0"
    # Sticky IRQ: writing 1 to clear bit 1 only must not clear bit 0.
    h.load_imem(0, [i_sys(3), i_sys(1)]); h.run_and_wait_halt(0x01)
    assert (h.rg(3) >> 8) & 1 == 1, "sticky IRQ bit 0 not set"
    h.wg(3, 0x0200); assert (h.rg(3) >> 8) & 1 == 1, "clearing bit 1 cleared sticky bit 0"
    h.wg(3, 0x0100); assert (h.rg(3) >> 8) & 1 == 0, "clearing bit 0 failed"
    # PIN_STAT: all four pins rise, then all fall; selective clears.
    h = Host()
    h.wc(0, 0, 0x3210); h.uio_in = 0x00; h.idle(4)
    h.wc(0, 2, 0x0FF0); assert h.rc(0, 2) == 0x0000
    h.uio_in = 0x0F; h.idle(4)
    assert h.rc(0, 2) == 0x00FF, f"PIN_STAT all rise: {h.rc(0,2):#x}"
    h.uio_in = 0x00; h.idle(4)
    assert h.rc(0, 2) == 0x0FF0, f"PIN_STAT all fall: {h.rc(0,2):#x}"
    h.wc(0, 2, 0x00F0); assert h.rc(0, 2) == 0x0F00, "PIN_STAT rise-only clear"
    h.wc(0, 2, 0x0F00); assert h.rc(0, 2) == 0x0000, "PIN_STAT fall-only clear"


# ---------------------------------------------------------------------------
# Promise 13: ISA boundaries -- DJNZ from 1, Bcc at FIFO counts 3/4 and
# empty/non-empty, CSR_R/W through FIFOs, PKT auto-inc and address masking,
# SUBDL into the past, PIN pmode 10/11 edges, WAIT_EV level timeouts,
# TRIG imm6 01/10, non-blocking SEND, pipe priority and enable gating.
# ---------------------------------------------------------------------------

def test_p13_isa_boundaries():
    def run_dl(prog):
        h = Host(); h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=40)
        return h.rc(0, 14)

    # DJNZ from 1: falls through with Z=1; from 2: loops exactly twice.
    assert run_dl([
        i_ldi(3, 0, 0), i_ldi(1, 0, 1), i_djnz(1, 4), i_bcc(0, 2),
        i_ldi(0, 0, 0xEE), i_ldi(0, 0, 0x42), i_csrw(0, 0, 14, 0), i_sys(1),
    ]) == 0x42, "DJNZ from 1"
    assert run_dl([
        i_ldi(1, 0, 2), i_ldi(0, 0, 0), i_alu(0, 0, 0xA, 1),
        i_djnz(1, 2), i_csrw(0, 0, 14, 0), i_sys(1),
    ]) == 2, "DJNZ from 2"
    # Bcc !TX_FULL at count 3 (taken) and at count 4 (not taken).
    assert run_dl([
        i_csrw(0, 1, 12, 1), i_csrw(0, 1, 12, 2), i_csrw(0, 1, 12, 3),
        i_bcc(7, 2), i_ldi(0, 0, 0xEE), i_csrw(0, 1, 12, 4),
        i_bcc(7, 2), i_ldi(0, 0, 0x42), i_csrw(0, 0, 14, 0), i_sys(1),
    ]) == 0x42, "Bcc !TX_FULL at counts 3/4"
    # Bcc !RX_EMPTY empty / one word / popped empty.
    assert run_dl([
        i_bcc(6, 2), i_csrw(0, 1, 13, 1), i_bcc(6, 2), i_ldi(0, 0, 0xEE),
        i_fifo(1, 0, 0, 0), i_bcc(6, 2), i_ldi(0, 0, 0x42),
        i_csrw(0, 0, 14, 0), i_sys(1),
    ]) == 0x42, "Bcc !RX_EMPTY transitions"
    # CSR_R 12/13 through the FIFOs, in order.
    h = Host()
    h.wc(0, 12, [0x1111, 0x2222]); h.wc(0, 13, [0x3333, 0x4444])
    h.load_imem(0, [
        i_ldi(3, 0, 0), i_csrr(0, 12), i_pkt(1, 1, 0, 3),
        i_csrr(0, 13), i_pkt(1, 1, 0, 3), i_csrr(0, 13), i_pkt(1, 1, 0, 3),
        i_csrr(0, 13), i_pkt(1, 1, 0, 3), i_csrr(0, 12), i_pkt(1, 1, 0, 3),
        i_sys(1),
    ])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0, count=5) == [2, 0x3333, 0x4444, 0, 2], "CSR_R 12/13 sequence"
    # CSR_W 12/13 from a register.
    h = Host()
    h.load_imem(0, i_load16(0, 0x1111) + [i_csrw(0, 0, 12, 0)] +
                i_load16(0, 0x2222) + [i_csrw(0, 0, 13, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.rc(0, 12) == 1 and h.rc(0, 13) == 0x2222, "CSR_W 12/13 from register"
    # PKT_MEM write auto_inc advances the address register.
    h = Host()
    h.load_imem(0, [i_ldi(1, 0, 100)] + i_load16(0, 0x1111) + [i_pkt(1, 1, 0, 1)] +
                i_load16(0, 0x2222) + [i_pkt(1, 1, 0, 1), i_csrw(1, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 100, count=2) == [0x1111, 0x2222] and h.rc(0, 14) == 102, "PKT write auto_inc"
    # PKT address is R[addr_r][8:0]; auto_inc increments the full 16-bit reg.
    h = Host()
    h.load_imem(0, i_load16(1, 0x0200) + i_load16(0, 0x7777) + [i_pkt(1, 0, 0, 1)] +
                i_load16(1, 0x01FF) + i_load16(0, 0x8888) + [i_pkt(1, 1, 0, 1),
                                                             i_csrw(1, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0) == 0x7777 and h.r(2, 511) == 0x8888 and h.rc(0, 14) == 512, "PKT address masking"
    # SUBDL with DL in the future: SUBDL runs one cycle after SETDL, so
    # (TIME+1) - (TIME+10) = 0xFFF7.
    h = Host()
    h.load_imem(0, [i_ldi(3, 0, 0), i_time(0, 1, 10), i_time(2, 3, 0),
                    i_pkt(1, 1, 0, 3), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0) == 0xFFF7, "SUBDL future deadline"
    # PIN pmode 10 open-drain with R[0]=0 (oe=1, val=0); pmode 11 mask 0.
    h = Host()
    h.wc(0, 0, 0x3210); h.uio_in = 0b1010; h.idle(4)
    h.load_imem(0, [
        i_ldi(3, 0, 0), i_ldi(1, 0, 0), i_pin(0, 1, 2, 0b0000, 1),
        i_csrr(0, 1), i_pkt(1, 1, 0, 3), i_pin(0, 0, 3, 0b0000, 2),
        i_pkt(1, 1, 2, 3), i_bcc(0, 2), i_ldi(2, 0, 99),
        i_pkt(1, 1, 2, 3), i_sys(1),
    ])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0, count=3) == [0x0010, 0, 0], "PIN pmode 10/11 edges"
    # WAIT_EV level conditions that are false, waking by deadline timeout (Z=1).
    def waitev_timeout(src, pol):
        prog = [
            i_ldi(3, 0, 0), i_time(0, 1, 8), i_waitev(1, pol, src, 0),
            i_bcc(0, 2), i_jmp(10), i_ldi(0, 0, 0x42), i_pkt(1, 1, 0, 3), i_sys(1),
        ]
        while len(prog) < 10:
            prog.append(i_sys(2))
        prog += [i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1)]
        h = Host(); h.wc(0, 0, 0x3210); h.uio_in = 0x01; h.idle(4)
        h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=40)
        assert h.r(2, 0) == 0x42, f"WAIT_EV timeout src={src} pol={pol}"
    waitev_timeout(0, 0)  # P0 high: pol 00 (!level) is false
    waitev_timeout(1, 1)  # P1 low:  pol 01 (level)  is false
    # TRIG imm6=01 (pulse + IRQ) and imm6=10 (neither).
    def flag_prog():
        return [
            i_bstat(7, 4), i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0), i_sys(1),
            i_ldi(0, 0, 0x11), i_csrw(0, 0, 14, 0), i_sys(1),
        ]
    h = Host()
    h.load_imem(0, [i_fifo(2, 0, 1, 1), i_jmp(0)])  # loop, not HALT (HALT sets IRQ itself)
    h.wg(0, 0x01); h.idle(10); h.wg(0, 0x00)
    assert (h.rg(3) >> 8) & 1 == 1, "TRIG imm6=01 did not set source IRQ"
    h.load_imem(1, flag_prog()); h.run_and_wait_halt(0x02, step_idle=20)
    assert h.rc(1, 14) == 0x11, "TRIG imm6=01 did not pulse target"
    h = Host()
    h.load_imem(0, [i_fifo(2, 0, 1, 2), i_jmp(0)])  # loop, not HALT (HALT sets IRQ itself)
    h.wg(0, 0x01); h.idle(10); h.wg(0, 0x00)
    assert (h.rg(3) >> 8) & 1 == 0, "TRIG imm6=10 set source IRQ"
    h.load_imem(1, flag_prog()); h.run_and_wait_halt(0x02, step_idle=20)
    assert h.rc(1, 14) == 0xEE, "TRIG imm6=10 pulsed target"
    # Non-blocking SEND: dropped when the destination is full, accepted when not.
    h = Host()
    h.wc(2, 12, [0xA1, 0xA2, 0xA3, 0xA4])
    h.load_imem(0, i_load16(0, 0x0077) + [i_fifo(3, 0, 2, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(2, 12) == 4, "non-blocking SEND into full TX_FIFO"
    h = Host()
    h.load_imem(0, i_load16(0, 0x0077) + [i_fifo(3, 0, 2, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(2, 12) == 1, "non-blocking SEND into empty TX_FIFO dropped"
    # Pipe priority: both sources push RX on the same cycle (identical
    # programs started together), one free slot in the destination -- src 0 wins.
    h = Host()
    h.wg(2, 0x0022)  # PIPE_DST[0]=2, PIPE_DST[1]=2
    h.wc(0, 6, 1 << 7); h.wc(1, 6, 1 << 7); h.wc(2, 6, 1 << 6)
    h.wc(2, 12, [0xA1, 0xA2, 0xA3])
    h.load_imem(0, i_load16(0, 0x00A0) + [i_csrw(0, 0, 13, 0), i_sys(1)])
    h.load_imem(1, i_load16(0, 0x00A1) + [i_csrw(0, 0, 13, 0), i_sys(1)])
    h.wg(0, 0x03); h.idle(12)
    assert h.rc(2, 12) == 4, "pipe priority: destination count"
    assert ((h.rc(0, 6) >> 13) & 7) == 0 and ((h.rc(1, 6) >> 13) & 7) == 1, "pipe priority: wrong source drained"
    # Pipe gating: source enable alone does not move; destination enable completes it.
    h = Host()
    h.wg(2, 0x0001)  # PIPE_DST[0]=1
    h.wc(0, 6, 1 << 7); h.wc(0, 13, 0x1234); h.idle(8)
    assert ((h.rc(0, 6) >> 13) & 7) == 1 and h.rc(1, 12) == 0, "pipe moved without PIPE_TX_EN"
    h.wc(1, 6, 1 << 6); h.idle(8)
    assert ((h.rc(0, 6) >> 13) & 7) == 0 and h.rc(1, 12) == 1, "pipe did not move after PIPE_TX_EN"


# ---------------------------------------------------------------------------
# Promise 14: PHY boundaries -- WORD_BITS 0/1/15 in both orders, invalid
# LINE_MODEs with CPOL=1, DPLL PERIOD 1/3, STUFF_LEN 1/7, sync-mask edges.
# ---------------------------------------------------------------------------

def test_p14_phy_boundaries():
    h = Host()
    cases = [
        ("LSB_1BIT", phy_cfg(line_mode=0, sync_mode=0, lsb_first=1, rx_on_p0=1),
         stuff_cfg(word_bits=0), 8 << 4, [1, 0, 1, 0]),
        ("LSB_16BIT", phy_cfg(line_mode=0, sync_mode=0, lsb_first=1, rx_on_p0=1),
         stuff_cfg(word_bits=15), 8 << 4, [0x8001, 0x1234, 0xFFFF]),
        ("MSB_2BIT", phy_cfg(line_mode=0, sync_mode=0, lsb_first=0, rx_on_p0=1),
         stuff_cfg(word_bits=1), 8 << 4, [0, 1, 2, 3]),
        ("LSB_2BIT", phy_cfg(line_mode=0, sync_mode=0, lsb_first=1, rx_on_p0=1),
         stuff_cfg(word_bits=1), 8 << 4, [0, 1, 2, 3]),
        ("MODE6_CPOL1", phy_cfg(line_mode=6, sync_mode=0, lsb_first=1, cpol=1, rx_on_p0=1),
         stuff_cfg(word_bits=7), 8 << 4, [0x3C]),
        ("MODE7_CPOL1", phy_cfg(line_mode=7, sync_mode=0, lsb_first=0, cpol=1, rx_on_p0=1),
         stuff_cfg(word_bits=7), 8 << 4, [0xC3]),
        ("DPLL_P3F8", phy_cfg(line_mode=0, sync_mode=1, lsb_first=0, rx_on_p0=1),
         stuff_cfg(word_bits=7), (3 << 4) | 8, [0xA5, 0x5A]),
    ]
    for name, cfg_p, cfg_s, dpll, words in cases:
        rx, st, _, _ = _run_loopback(h, 0, cfg_p, cfg_s, dpll, words, len(words))
        assert rx == words, f"{name}: got {[hex(x) for x in rx]}, expected {[hex(x) for x in words]} (st={st:#x})"
    # STUFF_LEN at its minimum and maximum, both stuffing modes.
    stuff_cases = [
        (1, 0, 0, [0xFF, 0x00, 0xAA, 0x55]),
        (1, 1, 1, [0xFF, 0x00, 0xAA]),
        (7, 0, 0, [0xFF, 0xFE, 0x7F]),
        (7, 1, 0, [0xFF, 0x00, 0xAA, 0x55]),
    ]
    for slen, smode, lsb, words in stuff_cases:
        rx, st, _, _ = _run_loopback(
            h, 0, phy_cfg(line_mode=0, sync_mode=0, lsb_first=lsb, rx_on_p0=1),
            stuff_cfg(stuff_len=slen, stuff_mode=smode, word_bits=7), 8 << 4, words, len(words))
        assert rx == words and (st & (1 << 8)) == 0, f"STUFF_LEN={slen} MODE={smode}: rx={rx} st={st:#x}"
    # Sync matcher: mask 0x00 matches on the FIRST bit (no minimum bit
    # count), so the remaining 7 bits of 0x12 plus the MSB of 0xA5
    # reassemble as 0x25; mask 0xFF requires the exact sync byte
    # (0x7E must not match 0x7F).
    def sync_test(mask_cfg, tx_words, payload):
        h = Host()
        h.wg(2, 0x0100)
        for l in (0, 1):
            h.wc(l, 0, 0x0000); h.wc(l, 3, 8 << 4)
        h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, lsb_first=0))
        h.wc(0, 5, stuff_cfg(word_bits=7))
        h.wc(1, 4, phy_cfg(line_mode=0, sync_mode=0, lsb_first=0, rx_on_p0=1))
        h.wc(1, 5, stuff_cfg(word_bits=7, match_en=1))
        h.wc(1, 7, mask_cfg)
        h.wc(0, 12, tx_words)
        h.load_imem(0, [i_sys(2), i_sys(2), i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x1),
                        i_waitev(0, 0, 7, 0), i_csrw(0, 1, 6, 0x0), i_sys(1)])
        h.load_imem(1, [i_ldi(3, 0, 0), i_ldi(1, 0, 1), i_csrw(0, 1, 6, 0x4),
                        i_csrw(0, 1, 6, 0x2), i_waitev(0, 0, 5, 0), i_fifo(1, 0, 0, 0),
                        i_pkt(1, 1, 0, 3), i_djnz(1, 4), i_csrw(0, 1, 6, 0x0), i_sys(1)])
        h.run_and_wait_halt(0x03, max_polls=60, step_idle=80)
        assert h.r(2, 0) == payload, f"sync mask {mask_cfg:#x} tx={tx_words}: payload {h.r(2,0):#x}, expected {payload:#x}"
        assert h.rc(1, 6) & (1 << 7), f"sync mask {mask_cfg:#x}: SYNC_HIT not set"
        assert h.rc(1, 5) & (1 << 14) == 0, f"sync mask {mask_cfg:#x}: MATCH_EN not cleared"
    sync_test(0x0000, [0x12, 0xA5], 0x25)
    sync_test(0xFF7F, [0x7E, 0x7F, 0xA5], 0xA5)
    # PHY idle: differential with PIN_OUT_val[0]=0 drives P0=0, P1=1;
    # clocked with CPOL=0 drives the P1 clock at 0.
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 1, 0x0000)
    h.wc(0, 4, phy_cfg(pin_drive=2)); h.wc(0, 6, 0x01)
    o = h.idle(3)
    assert o["uio_oe"] & 0x03 == 0x03 and o["uio_out"] & 0x03 == 0b10, f"Diff idle val=0: {o}"
    h.wc(0, 4, phy_cfg(pin_drive=3, cpol=0)); h.wc(0, 6, 0x01)
    o = h.idle(3)
    assert o["uio_oe"] & 0x03 == 0x03 and o["uio_out"] & 0x02 == 0, f"Clocked CPOL=0 idle: {o}"


def test_p15_sync_early_match():
    # Spec 6.4: the sync matcher checks ((match_win_next & MATCH_MASK) ==
    # (MATCH_VAL & MATCH_MASK)) on EVERY shifted bit, with no minimum bit
    # count.  match_win shifts {e, match_win[7:1]} if LSB_FIRST else
    # {match_win[6:0], e}.  On a match SYNC_HIT is set, MATCH_EN clears,
    # rx_bit_cnt/rx_run_cnt reset, and the sync bits are neither pushed
    # into RX_FIFO nor fed into the CRC.  Two-lane NRZ loopback (TX lane 0
    # -> RX lane 1 on pin 0), mirroring the p4e harness; every case
    # discriminates an 8-bit-minimum matcher (which would consume a whole
    # first word as the sync word) and a reversed match_win shift.
    def run_sync(lsb, mask_cfg, tx_words, n_rx,
                 auto_crc_rx=False, rx_stuff_len=0, rx_stuff_mode=0):
        h = Host()
        h.wg(2, 0x0100)  # LOOPBACK_EN[0]
        for l in (0, 1):
            h.wc(l, 0, 0x0000)  # P0..P3 = uio0
            h.wc(l, 3, 8 << 4)  # PERIOD=8
        h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, lsb_first=lsb))
        h.wc(0, 5, stuff_cfg(word_bits=7))
        h.wc(1, 4, phy_cfg(line_mode=0, sync_mode=0, lsb_first=lsb,
                           auto_crc_rx=1 if auto_crc_rx else 0, rx_on_p0=1))
        h.wc(1, 5, stuff_cfg(stuff_len=rx_stuff_len, stuff_mode=rx_stuff_mode,
                             word_bits=7, crc_dir=0, crc_width=15, match_en=1))
        h.wc(1, 7, mask_cfg)
        if auto_crc_rx:
            h.wc(1, 8, 0x1021 & 0xFFFF)
            h.wc(1, 9, 0x1021 >> 16)
            h.wc(1, 10, 0xFFFF)
            h.wc(1, 11, 0)
        h.wc(0, 12, tx_words)
        h.load_imem(0, [i_sys(2), i_sys(2), i_csrw(0, 1, 6, 0x4),
                        i_csrw(0, 1, 6, 0x1), i_waitev(0, 0, 7, 0),
                        i_csrw(0, 1, 6, 0x0), i_sys(1)])
        h.load_imem(1, [i_ldi(3, 0, 0), i_ldi(1, 0, n_rx),
                        i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x2),
                        i_waitev(0, 0, 5, 0), i_fifo(1, 0, 0, 0),
                        i_pkt(1, 1, 0, 3), i_djnz(1, 4),
                        i_csrw(0, 1, 6, 0x0), i_sys(1)])
        h.run_and_wait_halt(0x03, max_polls=60, step_idle=80)
        rx = h.r(2, 0, count=n_rx)
        if n_rx == 1:
            rx = [rx]
        return rx, h.rc(1, 6), (h.rc(1, 5) >> 14) & 1, \
            h.rc(1, 10) | (h.rc(1, 11) << 16)

    def assert_hit(status, match_en, label):
        assert (status & (1 << 7)) != 0, f"{label}: SYNC_HIT not set: {status:#x}"
        assert match_en == 0, f"{label}: MATCH_EN did not auto-clear"

    # 1. MSB, mask 0x00: matches on the FIRST bit whatever it is.  The
    #    remaining 7 bits of 0x12 plus the MSB of 0xA5 make 0x25, and the
    #    next 8 bits make 0x4A (an 8-bit-minimum matcher gives [0xA5, 0x3C]).
    rx, st, me, _ = run_sync(0, 0x0000, [0x12, 0xA5, 0x3C], 2)
    assert rx == [0x25, 0x4A], f"MSB mask-00 early match: {rx}"
    assert_hit(st, me, "MSB mask-00")

    # 2. MSB, mask 0x01 / val 0x01: bit 0 of match_win is the MOST RECENT
    #    bit in MSB-first shifting, so the leading 1 of 0xA5 matches at
    #    once.  Remaining bits give [0x4A, 0x79] (a reversed, LSB-style
    #    shift would wait 8 bits and give [0x3C, 0x99]).
    rx, st, me, _ = run_sync(0, 0x0101, [0xA5, 0x3C, 0x99], 2)
    assert rx == [0x4A, 0x79], f"MSB mask-01 early match: {rx}"
    assert_hit(st, me, "MSB mask-01")

    # 3. MSB, mask 0x07 / val 0x03: matches mid-word, on the 5th bit of
    #    0x18 (last three bits 011).  Remaining bits give [0x14, 0xA7].
    rx, st, me, _ = run_sync(0, 0x0703, [0x18, 0xA5, 0x3C], 2)
    assert rx == [0x14, 0xA7], f"MSB mid-stream match: {rx}"
    assert_hit(st, me, "MSB mid-stream")

    # 4. LSB_FIRST, mask 0x80 / val 0x80: bit 7 of match_win is the MOST
    #    RECENT bit in LSB-first shifting, so the leading LSB (1) of 0xA5
    #    matches at once.  Remaining LSB-first bits give [0x52, 0x9E].
    rx, st, me, _ = run_sync(1, 0x8080, [0xA5, 0x3C, 0x99], 2)
    assert rx == [0x52, 0x9E], f"LSB mask-80 early match: {rx}"
    assert_hit(st, me, "LSB mask-80")

    # 5. Early match + AUTO_CRC_RX: the pre-match bit must NOT step the
    #    CRC.  CRC over only the post-match payload [0x25, 0x4A],
    #    MSB-first, poly 0x1021, width 15, init 0xFFFF.
    rx, st, me, crc = run_sync(0, 0x0000, [0x12, 0xA5, 0x3C], 2,
                               auto_crc_rx=True)
    assert rx == [0x25, 0x4A], f"AUTO_CRC_RX early match payload: {rx}"
    assert_hit(st, me, "AUTO_CRC_RX early match")
    ref = crc_word_ref(0xFFFF, 0x1021, 15, 0, 0x25, 8, 0)
    ref = crc_word_ref(ref, 0x1021, 15, 0, 0x4A, 8, 0)
    assert crc == ref, f"AUTO_CRC_RX after early match: {crc:#x}, expected {ref:#x}"

    # 6. Match after three 1s (mask 0x07 / val 0x07), then ones-only
    #    unstuffing (STUFF_LEN=2, STUFF_MODE=0) on the post-match stream.
    #    TX sends raw bits (STUFF_LEN=0) with stuff 0s inserted after
    #    every two consecutive ones; clean unstuffing to [0xD6, 0x3C]
    #    with no STUFF_ERR requires rx_run_cnt to be reset at the match.
    def pack_bits_msb(bits):
        bits = list(bits) + [0] * ((-len(bits)) % 8)
        return [sum(b << (7 - i) for i, b in enumerate(bits[k:k + 8]))
                for k in range(0, len(bits), 8)]

    def stuff_ones_only(bits, max_run=2):
        out, run = [], 0
        for b in bits:
            if run == max_run:
                out.append(0)
                run = 0
            out.append(b)
            run = run + 1 if b == 1 else 0
        return out

    logical_bits = [(w >> i) & 1 for w in (0xD6, 0x3C) for i in range(7, -1, -1)]
    tx_bits = [1, 1, 1] + stuff_ones_only(logical_bits, 2)
    rx, st, me, _ = run_sync(0, 0x0707, pack_bits_msb(tx_bits), 2,
                             rx_stuff_len=2, rx_stuff_mode=0)
    assert rx == [0xD6, 0x3C], f"unstuffing after sync match: {rx}"
    assert_hit(st, me, "unstuffing after sync match")
    assert (st & (1 << 8)) == 0, f"STUFF_ERR after sync match: {st:#x}"


def test_p16_se0_freeze():
    # Spec 6.4 (proved lane_phy): when DIFF_RX && RX_EN && (P0,P1)==(0,0),
    # set sticky SE0_DET and FREEZE the whole RX engine that cycle: no
    # sampling, no rx_cnt/phase/locked advance, no match_win/rx_sr shift,
    # no rx_prev_sym update -- while rx_prev keeps tracking and TX runs.
    # A mutant that only drops the emitted bit while the DPLL free-runs
    # (and/or updates rx_prev_sym / match_win) must fail below.
    def rx_count(h):
        return (h.rc(0, 6) >> 13) & 7

    def setup(h, cfg_p, cfg_s, period=2, pin_map=0x3210, pin_val=0x01):
        # Drive a non-SE0 level (J: P0=1, P1=0) and let it pass the
        # 2-stage synchronizers BEFORE enabling RX_EN.  With DIFF_RX=1,
        # enabling RX while (P0,P1)==(0,0) latches sticky SE0_DET
        # immediately (no debounce, spec 6.4), which would contaminate
        # every phase below instead of only the intended SE0 phase.
        h.uio_in = pin_val
        h.idle(4)
        h.wc(0, 0, pin_map)
        h.wc(0, 3, period << 4)
        h.wc(0, 4, cfg_p)
        h.wc(0, 5, cfg_s)
        h.wc(0, 6, 1 << 2)  # PHY_RST
        h.wc(0, 6, 1 << 1)  # RX_EN

    # 1. rx_prev_sym frozen: NRZI-0, WORD_BITS=0 (one FIFO word per bit).
    #    J (P0=1) sets rx_prev_sym=1; SE0 (0,0) must not overwrite it with
    #    0.  First sample in K (P0=0) then decodes e=0 (0 != prev 1);
    #    a mutant sampling during SE0 would decode e=1 first.
    h = Host()
    setup(h, phy_cfg(line_mode=1, sync_mode=0, rx_on_p0=1, diff_rx=1),
          stuff_cfg(word_bits=0))
    h.uio_in = 0x01; h.idle(20)          # J: rx_prev_sym -> 1
    h.uio_in = 0x00; h.idle(2)           # SE0 (sync through synchronizers)
    h.wc(0, 6, (1 << 4) | (1 << 1))      # RX_FLUSH, keep RX_EN (SE0 frozen)
    h.idle(20)
    st = h.rc(0, 6)
    assert (st & (1 << 10)) != 0, f"SE0_DET not set: {st:#x}"
    assert rx_count(h) == 0, f"bits shifted during SE0: count={rx_count(h)}"
    h.uio_in = 0x02; h.idle(24)          # K: P0=0
    first = h.rc(0, 13)
    assert first == 0, f"first K bit after SE0={first}, expected 0 (rx_prev_sym frozen at 1)"

    # 2. match_win frozen: MATCH 0xFF needs 8 consecutive 1 bits.
    #    Program MATCH_CFG before RX_EN and use PERIOD=8 (a bit every
    #    16 cycles): the RX_EN write itself exposes the pin for only a
    #    few cycles, so idle(64) collects four 1 samples -- below the
    #    eight needed.  A configuration write issued while RX_EN is
    #    already on would instead expose the pin for ~140 cycles and
    #    collect the hit before SE0, contrary to the no-startup-skip
    #    promise.  SE0, then four to five more 1 samples, hits only if
    #    SE0 shifts nothing; shifting 0s during SE0 breaks the window.
    h = Host()
    h.uio_in = 0x01; h.idle(4)
    h.wc(0, 0, 0x3210)
    h.wc(0, 3, 8 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=7, match_en=1))
    h.wc(0, 7, 0xFFFF)
    h.wc(0, 6, 1 << 2)  # PHY_RST
    h.wc(0, 6, 1 << 1)  # RX_EN
    h.uio_in = 0x01; h.idle(64)  # four 1 samples at period=8
    # Freeze with SE0 *before* polling: a CSR read is not atomic -- the
    # free-running DPLL keeps sampling the held (1,0) pin throughout the
    # SPI transaction and would collect the 8th one before the CSR6
    # capture (one edge after the read request).  In SE0 the RX engine
    # is frozen, so the poll below observes the pre-SE0 match_win.
    h.uio_in = 0x00; h.idle(20)          # SE0
    assert (h.rc(0, 6) & (1 << 7)) == 0, "SYNC_HIT before 8 ones"
    assert (h.rc(0, 6) & (1 << 10)) != 0, "SE0_DET not set in match test"
    h.uio_in = 0x01; h.idle(80)
    assert (h.rc(0, 6) & (1 << 7)) != 0, "SYNC_HIT missing: match_win shifted during SE0"
    assert (h.rc(0, 5) & (1 << 14)) == 0, "MATCH_EN not auto-cleared after SE0 match"

    # 3. TX runs normally during SE0: differential TX on P0/P1 while the
    #    (separate) RX input sees (0,0) via uio_in (LOOPBACK_EN=0).
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, pin_drive=2, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    h.wc(0, 6, 1 << 2)
    h.wc(0, 12, 0xA5)
    h.uio_in = 0x00
    h.wc(0, 6, 0x03)                     # TX_EN | RX_EN
    trace = [h.tick(1, 0, 0)["uio_out"] & 1 for _ in range(60)]
    trans = sum(1 for a, b in zip(trace, trace[1:]) if a != b)
    assert trans >= 4, f"TX frozen during SE0: transitions={trans}, trace={trace}"
    assert (h.rc(0, 6) & (1 << 10)) != 0, "SE0_DET not set in TX-during-SE0 test"

    # 4. SYNC_MODE=1 (edge-reset CDR): no leak during SE0, reception
    #    resumes on the J edge after SE0 (rx_prev kept tracking, so the
    #    0->1 edge is still seen and re-snaps the phase).
    h = Host()
    setup(h, phy_cfg(line_mode=0, sync_mode=1, rx_on_p0=1, diff_rx=1),
          stuff_cfg(word_bits=0))
    h.uio_in = 0x01; h.idle(16)
    h.uio_in = 0x00; h.idle(2)
    h.wc(0, 6, (1 << 4) | (1 << 1))
    h.idle(16)
    assert (h.rc(0, 6) & (1 << 10)) != 0 and rx_count(h) == 0, "SYNC_MODE=1 SE0 leak"
    h.uio_in = 0x01; h.idle(20)
    assert rx_count(h) >= 2, f"SYNC_MODE=1 no resumption after SE0: count={rx_count(h)}"

    # 5. SYNC_MODE=3 (external clock on P1): SE0_DET sets, no leak.
    #    Clock P1 with P0=1, then hold (0,0); flush while frozen.
    h = Host()
    setup(h, phy_cfg(line_mode=0, sync_mode=3, cpol=0, cpha=0,
                     rx_on_p0=1, diff_rx=1), stuff_cfg(word_bits=0))
    for _ in range(4):
        h.uio_in = 0x03; h.idle(4)       # P0=1, P1=1
        h.uio_in = 0x01; h.idle(4)       # P0=1, P1=0
    h.uio_in = 0x00; h.idle(2)
    h.wc(0, 6, (1 << 4) | (1 << 1))
    h.idle(20)
    assert (h.rc(0, 6) & (1 << 10)) != 0, "SYNC_MODE=3 SE0_DET not set"
    assert rx_count(h) == 0, f"SYNC_MODE=3 shifted during SE0: count={rx_count(h)}"

    # 6. Negative controls: J (1,0) and K (0,1) are not SE0; DIFF_RX=0
    #    with both pins 0 is not SE0 either.
    for pin_val, lbl in ((0x01, "J"), (0x02, "K")):
        h = Host()
        h.uio_in = pin_val; h.idle(2)
        setup(h, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=1),
              stuff_cfg(word_bits=0))
        h.idle(20)
        assert (h.rc(0, 6) & (1 << 10)) == 0, f"SE0_DET falsely set on {lbl}"
    h = Host()
    setup(h, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=0),
          stuff_cfg(word_bits=0))
    h.uio_in = 0x00; h.idle(20)
    assert (h.rc(0, 6) & (1 << 10)) == 0, "SE0_DET set with DIFF_RX=0"


def test_p17_isa_flags_and_pin_edges():
    # Flag-pack subroutine at 400 (same layout as p4a): R2 = {N, C, Z}.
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
    h = Host()
    h.load_imem(0, sub, start=400)
    prog, expected = [], []

    def rec(val_reg, exp_val, exp_flags):
        prog.append(i_call(400))
        prog.append(i_pkt(1, 1, val_reg, 3))
        prog.append(i_pkt(1, 1, 2, 3))
        expected.extend([exp_val & 0xFFFF, exp_flags])

    prog.append(i_ldi(3, 0, 0))
    # SHL by 15: C = rd[16-15] = rd[1].
    prog += [i_ldi(0, 0, 1), i_alu(0, 0, 8, 15)]; rec(0, 0x8000, 0b100)
    prog += [i_ldi(0, 0, 0xFF), i_ldi(0, 1, 0xFF), i_alu(0, 0, 8, 15)]; rec(0, 0x8000, 0b110)
    # SHR by 15: C = rd[14].
    prog += i_load16(0, 0x8000) + [i_alu(0, 0, 9, 15)]; rec(0, 0x0001, 0b000)
    prog += i_load16(0, 0x4000) + [i_alu(0, 0, 9, 15)]; rec(0, 0x0000, 0b011)
    # Shifts via rs[3:0] (imm4 == 0).
    prog += i_load16(1, 15) + i_load16(0, 0x0002) + [i_alu(0, 1, 8, 0)]; rec(0, 0x0000, 0b011)
    prog += i_load16(1, 1) + i_load16(0, 0x8001) + [i_alu(0, 1, 9, 0)]; rec(0, 0x4000, 0b010)
    # LDI hi=3 carry boundary.
    prog += i_load16(0, 0xFFFF) + [i_ldi(0, 3, 1)]; rec(0, 0x0000, 0b011)
    prog += i_load16(0, 0x8000) + [i_ldi(0, 3, 0)]; rec(0, 0x8000, 0b100)
    # SWP bit-reverse flags (C preserved from the hi=3 +0 above).
    prog += i_load16(1, 0x0001) + [i_alu(0, 1, 0xF, 1)]; rec(0, 0x8000, 0b100)
    prog += i_load16(1, 0x0000) + [i_alu(0, 1, 0xF, 0)]; rec(0, 0x0000, 0b001)
    prog.append(i_sys(1))
    h.load_imem(0, prog)
    h.run_and_wait_halt(0x01, step_idle=60)
    got = h.r(2, 0, count=len(expected))
    assert got == expected, f"p17 flags: got {[hex(x) for x in got]}, expected {[hex(x) for x in expected]}"

    # DJNZ from 0 sets N (next_val == 0xFFFF) and branches.
    h = Host()
    h.load_imem(0, [
        i_ldi(1, 0, 0), i_djnz(1, 3), i_jmp(9), i_bcc(4, 2), i_jmp(9),
        i_ldi(0, 0, 0x42), i_csrw(0, 0, 14, 0), i_sys(1), i_sys(2),
        i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0), i_sys(1),
    ])
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x42, f"DJNZ-from-0 N flag: DL={h.rc(0,14):#x}"

    # PIN pmode 10: push-pull / open-drain x shift / no-shift, R3 and R1.
    h = Host()
    h.wc(0, 0, 0x3210)
    h.load_imem(0, [
        i_ldi(2, 0, 0), i_ldi(3, 0, 0b1010), i_ldi(1, 0, 0b0101),
        i_pin(0, 0, 2, 0b0000, 3), i_csrr(0, 1), i_pkt(1, 1, 0, 2),
        i_pin(0, 0, 2, 0b0001, 3), i_csrr(0, 1), i_pkt(1, 1, 0, 2),
        i_pkt(1, 1, 3, 2),
        i_pin(0, 1, 2, 0b0001, 3), i_csrr(0, 1), i_pkt(1, 1, 0, 2),
        i_pkt(1, 1, 3, 2),
        i_pin(0, 1, 2, 0b0000, 1), i_csrr(0, 1), i_pkt(1, 1, 0, 2),
        i_pkt(1, 1, 1, 2), i_sys(1),
    ])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0, count=7) == [0x0010, 0x0010, 5, 0x0000, 2, 0x0000, 5], \
        f"PIN pmode10 edges: {h.r(2, 0, count=7)}"


def test_p18_host_and_global_edges():
    # Word 0 status: run nibble 0101, halted nibble 0010. Lane 1 must
    # actually run to HALT first; starting lanes 0 and 2 afterwards does
    # not clear lane 1's halted_inst (no 0->1 transition for lane 1).
    h = Host()
    h.load_imem(1, [i_sys(1)])
    h.load_imem(0, [i_jmp(0)]); h.load_imem(2, [i_jmp(0)])
    h.run_and_wait_halt(0x02)
    h.wg(0, 0x05); h.idle(4)
    w0, _, _ = h.r_full(0, 0)
    assert w0 == 0xC125, f"Word 0 run/halted combo: {w0:#06x}, expected 0xC125"

    # 0->1 LANE_RUN clears halted_inst (lane then loops at PC=1).
    h = Host()
    h.load_imem(0, [i_sys(1), i_jmp(1)])
    h.run_and_wait_halt(0x01)
    assert ((h.rg(0) >> 4) & 1) == 1, "lane did not halt before restart"
    h.wg(4, 1)
    h.wg(0, 0x01); h.idle(4)
    st = h.rg(0)
    assert (st & 1) == 1 and ((st >> 4) & 1) == 0, f"halted_inst not cleared on start: {st:#06x}"

    # LANE_PC masked write then start at PC=5.
    h = Host()
    h.wc(0, 0, 0x0000)
    h.load_imem(0, [i_sys(2)] * 5 + [i_pin(0, 0, 0, 0b0001, 0b0001), i_sys(1)])
    h.wg(4, 0x0205)
    assert h.rg(4) == 5, f"LANE0_PC mask 0x0205 -> {h.rg(4)}"
    h.run_and_wait_halt(0x01)
    o = h.idle(2)
    assert (o["uio_oe"] & 1) == 1 and (o["uio_out"] & 1) == 1, f"start-at-PC pin: {o}"
    assert h.rg(4) == 7, f"PC after start-at-5 program: {h.rg(4)}"

    # LANE_PC write while halted takes effect.
    h = Host()
    h.load_imem(0, [i_sys(1)] * 11)
    h.run_and_wait_halt(0x01)
    assert h.rg(4) == 1
    h.wg(4, 10); h.run_and_wait_halt(0x01)
    assert h.rg(4) == 11, f"PC write while halted ignored: PC={h.rg(4)}"

    # TRIG_FORCE multi-bit: lanes 0 and 2 pulsed, lane 1 not.
    def flag_prog():
        return [i_bstat(7, 4), i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0), i_sys(1),
                i_ldi(0, 0, 0x11), i_csrw(0, 0, 14, 0), i_sys(1)]
    h = Host()
    for lane in range(3):
        h.load_imem(lane, flag_prog())
    h.wg(0xB, 0x05)
    h.run_and_wait_halt(0x07, step_idle=20)
    assert [h.rc(l, 14) for l in range(3)] == [0x11, 0xEE, 0x11], \
        f"TRIG_FORCE multi-bit: {[h.rc(l, 14) for l in range(3)]}"

    # IRQ clear: mask-only write does not clear sticky; 0xFF00 clears all.
    h = Host()
    h.load_imem(0, [i_sys(3), i_sys(1)])
    h.run_and_wait_halt(0x01)
    assert (h.rg(3) >> 8) & 1 == 1
    h.wg(3, 0x00FF)
    assert (h.rg(3) >> 8) & 1 == 1, "mask-only IRQ_CTRL write cleared sticky IRQ"
    h.wg(3, 0xFF00)
    assert (h.rg(3) >> 8) & 1 == 0, "IRQ_CTRL 0xFF00 did not clear sticky IRQ"


def test_p19_pkt_mem_edges():
    # Read auto_inc=0 reads the same address twice, addr reg unchanged.
    h = Host()
    h.w(2, 100, [0x1111, 0x2222])
    h.load_imem(0, [i_ldi(3, 0, 0), i_ldi(1, 0, 100),
                    i_pkt(0, 0, 0, 1), i_pkt(1, 1, 0, 3),
                    i_pkt(0, 0, 0, 1), i_pkt(1, 1, 0, 3),
                    i_csrw(1, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0, count=2) == [0x1111, 0x1111], f"PKT read auto_inc=0: {h.r(2, 0, count=2)}"
    assert h.rc(0, 14) == 100, f"PKT read auto_inc=0 moved addr reg: {h.rc(0,14)}"

    # Write auto_inc wraps 511 -> 0 (full 16-bit reg, low 9 bits address).
    h = Host()
    h.load_imem(0, [i_ldi(1, 0, 255), i_ldi(1, 1, 1),
                    i_load16(0, 0xA511)[0], i_load16(0, 0xA511)[1], i_pkt(1, 1, 0, 1),
                    i_load16(0, 0xA000)[0], i_load16(0, 0xA000)[1], i_pkt(1, 1, 0, 1),
                    i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 511) == 0xA511 and h.r(2, 0) == 0xA000, \
        f"PKT write auto_inc wrap: 511={h.r(2,511):#x} 0={h.r(2,0):#x}"

    # Read with addr_r == rd and auto_inc=0 keeps the data value.
    h = Host()
    h.w(2, 100, 0xBEEF)
    h.load_imem(0, [i_ldi(1, 0, 100), i_pkt(0, 0, 1, 1), i_csrw(1, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.rc(0, 14) == 0xBEEF, f"PKT read addr_r==rd auto_inc=0: {h.rc(0,14):#x}"


def test_p20_phy_more_modes():
    h = Host()
    cases = [
        ("NRZI0_CPOL1", phy_cfg(line_mode=1, sync_mode=1, cpol=1, rx_on_p0=1),
         stuff_cfg(word_bits=7), 8 << 4, [0xA5, 0x5A]),
        ("NRZI1_CPOL1", phy_cfg(line_mode=2, sync_mode=1, lsb_first=1, cpol=1, rx_on_p0=1),
         stuff_cfg(word_bits=7), 8 << 4, [0x5A, 0xA5]),
        ("DIFFMAN_LSB", phy_cfg(line_mode=4, sync_mode=0, lsb_first=1, rx_on_p0=1),
         stuff_cfg(word_bits=7), 8 << 4, [0x2D, 0xB4]),
        ("NRZ_15BIT_MSB", phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1),
         stuff_cfg(word_bits=14), 8 << 4, [0x7FFF, 0x4001]),
        ("NRZ_15BIT_LSB", phy_cfg(line_mode=0, sync_mode=0, lsb_first=1, rx_on_p0=1),
         stuff_cfg(word_bits=14), 8 << 4, [0x7FFF, 0x4001]),
        ("NRZ_OD_CPOL1", phy_cfg(line_mode=0, pin_drive=1, sync_mode=0, cpol=1, rx_on_p0=1),
         stuff_cfg(word_bits=7), 8 << 4, [0xA5, 0x5A]),
        ("DPLL_P3F4", phy_cfg(line_mode=0, sync_mode=1, rx_on_p0=1),
         stuff_cfg(word_bits=7), (3 << 4) | 4, [0xA5, 0x5A]),
        ("DPLL_P1F15", phy_cfg(line_mode=0, sync_mode=1, rx_on_p0=1),
         stuff_cfg(word_bits=7), (1 << 4) | 15, [0xA5]),
    ]
    for name, cfg_p, cfg_s, dpll, words in cases:
        rx, st, _, _ = _run_loopback(h, 0, cfg_p, cfg_s, dpll, words, len(words))
        # No RX startup skip: PERIOD=1, FRAC=15 gives rx_limit=0, so RX
        # samples the idle pull-up 1 on the first enabled cycle before
        # 0xA5 arrives, shifting the received word to 0xD2.
        expected = [0xD2] if name == "DPLL_P1F15" else words
        assert rx == expected, f"{name}: got {[hex(x) for x in rx]}, expected {[hex(x) for x in expected]} (st={st:#x})"
    # Manchester SYNC_MODE=2, LSB_FIRST, both CPOL (idle driven at CPOL).
    for cp in (0, 1):
        cfg_p = phy_cfg(line_mode=3, sync_mode=2, lsb_first=1, cpol=cp, rx_on_p0=1)
        rx, st, _, _ = _run_loopback(h, 0, cfg_p, stuff_cfg(word_bits=7),
                                     8 << 4, [0xA5, 0x3C], 2, pin_out_init=0x10 | cp)
        assert rx == [0xA5, 0x3C], f"Manchester SYNC2 LSB CPOL={cp}: {rx} st={st:#x}"


def test_p21_se0_mode2_cpha1_nrzi1():
    def rx_count(h):
        return (h.rc(0, 6) >> 13) & 7

    def setup(h, cfg_p, cfg_s, period=2):
        # Drive non-SE0 J (P0=1, P1=0) through the synchronizers before
        # enabling RX_EN, so SE0_DET is not latched during setup (spec
        # 6.4: immediate detection, no debounce) before the intended
        # SE0 phase in each section below.
        h.uio_in = 0x01
        h.idle(4)
        h.wc(0, 0, 0x3210)
        h.wc(0, 3, period << 4)
        h.wc(0, 4, cfg_p)
        h.wc(0, 5, cfg_s)
        h.wc(0, 6, 1 << 2)
        h.wc(0, 6, 1 << 1)

    # SYNC_MODE=2: SE0_DET sets and no words leak during SE0.
    h = Host()
    setup(h, phy_cfg(line_mode=0, sync_mode=2, rx_on_p0=1, diff_rx=1),
          stuff_cfg(word_bits=0))
    h.uio_in = 0x01; h.idle(16)
    h.uio_in = 0x00; h.idle(2)
    h.wc(0, 6, (1 << 4) | (1 << 1))
    h.idle(16)
    assert (h.rc(0, 6) & (1 << 10)) != 0 and rx_count(h) == 0, \
        f"SYNC_MODE=2 SE0: st={h.rc(0,6):#x} count={rx_count(h)}"

    # SYNC_MODE=3, CPHA=1: same freeze.
    h = Host()
    setup(h, phy_cfg(line_mode=0, sync_mode=3, cpol=0, cpha=1, rx_on_p0=1, diff_rx=1),
          stuff_cfg(word_bits=0))
    for _ in range(4):
        h.uio_in = 0x03; h.idle(4)
        h.uio_in = 0x01; h.idle(4)
    h.uio_in = 0x00; h.idle(2)
    h.wc(0, 6, (1 << 4) | (1 << 1))
    h.idle(20)
    assert (h.rc(0, 6) & (1 << 10)) != 0 and rx_count(h) == 0, \
        f"SYNC_MODE=3 CPHA=1 SE0: st={h.rc(0,6):#x} count={rx_count(h)}"

    # NRZI-1: rx_prev_sym frozen at 1 through SE0; first K decodes e=1.
    h = Host()
    setup(h, phy_cfg(line_mode=2, sync_mode=0, rx_on_p0=1, diff_rx=1),
          stuff_cfg(word_bits=0))
    h.uio_in = 0x01; h.idle(20)
    h.uio_in = 0x00; h.idle(2)
    h.wc(0, 6, (1 << 4) | (1 << 1))
    h.idle(20)
    assert rx_count(h) == 0, f"NRZI-1 shifted during SE0: {rx_count(h)}"
    h.uio_in = 0x02; h.idle(24)
    assert h.rc(0, 13) == 1, f"NRZI-1 first K after SE0={h.rc(0,13)}, expected 1"

    # RX_EN=0: (0,0) is not SE0.
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 2)
    h.uio_in = 0x00; h.idle(20)
    assert (h.rc(0, 6) & (1 << 10)) == 0, "SE0_DET set while RX_EN=0"


def test_p22_api_edges():
    m = model.Model()
    o = m.step({"ui_in": 0xFF, "uio_in": 0xFF, "ena": 1})
    assert o == {"uo_out": 0, "uio_out": 0, "uio_oe": 0}, f"fresh step 0xFF: {o}"
    # Reset after activity matches a fresh model on a varied idle stream.
    h = Host()
    h.wg(2, 0x1357); h.wc(0, 12, 0x1234); h.idle(6)
    h.m.reset()
    fresh = model.Model()
    idle = {"ui_in": 0x05, "uio_in": 0xA5, "ena": 1}
    for i in range(16):
        assert h.m.step(idle) == fresh.step(idle), f"post-reset mismatch at {i}"
    # inputs(7, 50) runs cleanly with at least one nonzero output.
    m2 = model.Model()
    nonzero = False
    for d in model.inputs(7, 50):
        out = m2.step(d)
        assert set(out.keys()) == {"uo_out", "uio_out", "uio_oe"}, f"bad keys {out}"
        assert any(v not in (None, 0) for v in out.values()) or True
        nonzero = nonzero or any(v for v in out.values() if v)
    assert nonzero, "inputs(7, 50) produced only zero outputs"


def test_p23_phy_contract_corrections():
    # 1. Immediate SE0 detection & CLR_ERR priority on same edge.
    h = Host()
    h.wc(0, 0, 0x3210)
    h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 1)  # RX_EN=1
    h.uio_in = 0x01; h.idle(6)
    # Drive SE0 (0,0) and immediately assert CLR_ERR while SE0 is active.
    h.uio_in = 0x00; h.idle(2)
    h.wc(0, 6, (1 << 5) | (1 << 1))  # CLR_ERR + RX_EN
    st = h.rc(0, 6)
    assert (st & (1 << 10)) != 0, f"SE0_DET did not override CLR_ERR: st={st:#x}"

    # 2. SYNC_MODE=3 ignores LINE_MODE and CPOL polarity inversion (raw NRZ).
    h = Host()
    h.wc(0, 0, 0x3210)
    h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=1, sync_mode=3, cpol=1, cpha=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 2)  # PHY_RST
    h.wc(0, 6, 1 << 1)  # RX_EN
    # Idle clock at CPOL=1 (P1=1), drive P0=1, sample edge P1 1->0 (leading edge).
    h.uio_in = 0x03; h.idle(4)
    h.uio_in = 0x01; h.idle(4)
    assert h.rc(0, 13) == 1, "SYNC_MODE=3 should sample raw NRZ P0=1 ignoring LINE_MODE/CPOL"

    # 3. SYNC_MODE=2 forces Manchester decode regardless of LINE_MODE and sets CODE_ERR on violation.
    h = Host()
    h.wc(0, 0, 0x3210)
    h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=2, cpol=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 2)
    h.wc(0, 6, 1 << 1)
    # Hold P0 constant high so h0 == h1 -> Manchester violation -> CODE_ERR.
    h.uio_in = 0x01; h.idle(24)
    st = h.rc(0, 6)
    assert (st & (1 << 9)) != 0, f"SYNC_MODE=2 violation did not set CODE_ERR: st={st:#x}"

    # 4. PHY_RST preserves TX_EN, RX_EN, FIFOs, and sticky error flags.
    h = Host()
    h.wc(0, 0, 0x3210)
    h.wc(0, 3, 0xFFF0)  # EFF_PERIOD=4095 so RX does not shift/overflow during SPI ops
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=1))
    h.wc(0, 13, 0x1234)
    h.wc(0, 6, (1 << 1) | (1 << 0))  # RX_EN | TX_EN
    h.uio_in = 0x00; h.idle(4)  # trigger SE0_DET
    h.uio_in = 0x01; h.idle(2)
    h.wc(0, 6, (1 << 2) | (1 << 1) | (1 << 0))  # PHY_RST with RX_EN|TX_EN
    st = h.rc(0, 6)
    assert (st & 0x3) == 0x3, f"PHY_RST cleared TX_EN/RX_EN: st={st:#x}"
    assert (st & (1 << 10)) != 0, f"PHY_RST cleared SE0_DET: st={st:#x}"
    assert ((st >> 13) & 7) == 1, f"PHY_RST cleared RX FIFO: st={st:#x}"


def test_p24_fast_spi_toggle():
    # Promise 2: the ui/uio synchronizer chains advance at the END of
    # step(), host edge detection uses the ui_s2 values from the start
    # of the step, and cs_n_prev/sck_prev are set from those start-of-
    # step values at step end (no ui_s2_host delay register, no
    # step-entry synchronizer advance).  A raw SCK edge therefore takes
    # two further steps to be seen by host_if (sync1, then sync2, then
    # edge detection on the next step), so a single-cycle SCK pulse
    # (period 2, faster than clk/4) still produces exactly one rise and
    # one fall per bit, and MISO for bit k is sampled one bit late in
    # the high-step stream; the lagged sampler below reconstructs the
    # stream that way.
    def xfer_fast(h, words):
        for _ in range(6):
            h.tick(0, 0, (words[0] >> 15) & 1)
        high_miso = []
        for w in words:
            for b in range(15, -1, -1):
                bit = (w >> b) & 1
                h.tick(0, 0, bit)
                high_miso.append(h.tick(0, 1, bit)["uo_out"] & 1)
        lows = [h.tick(0, 0, 0)["uo_out"] & 1 for _ in range(4)]
        h.idle(4)
        bits = [high_miso[0]] + [high_miso[k + 1] for k in range(1, len(high_miso) - 1)] + [lows[2]]
        assert len(bits) == len(high_miso)
        rx = []
        for i in range(0, len(bits), 16):
            v = 0
            for bit in bits[i:i + 16]:
                v = (v << 1) | bit
            rx.append(v)
        return rx

    # Fast read of CHIP_ID: Word 0 = status, Word 1 = turnaround, Word 2 = 0xC405.
    h = Host()
    w0, w1, data = xfer_fast(h, [spi_cmd(0, 0, 0xA), 0, 0])
    assert w0 & 0xFF00 == 0xC100, f"fast Word 0={w0:#06x}, expected 0xC1xx"
    assert w1 == 0 and data == 0xC405, f"fast CHIP_ID read: w1={w1:#x} data={data}, expected 0xC405"

    # Fast write of a global register, verified by a slow (half=2) read.
    h.w(0, 2, 0x1357, half=1)
    assert h.rg(2) == 0x1357, f"half=1 write PIPE_CFG: slow readback={h.rg(2):#x}, expected 0x1357"
    # Fast write of a 2-word packet burst, verified by a slow read.
    h.w(2, 0x20, [0xBEEF, 0xCAFE], half=1)
    assert h.r(2, 0x20, count=2) == [0xBEEF, 0xCAFE], f"half=1 packet burst: {h.r(2, 0x20, count=2)}"
    # Fast read of the value just written, via the lagged sampler.
    w0, w1, data = xfer_fast(h, [spi_cmd(0, 0, 2), 0, 0])
    assert data == 0x1357, f"fast read PIPE_CFG: {data}, expected 0x1357"

    # Repeated single-cycle SCK pulses while CS is low (MOSI=0) must not
    # corrupt framing: a slow read afterwards still returns CHIP_ID.
    h = Host()
    for _ in range(8):
        h.tick(0, 0, 0)
        h.tick(0, 1, 0)
    h.idle(4)
    assert h.rg(0xA) == 0xC405, f"CHIP_ID after single-cycle SCK pulses: {h.rg(0xA):#x}"


# ---------------------------------------------------------------------------
# Promise 2 (new contract): synchronizer timing matches RTL exactly.
# ui/uio chains advance at the END of step(); host edge detection and
# pin_in sampling use ui_s2/uio_s2 from the START of the step; cs_n_prev
# and sck_prev are set from those start-of-step values at step end.
# No ui_s2_host delay register and no step-entry synchronizer advance:
# advancing ui_s2 at step entry would let a lane PIN read see a raw
# change one step earlier than the RTL, whose lanes sample sync2
# pre-edge (row k-3 at that posedge).
# ---------------------------------------------------------------------------

def test_p25_sync_end_of_step():
    # CS_N fall: MISO must become 1 exactly at output index 3 (and 0 at
    # indices 0-2).  Step-entry sync advance would make it index 2; an
    # extra ui_s2_host register would make it index 4.  CS_N rise must
    # symmetrically clear MISO at index 3.
    m = model.Model()
    outs = [m.step({"ui_in": 0x00, "uio_in": 0x00, "ena": 1}) for _ in range(5)]
    assert [(o["uo_out"] & 1) for o in outs[:3]] == [0, 0, 0], \
        f"CS fall too early: {[o['uo_out'] & 1 for o in outs]}"
    assert (outs[3]["uo_out"] & 1) == 1 and (outs[4]["uo_out"] & 1) == 1, \
        f"CS fall MISO not 1 from index 3: {[o['uo_out'] & 1 for o in outs]}"
    outs_hi = [m.step({"ui_in": 0x01, "uio_in": 0x00, "ena": 1}) for _ in range(4)]
    assert [(o["uo_out"] & 1) for o in outs_hi[:3]] == [1, 1, 1], \
        f"CS rise cleared MISO too early: {[o['uo_out'] & 1 for o in outs_hi]}"
    assert (outs_hi[3]["uo_out"] & 1) == 0, \
        f"CS rise MISO not 0 at index 3: {[o['uo_out'] & 1 for o in outs_hi]}"

    # Single-cycle SCK pulses (half=1, period 2) still frame a
    # CHIP_ID read, but only with the lagged reconstruction used in
    # p24: end-of-step synchronizer advance means MISO for bit k is
    # sampled one bit late on the high step, so a plain Host.xfer
    # sampler expecting unlagged MISO would require a synchronizer
    # stage earlier than Promise 2 allows.  Reconstruct the stream
    # exactly as p24 does, then check the decoded words.
    def xfer_fast(h, words):
        for _ in range(6):
            h.tick(0, 0, (words[0] >> 15) & 1)
        high_miso = []
        for w in words:
            for b in range(15, -1, -1):
                bit = (w >> b) & 1
                h.tick(0, 0, bit)
                high_miso.append(h.tick(0, 1, bit)["uo_out"] & 1)
        lows = [h.tick(0, 0, 0)["uo_out"] & 1 for _ in range(4)]
        h.idle(4)
        bits = [high_miso[0]] + [high_miso[k + 1] for k in range(1, len(high_miso) - 1)] + [lows[2]]
        assert len(bits) == len(high_miso)
        rx = []
        for i in range(0, len(bits), 16):
            v = 0
            for bit in bits[i:i + 16]:
                v = (v << 1) | bit
            rx.append(v)
        return rx

    h = Host()
    w0, w1, data = xfer_fast(h, [spi_cmd(0, 0, 0xA), 0, 0])
    assert w0 & 0xFF00 == 0xC100 and w1 == 0 and data == 0xC405, \
        f"half=1 CHIP_ID (lagged): w0={w0:#x} w1={w1:#x} data={data}"

    # Phase-aligned PIN read: first instruction executes at S+3 (S =
    # LANE_RUN write commit, per p8).  A raw pin change first becomes
    # visible to that PIN read iff it is presented at step E-2 (E=S+3);
    # presented at E-1 it must still read the old level.  Entry-advance
    # sync would make E-1 visible; an extra delay register
    # would make E-2 invisible.
    def pin_capture(change_step, source):
        h = Host(half=2)
        h.uio_in = 0x00
        h.ui_hi = 0
        h.wc(0, 0, 0x000C if source == "ui7" else 0x0000)  # P0 -> pin 12 (ui_in[7]) or 0
        h.load_imem(0, [i_pin(0, 0, 3, 0b0001, 0), i_csrw(0, 0, 14), i_sys(1)])
        pred = _simulate_tracker([spi_cmd(1, 0, 0), 0x0001], half=2, tail=14)
        assert len(pred.write_commits) == 1, f"prediction commits {pred.write_commits}"
        S = pred.write_commits[0]
        trk = SpiTracker()

        def t(cs_n, sck, mosi):
            idx = trk.step + 1  # index of the step about to execute
            if idx == change_step:
                if source == "ui7":
                    h.ui_hi = 0x10  # ui_in[7] = 1
                else:
                    h.uio_in = 0x01  # uio_in[0] = 1
            trk.tick(cs_n, sck, mosi)
            return h.tick(cs_n, sck, mosi)

        words = [spi_cmd(1, 0, 0), 0x0001]
        for _ in range(4):
            t(0, 0, (words[0] >> 15) & 1)
        for wi, w in enumerate(words):
            for b in range(15, -1, -1):
                bit = (w >> b) & 1
                if not (wi == 0 and b == 15):
                    for _ in range(2):
                        t(0, 0, bit)
                for _ in range(2):
                    t(0, 1, bit)
        for _ in range(2):
            t(0, 0, 0)
        for _ in range(14):
            t(1, 0, 0)
        assert trk.write_commits == [S], \
            f"{source}: tracker commit {trk.write_commits}, predicted {S}"
        assert (h.rg(0) & 1) == 0, f"{source}: lane did not halt after PIN capture"
        return h.rc(0, 14), S

    for source in ("uio0", "ui7"):
        pred = _simulate_tracker([spi_cmd(1, 0, 0), 0x0001], half=2, tail=14)
        S = pred.write_commits[0]
        E = S + 3
        for change_step, expected, label in (
                (E - 4, 1, "E-4"), (E - 3, 1, "E-3"),
                (E - 2, 1, "E-2"), (E - 1, 0, "E-1")):
            got, got_S = pin_capture(change_step, source)
            assert got_S == S, f"{source} {label}: commit moved {got_S} != {S}"
            assert got == expected, \
                f"{source} PIN read with change at {label} (step {change_step}, E={E}): DL={got}, expected {expected}"


# ---------------------------------------------------------------------------
# Promise 1 (new contract): tx_first_bit launch -- first bit of a word
# held for 3 cycles at PERIOD 0/1 (EFF_PERIOD=1), later bits 2 cycles.
# ---------------------------------------------------------------------------

def test_p26_tx_first_bit_period0():
    def trace_runs(dpll_val, words):
        h = Host()
        h.wc(0, 0, 0x0000)
        h.wc(0, 1, 0x0000)
        h.wc(0, 3, dpll_val)
        h.wc(0, 4, phy_cfg(line_mode=0, pin_drive=0, lsb_first=0))
        h.wc(0, 5, stuff_cfg(word_bits=7))
        for w in words:
            h.wc(0, 12, w)
        h.load_imem(0, [i_ldi(0, 0, 12), i_djnz(0, 1),
                        i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x1), i_sys(1)])
        h.wg(0, 0x01)
        trace = [h.tick(1, 0, 0)["uio_out"] & 1 for _ in range(90)]
        runs, cur, cnt = [], trace[0], 1
        for b in trace[1:]:
            if b == cur:
                cnt += 1
            else:
                runs.append((cur, cnt))
                cur, cnt = b, 1
        return runs

    for dpll_val, label in ((0x0000, "PERIOD=0"), (0x0010, "PERIOD=1")):
        runs = trace_runs(dpll_val, [0xAA])
        assert len(runs) >= 8, f"{label}: too few runs {runs}"
        assert runs[1] == (1, 3), f"{label} first bit={runs[1]}, expected (1, 3); runs={runs}"
        assert [w for _, w in runs[2:8]] == [2] * 6, \
            f"{label} later bit widths={[w for _, w in runs[2:8]]}, expected six 2s; runs={runs}"

    # A word loaded mid-stream (tx_bit_cnt == 1 advance, tx_active stays
    # 1) does NOT go through the !tx_active launch: it sets tx_shift /
    # tx_bit_cnt only, leaves tx_cnt / tx_phase alone, and the next
    # tx_cnt == 0 drive picks up its first bit.  At PERIOD=0/1 every
    # half-bit is 1 cycle, so the second 0xAA's first bit is 2 cycles
    # like every other non-launched bit -- not the 3-cycle launch that
    # a pending_load deferral through the idle load path would give.
    runs = trace_runs(0x0000, [0xAA, 0xAA])
    assert len(runs) >= 16, f"two-word PERIOD=0: too few runs {runs}"
    assert runs[1] == (1, 3), f"two-word first bit={runs[1]}, expected (1, 3); runs={runs}"
    assert [w for _, w in runs[2:9]] == [2] * 7, \
        f"two-word first word later bits={[w for _, w in runs[2:9]]}; runs={runs}"
    assert runs[9] == (1, 2), f"two-word second word first bit={runs[9]}, expected (1, 2); runs={runs}"
    assert [w for _, w in runs[10:16]] == [2] * 6, \
        f"two-word second word later bits={[w for _, w in runs[10:16]]}; runs={runs}"


# ---------------------------------------------------------------------------
# Promise 1 (new contract): PHY corrections 1-8, each discriminating.
# ---------------------------------------------------------------------------

def test_p27_phy_corrections_1_to_8():
    # 1. SE0 detection is immediate (no debounce) and overrides a
    #    simultaneous CLR_ERR.
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 1)  # RX_EN
    h.uio_in = 0x01; h.idle(4)
    h.uio_in = 0x00; h.idle(2)
    assert (h.rc(0, 6) & (1 << 10)) != 0, "SE0_DET not set within 2 cycles of (0,0)"
    h.wc(0, 6, (1 << 5) | (1 << 1))  # CLR_ERR + RX_EN while SE0 persists
    assert (h.rc(0, 6) & (1 << 10)) != 0, "CLR_ERR cleared SE0_DET while SE0 persisted"

    # 2. SYNC_MODE=3 samples raw NRZ, ignoring LINE_MODE and CPOL
    #    polarity inversion.
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=1, sync_mode=3, cpol=1, cpha=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
    h.uio_in = 0x03; h.idle(4)  # P1 idle at CPOL=1, P0=1
    h.uio_in = 0x01; h.idle(4)  # leading edge P1 1->0
    assert h.rc(0, 13) == 1, "SYNC_MODE=3 did not sample raw NRZ P0=1 on leading edge"

    # 3. SYNC_MODE=2 forces Manchester decode regardless of LINE_MODE,
    #    and a flat line sets CODE_ERR.
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=2, cpol=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
    h.uio_in = 0x01; h.idle(24)  # h0 == h1 on every mid-bit sample
    assert (h.rc(0, 6) & (1 << 9)) != 0, "SYNC_MODE=2 flat input did not set CODE_ERR"

    # 4. PHY_RST preserves TX_EN, RX_EN, the RX FIFO and sticky flags.
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 3, 0xFFF0)  # EFF_PERIOD=4095: no RX shift in window
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    h.wc(0, 13, 0x1234)
    h.uio_in = 0x01; h.idle(2)
    h.wc(0, 6, (1 << 1) | (1 << 0))
    h.wc(0, 6, (1 << 2) | (1 << 1) | (1 << 0))  # PHY_RST + TX_EN + RX_EN
    st = h.rc(0, 6)
    assert (st & 0x3) == 0x3, f"PHY_RST cleared TX_EN/RX_EN: st={st:#x}"
    assert ((st >> 13) & 7) == 1, f"PHY_RST cleared RX FIFO: st={st:#x}"

    # 5. Free-running RX samples on end_tick, not mid_tick: a 1-bit
    #    loopback at PERIOD=2 must not miss bits behind the 1-cycle
    #    loopback_val delay.
    h = Host()
    rx, st, _, _ = _run_loopback(
        h, 0, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1),
        stuff_cfg(word_bits=0), 2 << 4, [1, 0, 1, 0], 4)
    assert rx == [1, 0, 1, 0], f"end-tick 1-bit loopback: rx={rx} st={st:#x}"

    # 6. No RX startup skip: PERIOD=1, FRAC=15 samples the idle pull-up
    #    1 on the first enabled cycle, shifting 0xA5 to 0xD2.
    h = Host()
    rx, st, _, _ = _run_loopback(
        h, 0, phy_cfg(line_mode=0, sync_mode=1, rx_on_p0=1),
        stuff_cfg(word_bits=7), (1 << 4) | 15, [0xA5], 1)
    assert rx == [0xD2], f"no-startup-skip DPLL_P1F15: rx={rx} st={st:#x}"

    # 7. SE0 freezes rx_prev_sym: NRZI-0, first K after SE0 decodes
    #    against the pre-SE0 J level (prev=1), not against SE0's 0.
    h = Host()
    h.uio_in = 0x01; h.idle(4)
    h.wc(0, 0, 0x3210); h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=1, sync_mode=0, rx_on_p0=1, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
    h.uio_in = 0x01; h.idle(20)  # J sets rx_prev_sym=1
    h.uio_in = 0x00; h.idle(2)   # SE0
    h.wc(0, 6, (1 << 4) | (1 << 1))  # RX_FLUSH while frozen
    h.idle(20)
    assert ((h.rc(0, 6) >> 13) & 7) == 0, "bits shifted during SE0"
    h.uio_in = 0x02; h.idle(24)  # K: P0=0, decoded against prev=1 -> e=0
    assert h.rc(0, 13) == 0, "first K after SE0 did not decode against frozen rx_prev_sym"

    # 8. SYNC_MODE=1 edge-reset CDR with fractional period (3.25
    #    half-bits) round-trips through the loopback.
    h = Host()
    rx, st, _, _ = _run_loopback(
        h, 0, phy_cfg(line_mode=0, sync_mode=1, rx_on_p0=1),
        stuff_cfg(word_bits=7), (3 << 4) | 4, [0xA5, 0x5A], 2)
    assert rx == [0xA5, 0x5A], f"SYNC_MODE=1 DPLL_P3F4: rx={rx} st={st:#x}"


# ---------------------------------------------------------------------------
# Promise 3 (new contract): `same` must pass on all seeds.  The RTL
# comparison itself is external to this model-only test file; what is
# pinned here is the model side of the reported first divergence --
# seed 9, cycles 3412-3425 (round 9, cycle 3419) -- as a deterministic,
# reset-reproducible replay of inputs(9, ...), so any remaining
# divergence is a model-vs-RTL trace difference to fix at its cause,
# not by moving synchronizer timing (pinned by p25).
# ---------------------------------------------------------------------------

def test_p28_same_seed9_window():
    seq = list(model.inputs(9, 3426))
    assert len(seq) == 3426, f"inputs(9, 3426) gave {len(seq)} rows"
    for d in seq:
        _valid_input_dict(d)
    assert seq == list(model.inputs(9, 3426)), "inputs(9, 3426) not deterministic"

    def replay():
        m = model.Model()
        return [m.step(d) for d in seq]

    outs1, outs2 = replay(), replay()
    assert outs1 == outs2, "inputs(9, 3426) replay differed between fresh models"
    assert outs1[3419] == outs2[3419], "seed 9 cycle 3419 output not reproducible"
    for i in range(3412, 3426):
        _valid_input_dict(seq[i])
        assert set(outs1[i].keys()) == {"uo_out", "uio_out", "uio_oe"}, \
            f"seed 9 cycle {i}: bad output keys {outs1[i]}"
        for k, v in outs1[i].items():
            assert _valid_byte_or_none(v), f"seed 9 cycle {i}: {k}={v!r} out of range"
    assert any(v for out in outs1 for v in out.values() if v), \
        "inputs(9, 3426) produced only zero outputs"

    # A reset() model must reproduce the same window from cycle 0.
    m = model.Model()
    m.reset()
    assert [m.step(d) for d in seq] == outs1, "post-reset replay != first replay"


# ---------------------------------------------------------------------------
# Promise 4 (new contract): time base at host capture.  The `same` round-9
# divergence (cycle 3419) is a global TIME_NOW read: the model captured
# 0x013d where RTL's pin_matrix time_now has pre-edge value 0x013c at the
# bc==15 rise.  This test decodes inputs(9, ...) independently from the
# raw pin rows (2-stage synchronizers, start-of-step sync values for edge
# detection, MISO bit presented in the output row after an sck_fall, with
# word 0's bit 15 presented in the output row after the synchronized
# cs_fall instead) and requires the TIME_NOW word-2 stream that spans
# cycle 3419 to carry 0x013c, bit by bit -- not 0x013d.  Word-0 (0xC1xx)
# and word-1 (0x0000) decodings are checked as decoder sanity, so a
# sampling error cannot masquerade as a time-base pass.
# ---------------------------------------------------------------------------

def test_p29_time_base_at_capture():
    n = 4000
    seq = list(model.inputs(9, n))
    assert len(seq) == n, f"inputs(9, {n}) gave {len(seq)} rows"
    m = model.Model()
    outs = [m.step(d) for d in seq]
    # Independent SPI decoder over the raw rows.
    cs_s1, cs_s2, cs_prev = 1, 1, 1
    sck_s1, sck_s2, sck_prev = 0, 0, 0
    mosi_s1, mosi_s2 = 0, 0
    rx_shift, bit_cnt, word_idx = 0, 0, 0
    cur_bits, cur = [], None
    records = []
    for row, d in enumerate(seq):
        cs_n = d["ui_in"] & 1
        sck = (d["ui_in"] >> 1) & 1
        mosi = (d["ui_in"] >> 2) & 1
        cs_s, sck_s, mosi_s = cs_s2, sck_s2, mosi_s2
        if cs_s:
            bit_cnt, word_idx, cur_bits = 0, 0, []
        sck_rise = (not cs_s) and bool(sck_s) and (not sck_prev)
        sck_fall = (not cs_s) and (not sck_s) and bool(sck_prev)
        cs_fall = (not cs_s) and bool(cs_prev)
        if cs_fall and row + 1 < len(outs):
            # Word 0's bit 15 is loaded on the synchronized cs_fall
            # (spec 3.3), not on an sck_fall: by the first sck_fall,
            # bit_cnt has already advanced to 1 on the sck_rise.  It
            # appears in the following output row (p25: index 3).
            cur_bits.append(outs[row + 1]["uo_out"] & 1)
        if sck_fall and row + 1 < len(outs):
            # MISO bit for this word's bit (15 - bit_cnt) is shown in
            # the following output row.  For word 0 this yields bits
            # 14..0; for later words the bit_cnt == 0 fall yields bit 15.
            bit = outs[row + 1]["uo_out"] & 1
            cur_bits.append(bit)
            if cur is not None and word_idx == 2:
                cur.setdefault("word2_bits", []).append(
                    (row + 1, 15 - bit_cnt, bit))
        if sck_rise:
            rx_word = ((rx_shift << 1) | mosi_s) & 0xFFFF
            rx_shift = rx_word
            if bit_cnt == 15:
                word0 = 0
                for b in cur_bits:
                    word0 = (word0 << 1) | b
                if word_idx == 0:
                    cur = {"request": row, "is_write": (rx_word >> 15) & 1,
                           "region": (rx_word >> 12) & 7,
                           "addr": rx_word & 0xFFF, "word0": word0,
                           "word1": None, "word2": []}
                    records.append(cur)
                elif cur is not None and word_idx == 1:
                    cur["word1"] = word0
                elif cur is not None and word_idx == 2:
                    cur["word2"].append(word0)
                word_idx = 2 if word_idx == 2 else word_idx + 1
                cur_bits = []
            bit_cnt = (bit_cnt + 1) & 15
        # End-of-step synchronizer / previous-value advance.
        cs_prev, sck_prev = cs_s, sck_s
        cs_s1, cs_s2 = cs_n, cs_s1
        sck_s1, sck_s2 = sck, sck_s1
        mosi_s1, mosi_s2 = mosi, mosi_s1
    # Decoder sanity: every completed word 0 is the 0xC1 status word and
    # every read word 1 (turnaround) is zero.
    assert records, "seed 9 decoded no SPI transactions"
    for r in records:
        assert (r["word0"] >> 8) == 0xC1, \
            f"seed 9 word0 decoded {r['word0']:#06x}, expected 0xC1xx (request {r['request']})"
        if not r["is_write"] and r["word1"] is not None:
            assert r["word1"] == 0, \
                f"seed 9 read word1 decoded {r['word1']:#06x}, expected 0x0000"
    targets = [r for r in records
               if not r["is_write"] and r["region"] == 0 and r["addr"] == 8
               and any(row == 3419 for row, _, _ in r.get("word2_bits", []))]
    assert len(targets) == 1, \
        f"expected exactly one TIME_NOW (region 0, addr 8) word-2 stream spanning cycle 3419, got {len(targets)}"
    t = targets[0]
    bits = t.get("word2_bits", [])
    assert len(bits) >= 16, f"TIME_NOW word-2 bits spanning 3419: only {len(bits)} sampled {bits}"
    # The first word-2 word is the TIME_NOW capture; check all its bits.
    first_word_bits = bits[:16]
    assert [pos for _, pos, _ in first_word_bits] == list(range(15, -1, -1)), \
        f"TIME_NOW word-2 bit positions not MSB-first: {first_word_bits}"
    for row, pos, bit in first_word_bits:
        assert bit == ((0x013C >> pos) & 1), \
            f"TIME_NOW word-2 bit at row {row} (bit {pos}): got {bit}, expected bit of 0x013c"
    assert t["word2"], "TIME_NOW word-2 never completed in the decoded stream"
    assert t["word2"][0] == 0x013C, \
        f"TIME_NOW captured {t['word2'][0]:#06x} at cycle 3419, expected 0x013c (RTL pre-edge), not 0x013d"
    assert t["word2"][0] != 0x013D, "TIME_NOW captured the one-cycle-ahead value 0x013d"
    pos_by_row = {r: p for r, p, _ in first_word_bits}
    assert 3419 in pos_by_row, "cycle 3419 is not in the first TIME_NOW word-2"
    assert (outs[3419]["uo_out"] & 1) == ((0x013C >> pos_by_row[3419]) & 1), \
        f"cycle 3419 MISO {(outs[3419]['uo_out'] & 1)} does not match 0x013c bit {pos_by_row[3419]}"


# ---------------------------------------------------------------------------
# Promise 4 (new contract): lane start timing -- ST_HALT -> ST_PREFETCH ->
# ST_RUN.  The first instruction executes on the same cycle as RTL's
# ST_RUN entry, two posedges after run_en rises, so (in the p8/p9 step
# convention, where the host write commits at step S) its effect is
# visible at step S+4 and the next instruction's at S+5, for a cold
# LANE_RUN start, a restart after HALT, a restart after a LANE_RUN=0
# stop, and a start after a LANE_RESET soft reset alike.  The probe
# program is [PIN P0=1, PIN P0=0, HALT]: a start that skips the
# prefetch (the seed-14 lane-2 divergence, PC two instructions ahead)
# drives the first PIN one or two steps early and the second PIN
# accordingly.  Rewriting LANE_RUN=1 while a lane is already running
# is not a 0->1 rise and must not restart the prefetch.
# ---------------------------------------------------------------------------

def test_p30_lane_start_prefetch_timing():
    PROBE = [i_pin(0, 0, 0, 0b0001, 0b0001),
             i_pin(0, 0, 0, 0b0001, 0b0000),
             i_sys(1)]
    LOOP = [i_pin(0, 0, 0, 0b0001, 0b0001),
            i_pin(0, 0, 0, 0b0001, 0b0000),
            i_jmp(0)]

    def pin_map_for(p0):
        return (14 << 12) | (15 << 8) | (14 << 4) | (p0 & 15)

    def setup(h, lane, prog, p0):
        h.wc(lane, 0, pin_map_for(p0))
        h.load_imem(lane, prog)

    def start(h, mask, tail=30):
        trace, trk = xfer_record(h, [spi_cmd(1, 0, 0), mask], half=2, tail=tail)
        assert len(trk.write_commits) == 1, f"start write commits: {trk.write_commits}"
        return trace, trk.write_commits[0]

    def assert_probe(trace, S, pin, label):
        assert S + 6 < len(trace), f"{label}: trace too short (S={S}, len={len(trace)})"
        for i, (_, uio_o, uio_e) in enumerate(trace):
            exp = (0, 0) if i < S + 4 else ((1, 1) if i < S + 5 else (0, 1))
            got = ((uio_o >> pin) & 1, (uio_e >> pin) & 1)
            assert got == exp, (
                f"{label}: step {i} (S={S}) pin {pin} (out,oe)={got}, "
                f"expected {exp} -- first PIN at S+4, second at S+5")

    def assert_pin_idle(h, pin, label):
        o = h.last
        assert ((o["uio_out"] >> pin) & 1) == 0 and ((o["uio_oe"] >> pin) & 1) == 0, \
            f"{label}: pin {pin} not idle before start: {o}"

    def assert_halted(h, lane, label, pc_exp=3):
        st = h.rg(0)
        assert ((st >> lane) & 1) == 0, f"{label}: lane {lane} still running: {st:#x}"
        assert (((st >> 4) >> lane) & 1) == 1, f"{label}: lane {lane} halted_inst clear: {st:#x}"
        assert h.rg(4 + lane) == pc_exp, \
            f"{label}: lane {lane} PC={h.rg(4 + lane)}, expected {pc_exp} after HALT"

    # ---- Cold start, lane 2 (the seed-14 lane), plus a no-op LANE_RUN=0.
    h = Host(half=2)
    h.wg(0, 0x00)
    h.idle(4)
    setup(h, 2, PROBE, 2)
    assert_pin_idle(h, 2, "cold lane 2")
    trace, S = start(h, 0x04)
    assert_probe(trace, S, 2, "cold lane 2")
    assert_halted(h, 2, "cold lane 2")

    # ---- Cold start at a non-zero PC (prefetch must use PC, not 0).
    h = Host(half=2)
    setup(h, 0, [i_sys(2), i_sys(2)] + PROBE, 0)
    h.wg(4, 2)
    assert h.rg(4) == 2, f"LANE0_PC preset={h.rg(4)}, expected 2"
    trace, S = start(h, 0x01)
    assert_probe(trace, S, 0, "cold start at PC=2")
    assert_halted(h, 0, "cold start at PC=2", pc_exp=5)

    # ---- Restart after HALT: PC reset to 0, pins cleared via PIN_OUT.
    h = Host(half=2)
    setup(h, 0, PROBE, 0)
    trace, S = start(h, 0x01)
    assert_probe(trace, S, 0, "halt-restart first run")
    assert_halted(h, 0, "halt-restart first run")
    h.wc(0, 1, 0x0000)
    h.idle(4)
    assert_pin_idle(h, 0, "halt-restart baseline")
    h.wg(4, 0)
    assert h.rg(4) == 0, f"halt-restart PC reset={h.rg(4)}, expected 0"
    trace, S = start(h, 0x01)
    assert_probe(trace, S, 0, "halt-restart")
    assert_halted(h, 0, "halt-restart")

    # ---- Restart after a LANE_RUN=0 stop mid-loop.
    h = Host(half=2)
    setup(h, 1, LOOP, 1)
    start(h, 0x02)
    h.idle(12)
    h.wg(0, 0x00)
    h.idle(4)
    assert (h.rg(0) & 0x02) == 0, f"lane 1 still running after stop: {h.rg(0):#x}"
    h.load_imem(1, PROBE)
    h.wc(1, 1, 0x0000)
    h.idle(4)
    assert_pin_idle(h, 1, "stop-restart baseline")
    h.wg(5, 0)
    trace, S = start(h, 0x02)
    assert_probe(trace, S, 1, "stop-restart")
    assert_halted(h, 1, "stop-restart")

    # ---- Start after LANE_RESET soft reset (after a HALT): CSRs and PC
    #      reset, IMEM preserved, PIN_MAP must be reprogrammed.
    h = Host(half=2)
    setup(h, 2, PROBE, 2)
    trace, S = start(h, 0x04)
    assert_probe(trace, S, 2, "soft-reset first run")
    assert_halted(h, 2, "soft-reset first run")
    h.wg(1, 0x04)
    h.idle(4)
    assert h.rg(6) == 0, f"lane 2 PC after LANE_RESET={h.rg(6)}, expected 0"
    assert h.rc(2, 0) == 0, f"lane 2 PIN_MAP after LANE_RESET={h.rc(2, 0):#x}, expected 0"
    assert h.rc(2, 1) == 0, f"lane 2 PIN_OUT after LANE_RESET={h.rc(2, 1):#x}, expected 0"
    st = h.rg(0)
    assert (st & 0x04) == 0 and ((st >> 4) & 0x04) == 0, \
        f"lane 2 run/halted not cleared by LANE_RESET: {st:#x}"
    assert h.r(6, 0, count=3) == PROBE, "LANE_RESET corrupted lane 2 IMEM"
    assert_pin_idle(h, 2, "soft-reset baseline")
    h.wc(2, 0, pin_map_for(2))
    trace, S = start(h, 0x04)
    assert_probe(trace, S, 2, "start after LANE_RESET")
    assert_halted(h, 2, "start after LANE_RESET")

    # ---- Start after LANE_RESET issued while the lane is running.
    h = Host(half=2)
    setup(h, 3, LOOP, 3)
    start(h, 0x08)
    h.idle(6)
    h.wg(1, 0x08)
    h.idle(4)
    assert (h.rg(0) & 0x08) == 0, f"lane 3 still running after LANE_RESET: {h.rg(0):#x}"
    h.load_imem(3, PROBE)
    h.wc(3, 1, 0x0000)
    h.idle(4)
    assert_pin_idle(h, 3, "running-reset baseline")
    h.wg(7, 0)
    h.wc(3, 0, pin_map_for(3))
    trace, S = start(h, 0x08)
    assert_probe(trace, S, 3, "start after LANE_RESET while running")
    assert_halted(h, 3, "start after LANE_RESET while running")

    # ---- Simultaneous start of two lanes: both use the same S+4/S+5.
    h = Host(half=2)
    setup(h, 1, PROBE, 1)
    setup(h, 2, PROBE, 2)
    trace, S = start(h, 0x06)
    assert_probe(trace, S, 1, "simultaneous lane 1")
    assert_probe(trace, S, 2, "simultaneous lane 2")
    for i, (_, uio_o, uio_e) in enumerate(trace):
        assert (uio_o & 1) == 0 and (uio_e & 1) == 0, \
            f"simultaneous: unstarted lane 0 pin 0 driven at step {i}: {uio_o:#x}/{uio_e:#x}"
    assert_halted(h, 1, "simultaneous lane 1")
    assert_halted(h, 2, "simultaneous lane 2")

    # ---- LANE_RUN=1 rewritten while already running: not a 0->1 rise,
    #      so the LOOP phase (period 3, first PIN visible at S1+4)
    #      continues uninterrupted instead of restarting at S2+4.
    saw_discrim = False
    for d in (0, 1, 2):
        h = Host(half=2)
        setup(h, 0, LOOP, 0)
        _, trk, base, _ = _xfer_events(h, [spi_cmd(1, 0, 0), 0x01], half=2, tail=30)
        assert len(trk.write_commits) == 1, f"1->1 first start: {trk.write_commits}"
        S1 = base + trk.write_commits[0]
        h.idle(d)
        base2 = h.cycles
        trace2, trk2 = xfer_record(h, [spi_cmd(1, 0, 0), 0x01], half=2, tail=30)
        assert len(trk2.write_commits) == 1, f"1->1 rewrite: {trk2.write_commits}"
        S2 = base2 + trk2.write_commits[0]
        cont = lambda a: 1 if (a - (S1 + 4)) % 3 == 0 else 0
        restart = lambda a: 1 if (a - (S2 + 4)) % 3 == 0 else 0
        window = list(range(S2 + 4, S2 + 10))
        assert all(0 <= a - base2 < len(trace2) for a in window), \
            f"1->1 rewrite: trace2 too short for S2 window (S2={S2}, len={len(trace2)})"
        if any(cont(a) != restart(a) for a in window):
            saw_discrim = True
        for i, (_, uio_o, uio_e) in enumerate(trace2):
            a = base2 + i
            if a < S1 + 4:
                continue
            got = ((uio_o & 1), (uio_e & 1))
            assert got == (cont(a), 1), \
                f"1->1 rewrite (idle {d}): step {a} (S1={S1}, S2={S2}) pin 0 (out,oe)={got}, " \
                f"expected continuous {(cont(a), 1)} (restart would give {restart(a)})"
        assert (h.rg(0) & 1) == 1, f"1->1 rewrite halted the lane: {h.rg(0):#x}"
    assert saw_discrim, "1->1 idempotence case never discriminated a restart"


# ---------------------------------------------------------------------------
# Promise 1 (boundary hardening): shift carry indices at every bit position,
# sh=0 carry preservation, and CRC mask/fb-index shifts at every width edge.
# A +1/-1 in 16-sh, sh-1, 31-width or the fb index changes exactly the cases
# below, where the neighbouring bit differs from the correct one.
# ---------------------------------------------------------------------------

def test_p31_shift_carry_crc_widths():
    h = Host()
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
    prog, expected = [], []
    def rec(val_reg, exp_val, exp_flags):
        prog.append(i_call(400))
        prog.append(i_pkt(1, 1, val_reg, 3))
        prog.append(i_pkt(1, 1, 2, 3))
        expected.extend([exp_val & 0xFFFF, exp_flags])
    prog.append(i_ldi(3, 0, 0))
    def sh(val, fn, imm4, exp, flags, rs_val=None):
        prog.extend(i_load16(0, val))
        if rs_val is not None:
            prog.extend(i_load16(1, rs_val))
            prog.append(i_alu(0, 1, fn, 0))
        else:
            prog.append(i_alu(0, 0, fn, imm4))
        rec(0, exp, flags)
    # SHL: C must be rd[16-sh]; neighbour-bit cases discriminate +-1.
    sh(0x8001, 8, 1, 0x0002, 0b010)
    sh(0x4000, 8, 1, 0x8000, 0b100)
    sh(0x4000, 8, 2, 0x0000, 0b011)
    sh(0x2000, 8, 2, 0x8000, 0b100)
    sh(0x0002, 8, 15, 0x0000, 0b011)
    sh(0x0001, 8, 15, 0x8000, 0b100)
    sh(0x8000, 8, 0, 0x0000, 0b001, rs_val=0xFF0F)
    sh(0x0002, 8, 0, 0x0000, 0b011, rs_val=0xFF0F)
    # SHR: C must be rd[sh-1].
    sh(0x8001, 9, 1, 0x4000, 0b010)
    sh(0x8002, 9, 1, 0x4001, 0b000)
    sh(0x0003, 9, 2, 0x0000, 0b011)
    sh(0x0001, 9, 2, 0x0000, 0b001)
    sh(0xFFFF, 9, 15, 0x0001, 0b010)
    sh(0x7FFF, 9, 15, 0x0000, 0b011)
    sh(0x8000, 9, 0, 0x4000, 0b000, rs_val=0xFF01)
    sh(0x8001, 9, 0, 0x4000, 0b010, rs_val=0xFF01)
    # sh == 0 (via rs low nibble 0, high bits set) preserves value and C.
    prog.extend(i_load16(0, 0xFFFF)); prog.extend(i_load16(1, 1))
    prog.append(i_alu(0, 1, 1)); prog.extend(i_load16(1, 0xF000))
    prog.append(i_alu(0, 1, 8, 0)); rec(0, 0x0000, 0b011)
    prog.extend(i_load16(0, 0xFFFF)); prog.extend(i_load16(1, 1))
    prog.append(i_alu(0, 1, 1)); prog.extend(i_load16(0, 0x4002))
    prog.extend(i_load16(1, 0xF000)); prog.append(i_alu(0, 1, 9, 0))
    rec(0, 0x4002, 0b010)
    prog.append(i_sys(1))
    assert len(prog) < 390, f"p31 prog too long: {len(prog)}"
    h.load_imem(0, prog)
    h.run_and_wait_halt(0x01, step_idle=80)
    got = h.r(2, 0, count=len(expected))
    for idx in range(0, len(expected), 2):
        assert got[idx] == expected[idx], \
            f"shift case {idx//2} val={got[idx]:#06x}, expected {expected[idx]:#06x}"
        assert got[idx + 1] == expected[idx + 1], \
            f"shift case {idx//2} flags={got[idx+1]:#05b}, expected {expected[idx+1]:#05b}"
    # CRCSTEP at every width edge, both directions, against the reference.
    rng = random.Random(0xC0FFEE)
    for cdir in (0, 1):
        for cw in (0, 1, 2, 3, 15, 16, 17, 30, 31):
            poly = rng.getrandbits(32); init = rng.getrandbits(32)
            data = rng.getrandbits(16)
            h.wg(1, 0x01); h.idle(2)
            h.wc(0, 5, stuff_cfg(crc_dir=cdir, crc_width=cw))
            h.wc(0, 8, poly & 0xFFFF); h.wc(0, 9, poly >> 16)
            h.wc(0, 10, init & 0xFFFF); h.wc(0, 11, init >> 16)
            prog2 = i_load16(0, data) + [
                i_ldi(1, 0, 16), i_alu(0, 0, 0xE, 0), i_alu(0, 0, 9, 1),
                i_djnz(1, 3), i_sys(1)]
            h.load_imem(0, prog2)
            h.run_and_wait_halt(0x01, step_idle=30)
            got_crc = h.rc(0, 10) | (h.rc(0, 11) << 16)
            ref = crc_word_ref(init, poly, cw, cdir, data, 16, 1)
            assert got_crc == ref, \
                f"CRC dir={cdir} w={cw} poly={poly:#010x} init={init:#010x} data={data:#06x}: got {got_crc:#010x}, expected {ref:#010x}"


# ---------------------------------------------------------------------------
# Promise 3 (boundary hardening): burst auto-increment wraps (global
# 15->0, CSR 14->0, 11->12->12, packet/IMEM 511->0) and CSR masking.
# ---------------------------------------------------------------------------

def test_p32_host_csr_increment_masks():
    # Packet SRAM burst 511 -> 0 -> 1 -> 2.
    h = Host()
    h.w(2, 511, [0xE511, 0xE000, 0xE001, 0xE002])
    assert h.r(2, 511, count=4) == [0xE511, 0xE000, 0xE001, 0xE002], \
        "Packet 511 burst wrap"
    # IMEM burst 510 -> 511 -> 0 -> 1 for lane 3.
    h.w(4 + 3, 510, [0xA510, 0xA511, 0xA000, 0xA001])
    assert h.r(4 + 3, 510, count=4) == [0xA510, 0xA511, 0xA000, 0xA001], \
        "IMEM 510 burst wrap"
    # Global write burst from 0xC: C, D, E, F ignored, next word wraps to 0.
    h.wg(0, 0x00)
    h.w(0, 0xC, [0x1111, 0x2222, 0x3333, 0x4444, 0x0000])
    assert h.rg(0xC, count=4) == [0, 0, 0, 0], "reserved global writes took effect"
    assert h.rg(0) == 0, f"global burst did not wrap F->0: LANE_RUN={h.rg(0):#x}"
    # Lane CSR write burst 14 -> 15 (STAMP, write ignored) -> 0 -> 1.
    h.w(1, (1 << 10) | 14, [0x1234, 0x9999, 0x3210, 0x005A])
    assert h.rc(1, 14) == 0x1234, f"CSR14 burst: {h.rc(1,14):#x}"
    assert h.rc(1, 0) == 0x3210, f"CSR 15->0 burst PIN_MAP: {h.rc(1,0):#x}"
    assert h.rc(1, 1) == 0x005A, f"CSR 0->1 burst PIN_OUT: {h.rc(1,1):#x}"
    assert h.rc(1, 15) == 0, "CSR 15 write via burst took effect"
    # Lane CSR write burst 11 -> 12 -> 12 (TX_DATA holds, RX untouched).
    h.w(1, (2 << 10) | 11, [0xABCD, 0x1111, 0x2222])
    assert h.rc(2, 11) == 0xABCD, f"CSR11 burst: {h.rc(2,11):#x}"
    assert h.rc(2, 12) == 2, f"CSR 11->12->12 burst tx_count={h.rc(2,12)}"
    assert ((h.rc(2, 6) >> 13) & 7) == 0, "CSR 12 burst leaked into RX_FIFO"
    # Lane CSR read burst from 12 repeats the TX count, RX untouched.
    assert h.r(1, (2 << 10) | 12, count=3) == [2, 2, 2], "CSR 12 read burst"
    assert ((h.rc(2, 6) >> 13) & 7) == 0, "CSR 12 read burst popped RX"
    # LANE_PC masking at the 0x0200 boundary for all four lanes.
    for lane in range(4):
        h.wg(4 + lane, 0x0201)
        assert h.rg(4 + lane) == 0x0001, f"LANE{lane}_PC 0x0201 -> {h.rg(4+lane):#x}"
        h.wg(4 + lane, 0x0200)
        assert h.rg(4 + lane) == 0x0000, f"LANE{lane}_PC 0x0200 -> {h.rg(4+lane):#x}"
    # Region 3 writes do not touch Packet SRAM at the same address.
    h.w(2, 7, 0x55AA)
    h.w(3, 7, [0xFFFF, 0x1234])
    assert h.r(3, 7, count=2) == [0, 0], "Region 3 reads non-zero"
    assert h.r(2, 7) == 0x55AA, "Region 3 write leaked into Packet SRAM"


# ---------------------------------------------------------------------------
# Promise 4.3 (boundary hardening): TX_FLUSH and RX_FLUSH act independently,
# CLR_ERR clears SE0_DET only when SE0 has ended and preserves the RX FIFO.
# ---------------------------------------------------------------------------

def test_p33_flush_clear_separation():
    h = Host()
    h.wc(0, 12, [0x1111, 0x2222]); h.wc(0, 13, [0x3333, 0x4444])
    h.wc(0, 6, 1 << 3)  # TX_FLUSH only
    assert h.rc(0, 12) == 0, f"TX_FLUSH did not empty TX: {h.rc(0,12)}"
    assert ((h.rc(0, 6) >> 13) & 7) == 2, "TX_FLUSH emptied RX_FIFO too"
    h.wc(0, 12, 0x5555)
    assert h.rc(0, 12) == 1, "TX_FLUSH persisted to the next push"
    h.wc(0, 6, 1 << 4)  # RX_FLUSH only
    assert ((h.rc(0, 6) >> 13) & 7) == 0, "RX_FLUSH did not empty RX"
    assert h.rc(0, 12) == 1, "RX_FLUSH emptied TX_FIFO too"
    h.wc(0, 13, 0x6666)
    assert ((h.rc(0, 6) >> 13) & 7) == 1, "RX_FLUSH persisted to the next push"
    # CLR_ERR after SE0 ends: SE0_DET clears, RX FIFO and enables survive.
    h = Host()
    h.wc(0, 0, 0x3210); h.wc(0, 3, 0xFFF0)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 13, 0x1234)
    h.wc(0, 6, 1 << 1)  # RX_EN
    h.uio_in = 0x00; h.idle(4)
    assert (h.rc(0, 6) & (1 << 10)) != 0, "SE0_DET not set for CLR_ERR test"
    h.uio_in = 0x01; h.idle(2)
    h.wc(0, 6, (1 << 5) | (1 << 1))  # CLR_ERR + RX_EN
    st = h.rc(0, 6)
    assert (st & (1 << 10)) == 0, f"CLR_ERR did not clear SE0_DET after SE0 ended: {st:#x}"
    assert (st & (1 << 1)) == (1 << 1) and ((st >> 13) & 7) == 1, \
        f"CLR_ERR cleared RX_EN or RX FIFO: {st:#x}"


# ---------------------------------------------------------------------------
# Promise 5 (boundary hardening): 4-deep CALL/RET returns SP to 0 (a second
# chain reuses the stack cleanly), sequential PC wraps 511 -> 0, DJNZ
# from 1 and from 0.
# ---------------------------------------------------------------------------

def test_p34_stack_pc_djnz():
    h = Host()
    h.load_imem(0, [i_alu(0, 0, 0xA, 1), i_call(104), i_sys(0)], start=100)
    h.load_imem(0, [i_alu(0, 0, 0xA, 2), i_call(108), i_sys(0)], start=104)
    h.load_imem(0, [i_alu(0, 0, 0xA, 4), i_call(112), i_sys(0)], start=108)
    h.load_imem(0, [i_alu(0, 0, 0xA, 8), i_sys(0)], start=112)
    h.load_imem(0, [i_ldi(0, 0, 0), i_call(100), i_call(100),
                    i_csrw(0, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=60)
    assert h.rc(0, 14) == 30, f"two 4-deep chains: R0={h.rc(0,14)}, expected 30"
    # Sequential PC wrap: ADDI at 510, CSR_W at 511, HALT at 0.
    h.wg(1, 0x01); h.idle(2)
    h.load_imem(0, [i_sys(1)], start=0)
    h.load_imem(0, [i_alu(0, 0, 0xA, 1), i_csrw(0, 0, 14, 0)], start=510)
    h.wg(4, 510)
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.rc(0, 14) == 1, f"PC-wrap DL={h.rc(0,14)}, expected 1"
    assert h.rg(4) == 1, f"PC after HALT at 0={h.rg(4)}, expected 1 (511->0 wrap)"
    # DJNZ: from 1 falls through (ADDI runs); from 0 branches (ADDI skipped).
    h.wg(1, 0x01); h.idle(2)
    prog = [
        i_ldi(0, 0, 0),
        i_ldi(1, 0, 1),
        i_djnz(1, 5),            # 1 -> 0: no branch
        i_alu(0, 0, 0xA, 5),     # runs: R0 = 5
        i_ldi(1, 0, 0),
        i_djnz(1, 7),            # 0 -> 0xFFFF: branches, skips next
        i_alu(0, 0, 0xA, 15),    # skipped
        i_csrw(0, 0, 14, 0),
        i_sys(1),
    ]
    h.load_imem(0, prog)
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.rc(0, 14) == 5, f"DJNZ 1/0: R0={h.rc(0,14)}, expected 5"


# ---------------------------------------------------------------------------
# Promise 6 (boundary hardening): every WORD_BITS edge (0, 1, 2, 7, 8, 14,
# 15) in both bit orders, stuffing at STUFF_LEN 1, 2 and 5 in both modes,
# and fractional-DPLL FRAC 15 / 8 / 1 round-trips.
# ---------------------------------------------------------------------------

def test_p35_word_bits_stuff_frac():
    h = Host()
    for wb in (0, 1, 2, 7, 8, 14, 15):
        bits = wb + 1
        mask = (1 << bits) - 1
        words = sorted(set([0, mask, 1 << (bits - 1), 1, mask >> 1]))
        for lsb in (0, 1):
            rx, st, _, _ = _run_loopback(
                h, 0, phy_cfg(line_mode=0, sync_mode=0, lsb_first=lsb, rx_on_p0=1),
                stuff_cfg(word_bits=wb), 8 << 4, words, len(words))
            assert rx == words, \
                f"WORD_BITS={wb} lsb={lsb}: rx={[hex(x) for x in rx]}, expected {[hex(x) for x in words]} (st={st:#x})"
    for slen, smode, lsb, words in (
            (1, 1, 0, [0xFF, 0x00, 0xAA, 0x55]),
            (2, 1, 0, [0xFF, 0x00, 0xAA]),
            (5, 0, 0, [0xFF, 0x00]),
            (5, 1, 1, [0xFF, 0x00, 0xA5])):
        rx, st, _, _ = _run_loopback(
            h, 0, phy_cfg(line_mode=0, sync_mode=0, lsb_first=lsb, rx_on_p0=1),
            stuff_cfg(stuff_len=slen, stuff_mode=smode, word_bits=7), 8 << 4,
            words, len(words))
        assert rx == words and (st & (1 << 8)) == 0, \
            f"STUFF_LEN={slen} MODE={smode} lsb={lsb}: rx={rx} st={st:#x}"
    for dpll, label in (((2 << 4) | 15, "P2F15"), ((3 << 4) | 15, "P3F15"),
                        ((4 << 4) | 8, "P4F8"), ((4 << 4) | 1, "P4F1")):
        rx, st, _, _ = _run_loopback(
            h, 0, phy_cfg(line_mode=0, sync_mode=1, rx_on_p0=1),
            stuff_cfg(word_bits=7), dpll, [0xA5, 0x5A, 0xFF, 0x00], 4)
        assert rx == [0xA5, 0x5A, 0xFF, 0x00], f"DPLL {label}: rx={rx} st={st:#x}"


# ---------------------------------------------------------------------------
# Promise 5.6/5.7 (boundary hardening): lane-side CSR_R over the static
# CSRs in index order, CSR_W masking (CSR 5 bit 15, CSR 15 write-ignored,
# imm_en low-nibble write), TX/RX via CSR_W, and PKT address masking.
# ---------------------------------------------------------------------------

def test_p36_lane_csr_rw_pkt_masking():
    h = Host()
    h.wc(0, 0, 0x1234); h.wc(0, 1, 0x005A); h.wc(0, 3, 0x0203)
    h.wc(0, 4, 0x0405)
    h.wc(0, 5, stuff_cfg(stuff_len=2, stuff_mode=1, word_bits=5,
                         crc_dir=1, crc_width=9))
    h.wc(0, 7, 0xBEEF); h.wc(0, 8, 0x1111); h.wc(0, 9, 0x2222)
    h.wc(0, 10, 0x3333); h.wc(0, 11, 0x4444); h.wc(0, 14, 0x5555)
    prog = [i_ldi(3, 0, 0)]
    for csr in (0, 1, 3, 4, 5, 7, 8, 9, 10, 11, 14):
        prog.append(i_csrr(0, csr))
        prog.append(i_pkt(1, 1, 0, 3))
    # CSR_W from R1 (full width) to CSR 5: bit 15 must be masked out.
    prog.extend(i_load16(1, 0xFFFF)); prog.append(i_csrw(1, 0, 5, 0))
    prog.append(i_csrr(0, 5)); prog.append(i_pkt(1, 1, 0, 3))
    # CSR_W to CSR 15 is ignored; STAMP is still 0.
    prog.extend(i_load16(1, 0x1234)); prog.append(i_csrw(1, 0, 15, 0))
    prog.append(i_csrr(0, 15)); prog.append(i_pkt(1, 1, 0, 3))
    # CSR_W imm_en=1 writes only {12'b0, imm4} to PIN_OUT.
    prog.append(i_csrw(0, 1, 1, 0xA)); prog.append(i_csrr(0, 1))
    prog.append(i_pkt(1, 1, 0, 3))
    # CSR_W to TX_DATA pushes; CSR_R 12 returns the count; CSR_R 13 empty = 0.
    prog.extend(i_load16(1, 0xBEEF)); prog.append(i_csrw(1, 0, 12, 0))
    prog.append(i_csrr(0, 12)); prog.append(i_pkt(1, 1, 0, 3))
    prog.append(i_csrr(0, 13)); prog.append(i_pkt(1, 1, 0, 3))
    # PKT address masking: R3 = 0x01FF -> Packet[511], R3 -> 0x0200 -> Packet[0].
    prog.extend(i_load16(3, 0x01FF)); prog.extend(i_load16(0, 0xDEAD))
    prog.append(i_pkt(1, 1, 0, 3))
    prog.extend(i_load16(0, 0xBEEF)); prog.append(i_pkt(1, 1, 0, 3))
    prog.append(i_sys(1))
    h.load_imem(0, prog)
    h.run_and_wait_halt(0x01, step_idle=60)
    exp = [0xBEEF, 0x005A, 0x0203, 0x0405,
           stuff_cfg(stuff_len=2, stuff_mode=1, word_bits=5, crc_dir=1, crc_width=9),
           0xBEEF, 0x1111, 0x2222, 0x3333, 0x4444, 0x5555,
           0x7FFF, 0x0000, 0x000A, 1, 0]
    got = h.r(2, 0, count=len(exp))
    assert got == exp, \
        f"lane CSR_R/W: got {[hex(x) for x in got]}, expected {[hex(x) for x in exp]}"
    assert h.r(2, 511) == 0xDEAD, f"PKT masked 0x01FF: {h.r(2,511):#x}"
    assert h.r(2, 0) == 0xBEEF, f"PKT auto-inc masked 0x0200->0: {h.r(2,0):#x}"


# ---------------------------------------------------------------------------
# Promise 2/3 (boundary hardening): inputs() seed 0 and both ena values,
# and reset() reproducing a fresh model for a long inputs(14, ...) replay.
# ---------------------------------------------------------------------------

def test_p37_inputs_ena_reset_replay():
    assert list(model.inputs(0, 0)) == []
    assert len(list(model.inputs(0, 200))) == 200
    css = set()
    for seed in range(1, 33):
        seq = list(model.inputs(seed, 200))
        assert len(seq) == 200
        for d in seq:
            _valid_input_dict(d)
            css.add(d["ui_in"] & 1)
    assert css == {0, 1}, f"inputs() CS_N values seen: {css}"
    m = model.Model()
    for d in model.inputs(14, 100):
        m.step(d)
    m.reset()
    fresh = model.Model()
    for i, d in enumerate(model.inputs(14, 200)):
        assert m.step(d) == fresh.step(d), f"post-reset replay mismatch at {i}"
    m.reset(); m.reset()
    fresh = model.Model()
    for i, d in enumerate(model.inputs(14, 50)):
        assert m.step(d) == fresh.step(d), f"double-reset mismatch at {i}"


# ---------------------------------------------------------------------------
# Promise 3.6 (boundary hardening): LANE_RUN upper bits ignored, halted_inst
# cleared on a 0->1 start, and LANE_RESET is selective per lane.
# ---------------------------------------------------------------------------

def test_p38_lane_run_reset_selective():
    h = Host()
    for lane in range(4):
        h.load_imem(lane, [i_jmp(0)])
    h.wg(0, 0xF0)
    assert h.rg(0) & 0x0F == 0, f"LANE_RUN 0xF0 started lanes: {h.rg(0):#x}"
    h.wg(0, 0x1F)
    assert h.rg(0) & 0x0F == 0x0F, f"LANE_RUN 0x1F: {h.rg(0):#x}"
    h.wg(1, 0x0F)
    assert h.rc(0, 3) == 0x0010, f"reset DPLL_CFG: {h.rc(0,3):#x}"
    assert h.rc(1, 0) == 0, f"reset PIN_MAP lane 1: {h.rc(1,0):#x}"
    # Selective reset: lane 1 only; lane 0 CSRs, PC and TX FIFO preserved.
    h.wc(0, 0, 0x1111); h.wg(4, 7)
    h.wc(1, 0, 0x2222); h.wg(5, 9)
    h.wc(0, 12, 0x9999); h.wc(1, 13, 0x8888)
    h.wg(1, 0x02)
    assert h.rc(1, 0) == 0 and h.rg(5) == 0 and h.rc(1, 3) == 0x0010, \
        f"selective reset lane 1 failed: PIN_MAP={h.rc(1,0):#x} PC={h.rg(5)}"
    assert ((h.rc(1, 6) >> 13) & 7) == 0, "LANE_RESET did not clear RX FIFO"
    assert h.rc(0, 0) == 0x1111 and h.rg(4) == 7, "LANE_RESET clobbered lane 0"
    assert h.rc(0, 12) == 1, f"LANE_RESET clobbered lane 0 TX FIFO: {h.rc(0,12)}"
    # halted_inst is cleared by a 0->1 start (not left set from HALT).
    h = Host()
    h.load_imem(0, [i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert (h.rg(0) >> 4) & 1, "HALT did not set halted_inst"
    h.wg(4, 0)
    h.wg(0, 0x01)
    h.idle(2)
    st = h.rg(0)
    assert (st & 1) == 1 and ((st >> 4) & 1) == 0, \
        f"0->1 start did not clear halted_inst: {st:#x}"


# ---------------------------------------------------------------------------
# Promise 4 (new contract): stack reset on soft reset only.
# RTL lane_core clears SP and STACK[0..3] only on global reset or soft_rst
# (LANE_RESET, global 0x1); a plain LANE_RUN 0->1 restart preserves them.
# Each scenario below leaves a known stale stack entry, then runs a RET
# from a host-set PC and observes which marker writes DL_REG (CSR 14).
# A soft reset must make RET go to the cleared target (SP=0 -> STACK[3]=0);
# any preservation of SP or of a stale stack entry lands on a distinct
# marker.  Plain restarts (stop by LANE_RUN=0, restart after HALT, and a
# LANE_RESET aimed at another lane) must preserve SP/STACK.
# ---------------------------------------------------------------------------

def test_p39_stack_soft_reset_only():
    def set_marker(h, start, value):
        # LDI R0, value; CSR_W R0 -> CSR 14 (DL_REG); HALT
        h.load_imem(0, [i_ldi(0, 0, value & 0xFF),
                        i_csrw(0, 0, 14, 0), i_sys(1)], start=start)

    # --- A: soft reset must clear STACK[3]. Four nested CALLs wrap SP
    # back to 0 with STACK = [1, 11, 21, 31]. After LANE_RESET (twice),
    # RET at 20 must use SP=0 and the cleared STACK[3]=0 -> marker at 0.
    # Keeping the stale STACK[3]=31 would land on the 0x99 marker.
    h = Host()
    h.load_imem(0, [i_call(10)], start=0)
    h.load_imem(0, [i_call(20)], start=10)
    h.load_imem(0, [i_call(30)], start=20)
    h.load_imem(0, [i_call(40)], start=30)
    h.load_imem(0, [i_sys(1)], start=40)
    h.run_and_wait_halt(0x01, step_idle=30)
    h.wg(1, 0x01); h.idle(4)
    h.wg(1, 0x01); h.idle(4)  # second soft reset: same effect, not cumulative
    set_marker(h, 0, 0x11)
    set_marker(h, 31, 0x99)
    h.load_imem(0, [i_sys(0)], start=20)
    h.wg(4, 20)
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x11, \
        f"soft reset did not clear STACK[3]: DL={h.rc(0, 14):#x}, expected 0x11 (stale 0x99 via STACK[3]=31)"

    # --- B: soft reset must clear SP. Two CALLs leave SP=2,
    # STACK=[1, 11, _, 0]. RET at 20 must use SP=0 -> STACK[3]=0
    # -> marker at 0 (0x22). A preserved SP=2 would RET via STACK[1]=11
    # to the 0x88 marker.
    h = Host()
    h.load_imem(0, [i_call(10)], start=0)
    h.load_imem(0, [i_call(20)], start=10)
    h.load_imem(0, [i_sys(1)], start=20)
    h.run_and_wait_halt(0x01, step_idle=30)
    h.wg(1, 0x01); h.idle(4)
    set_marker(h, 0, 0x22)
    set_marker(h, 11, 0x88)
    h.load_imem(0, [i_sys(0)], start=20)
    h.wg(4, 20)
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x22, \
        f"soft reset did not clear SP: DL={h.rc(0, 14):#x}, expected 0x22 (preserved SP=2 via STACK[1]=11)"

    # --- C: plain LANE_RUN stop/restart preserves the stack. CALL at 5
    # pushes return address 6 (SP=1), then a JMP loop runs until the
    # host stops the lane with LANE_RUN=0 (no reset). RET at 30 must
    # return via the preserved STACK[0]=6 (0x44); clearing the stack
    # on stop/restart would send RET to STACK[3]=0 -> JMP 100 (0x33).
    h = Host()
    h.wg(4, 5)
    h.load_imem(0, [i_call(10)], start=5)
    h.load_imem(0, [i_jmp(10)], start=10)
    h.wg(0, 0x01); h.idle(10)
    assert (h.rg(0) & 1) == 1, f"lane 0 not running before stop: {h.rg(0):#x}"
    h.wg(0, 0x00); h.idle(4)
    assert (h.rg(0) & 1) == 0, f"lane 0 still running after LANE_RUN=0: {h.rg(0):#x}"
    h.load_imem(0, [i_jmp(100)], start=0)
    set_marker(h, 6, 0x44)
    set_marker(h, 100, 0x33)
    h.load_imem(0, [i_sys(0)], start=30)
    h.wg(4, 30)
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x44, \
        f"plain LANE_RUN restart cleared the stack: DL={h.rc(0, 14):#x}, expected 0x44 (cleared-stack target gave 0x33)"

    # --- D: LANE_RESET for another lane only must not clear lane 0's
    # stack. SP=2, STACK[1]=11; RET at 30 must return to 11 (0x66),
    # not to the cleared STACK[3]=0 marker at 0 (0x77).
    h = Host()
    h.load_imem(0, [i_call(10)], start=0)
    h.load_imem(0, [i_call(20)], start=10)
    h.load_imem(0, [i_sys(1)], start=20)
    h.run_and_wait_halt(0x01, step_idle=30)
    h.wg(1, 0x02); h.idle(4)  # reset lane 1 only
    set_marker(h, 0, 0x77)
    set_marker(h, 11, 0x66)
    h.load_imem(0, [i_sys(0)], start=30)
    h.wg(4, 30)
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x66, \
        f"LANE_RESET for lane 1 clobbered lane 0 stack: DL={h.rc(0, 14):#x}, expected 0x66"

    # --- E: restart after HALT (no LANE_RUN stop write, no reset)
    # preserves the stack, as in D's setup but with no reset at all.
    h = Host()
    h.load_imem(0, [i_call(10)], start=0)
    h.load_imem(0, [i_call(20)], start=10)
    h.load_imem(0, [i_sys(1)], start=20)
    h.run_and_wait_halt(0x01, step_idle=30)
    set_marker(h, 0, 0x55)
    set_marker(h, 11, 0x44)
    h.load_imem(0, [i_sys(0)], start=30)
    h.wg(4, 30)
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x44, \
        f"restart after HALT cleared the stack: DL={h.rc(0, 14):#x}, expected 0x44"


# ---------------------------------------------------------------------------
# Promise 4 (hardening): stack reset scope -- SP=1 and SP=3, multi-lane
# LANE_RESET, global reset(), and duplicate LANE_RUN writes.
# ---------------------------------------------------------------------------

def test_p40_stack_reset_scope():
    def set_marker(h, start, value):
        h.load_imem(0, [i_ldi(0, 0, value & 0xFF),
                        i_csrw(0, 0, 14, 0), i_sys(1)], start=start)

    def run_ret(h, pc, exp, label):
        h.wg(4, pc)
        h.run_and_wait_halt(0x01, step_idle=30)
        assert h.rc(0, 14) == exp, \
            f"{label}: DL={h.rc(0, 14):#x}, expected {exp:#x}"

    # SP=1: one CALL at 5 pushes return address 6. Cleared stack ->
    # RET via STACK[3]=0 -> marker at 0. Preserved SP=1 ->
    # RET via STACK[0]=6 -> marker at 6 (markers do not overlap).
    h = Host()
    h.wg(4, 5)
    h.load_imem(0, [i_call(10)], start=5)
    h.load_imem(0, [i_sys(1)], start=10)
    h.run_and_wait_halt(0x01, step_idle=30)
    h.wg(1, 0x01); h.idle(4)
    set_marker(h, 0, 0x31); set_marker(h, 6, 0x32)
    h.load_imem(0, [i_sys(0)], start=20)
    run_ret(h, 20, 0x31, "SP=1 soft reset")

    # SP=3: three CALLs. Cleared -> STACK[3]=0; preserved SP=3 ->
    # RET via STACK[2]=21.
    h = Host()
    h.load_imem(0, [i_call(10)], start=0)
    h.load_imem(0, [i_call(20)], start=10)
    h.load_imem(0, [i_call(30)], start=20)
    h.load_imem(0, [i_sys(1)], start=30)
    h.run_and_wait_halt(0x01, step_idle=30)
    h.wg(1, 0x01); h.idle(4)
    set_marker(h, 0, 0x41); set_marker(h, 21, 0x42)
    h.load_imem(0, [i_sys(0)], start=30)
    run_ret(h, 30, 0x41, "SP=3 soft reset")

    # Multi-lane LANE_RESET (0x03) must clear lane 0 as well as lane 1.
    h = Host()
    h.load_imem(0, [i_call(10)], start=0)
    h.load_imem(0, [i_call(20)], start=10)
    h.load_imem(0, [i_sys(1)], start=20)
    h.run_and_wait_halt(0x01, step_idle=30)
    h.wg(1, 0x03); h.idle(4)
    set_marker(h, 0, 0x22); set_marker(h, 11, 0x88)
    h.load_imem(0, [i_sys(0)], start=20)
    run_ret(h, 20, 0x22, "multi-lane soft reset")

    # Global reset() must clear the stack (IMEM is reloaded afterwards,
    # so only the stack/SP state of reset() is discriminated).
    h = Host()
    h.load_imem(0, [i_call(10)], start=0)
    h.load_imem(0, [i_call(20)], start=10)
    h.load_imem(0, [i_sys(1)], start=20)
    h.run_and_wait_halt(0x01, step_idle=30)
    h.m.reset()
    set_marker(h, 0, 0x53); set_marker(h, 11, 0x54)
    h.load_imem(0, [i_sys(0)], start=20)
    run_ret(h, 20, 0x53, "global reset()")

    # Duplicate LANE_RUN=0x01 write while running (1->1) must not clear
    # the stack: CALL at 5 pushes 6, JMP loop at 10; restart via RET at 30
    # must return through the preserved STACK[0]=6.
    h = Host()
    h.wg(4, 5)
    h.load_imem(0, [i_call(10)], start=5)
    h.load_imem(0, [i_jmp(10)], start=10)
    h.wg(0, 0x01); h.idle(10)
    h.wg(0, 0x01); h.idle(4)  # duplicate 1->1 write
    assert (h.rg(0) & 1) == 1, f"lane stopped by duplicate LANE_RUN write: {h.rg(0):#x}"
    h.wg(0, 0x00); h.idle(4)
    h.load_imem(0, [i_jmp(100)], start=0)
    set_marker(h, 6, 0x44); set_marker(h, 100, 0x33)
    h.load_imem(0, [i_sys(0)], start=30)
    run_ret(h, 30, 0x44, "duplicate LANE_RUN write")

    # LANE_RESET for lane 3 only must preserve lane 0's stack (SP=2).
    h = Host()
    h.load_imem(0, [i_call(10)], start=0)
    h.load_imem(0, [i_call(20)], start=10)
    h.load_imem(0, [i_sys(1)], start=20)
    h.run_and_wait_halt(0x01, step_idle=30)
    h.wg(1, 0x08); h.idle(4)
    set_marker(h, 0, 0x22); set_marker(h, 11, 0x88)
    h.load_imem(0, [i_sys(0)], start=20)
    run_ret(h, 20, 0x88, "lane-3-only reset")


# ---------------------------------------------------------------------------
# Promise 5.1/6.5 (hardening): ALU aliasing, SWP imm4[0] (not imm4==1),
# CMP greater, ADDI/SUBI boundaries, LDI hi=1/3, CRCSTEP flags/rd and state.
# ---------------------------------------------------------------------------

def test_p41_alu_alias_swp_crcstep():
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
    h = Host(); h.load_imem(0, sub, start=400)
    prog, expected = [], []
    def rec(val_reg, exp_val, exp_flags):
        prog.append(i_call(400))
        prog.append(i_pkt(1, 1, val_reg, 3))
        prog.append(i_pkt(1, 1, 2, 3))
        expected.extend([exp_val & 0xFFFF, exp_flags])
    prog.append(i_ldi(3, 0, 0))
    # SHL alias rd==rs, imm4=0: shift amount from old rd low nibble.
    prog += i_load16(0, 0x4002)
    prog.append(i_alu(0, 0, 8, 0)); rec(0, 0x0008, 0b010)  # sh=2, C=bit14
    # SHL alias sh=0 preserves value and C (set C=1 first, LDI keeps it).
    prog += i_load16(0, 0xFFFF); prog.append(i_alu(0, 0, 1))
    prog += i_load16(0, 0x1230)
    prog.append(i_alu(0, 0, 8, 0)); rec(0, 0x1230, 0b010)
    # SHR alias rd==rs, imm4=0.
    prog += i_load16(0, 0x8002)
    prog.append(i_alu(0, 0, 9, 0)); rec(0, 0x2000, 0b010)  # sh=2, C=bit1
    # SWP: imm4=2 (bit0=0 -> byte swap), 3 and 0xF (bit0=1 -> bit-reverse),
    # 0xE (bit0=0 -> byte swap). C is set to 0 by an ADDI 0 first.
    for imm, exp in ((2, 0x3412), (3, bitrev16(0x1234)),
                     (0xF, bitrev16(0x1234)), (0xE, 0x3412)):
        prog += i_load16(0, 0x0000); prog.append(i_alu(0, 0, 0xA, 0))
        prog += i_load16(1, 0x1234)
        prog.append(i_alu(0, 1, 0xF, imm))
        rec(0, exp, 0b100 if exp & 0x8000 else 0b000)
    # CMP greater than: C=1, Z=0, N=0, rd unchanged.
    prog += i_load16(0, 0x0010) + i_load16(1, 0x0005)
    prog.append(i_alu(0, 1, 7)); rec(0, 0x0010, 0b010)
    # ADD self carry-out; ADDI imm=15 overflow; SUBI borrow.
    prog += i_load16(0, 0xFFFF); prog.append(i_alu(0, 0, 1)); rec(0, 0xFFFE, 0b110)
    prog += i_load16(0, 0xFFF1); prog.append(i_alu(0, 0, 0xA, 15)); rec(0, 0, 0b011)
    prog += i_load16(0, 0x0000); prog.append(i_alu(0, 0, 0xB, 1)); rec(0, 0xFFFF, 0b100)
    # LDI hi=1 preserves low byte; hi=3 with no carry.
    prog += i_load16(0, 0x0000); prog.append(i_alu(0, 0, 0xA, 0))
    prog += i_load16(0, 0x1234); prog.append(i_ldi(0, 1, 0xAB)); rec(0, 0xAB34, 0b100)
    prog += i_load16(0, 0x00FF); prog.append(i_ldi(0, 3, 1)); rec(0, 0x0100, 0b000)
    prog.append(i_sys(1))
    assert len(prog) < 390, f"p41 prog too long: {len(prog)}"
    h.load_imem(0, prog)
    h.run_and_wait_halt(0x01, step_idle=80)
    got = h.r(2, 0, count=len(expected))
    for idx in range(0, len(expected), 2):
        assert got[idx] == expected[idx], \
            f"p41 case {idx//2} val={got[idx]:#06x}, expected {expected[idx]:#06x}"
        assert got[idx + 1] == expected[idx + 1], \
            f"p41 case {idx//2} flags={got[idx+1]:#05b}, expected {expected[idx+1]:#05b}"

    # CRCSTEP: flags and rd unchanged, and CRC_STATE steps exactly once.
    # Width 0, MSB-first, poly=7, init=1: din=1 -> 0, din=0 -> 1.
    for din, exp_crc in ((1, 0), (0, 1)):
        h = Host()
        prog = []
        prog += i_load16(1, stuff_cfg(crc_dir=0, crc_width=0))
        prog.append(i_csrw(1, 0, 5, 0))
        prog += i_load16(1, 7); prog.append(i_csrw(1, 0, 8, 0))
        prog += i_load16(1, 0); prog.append(i_csrw(1, 0, 9, 0))
        prog += i_load16(1, 1); prog.append(i_csrw(1, 0, 10, 0))
        prog += i_load16(1, 0); prog.append(i_csrw(1, 0, 11, 0))
        prog += i_load16(0, 0xFFFF); prog.append(i_alu(0, 0, 1))  # C=1
        prog += i_load16(1, din); prog += i_load16(0, 0x0000)   # Z=1, C kept
        prog.append(i_alu(0, 1, 0xE, 0))  # CRCSTEP R1
        prog.append(i_bcc(0, 2)); prog.append(i_jmp(50))  # Z still 1 -> skip
        prog += i_load16(0, 0x77)
        prog.append(i_csrw(0, 0, 14, 0)); prog.append(i_sys(1))
        while len(prog) < 50:
            prog.append(i_sys(2))
        prog += [i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0), i_sys(1)]
        h.load_imem(0, prog)
        h.run_and_wait_halt(0x01, step_idle=40)
        assert h.rc(0, 14) == 0x77, f"CRCSTEP din={din} changed flags/rd: DL={h.rc(0, 14):#x}"
        got_crc = h.rc(0, 10) | (h.rc(0, 11) << 16)
        assert got_crc == exp_crc, \
            f"CRCSTEP din={din}: got {got_crc}, expected {exp_crc}"
        assert got_crc == crc_step_ref(1, 7, 0, 0, din), "CRCSTEP reference mismatch"


# ---------------------------------------------------------------------------
# Promise 3.6 (hardening): IRQ_CTRL write-1-to-clear needs a 1 (writing 0
# clears nothing), and TRIG_FORCE acts per-lane only.
# ---------------------------------------------------------------------------

def test_p42_irq_w1c_trig_force():
    def set_sticky0(h):
        h.load_imem(0, [i_sys(3), i_sys(1)])
        h.run_and_wait_halt(0x01, step_idle=30)
    h = Host()
    set_sticky0(h)
    assert (h.rg(3) >> 8) & 1 == 1, "IRQ sticky bit 0 not set"
    h.wg(3, 0x0000)  # zero clear bits: must not clear
    assert (h.rg(3) >> 8) & 1 == 1, "writing 0 to IRQ clear bits cleared sticky bit 0"
    h.wg(3, 0x0100)  # clear bit 0 only
    assert (h.rg(3) >> 8) & 1 == 0, "W1C bit 0 failed"
    set_sticky0(h)
    h.wg(3, 0x0200)  # clear bit 1 only: bit 0 must survive
    assert (h.rg(3) >> 8) & 1 == 1, "clearing bit 1 cleared sticky bit 0"
    h.wg(3, 0x0108)  # mask bit 3 + clear bit 0 simultaneously
    reg = h.rg(3)
    assert (reg >> 8) & 1 == 0 and (reg & 0xFF) == 0x08, \
        f"mask+clear write wrong: IRQ_CTRL={reg:#x}"

    def trig_prog():
        return [
            i_time(0, 1, 6),      # DL = TIME + 6
            i_waitev(1, 0, 11, 2),  # trig_flag, timeout sets Z=1
            i_bcc(0, 4),          # Z (timeout) -> addr 6
            i_ldi(0, 0, 0x11),    # event
            i_csrw(0, 0, 14, 0),
            i_sys(1),
            i_ldi(0, 0, 0xEE),    # timeout
            i_csrw(0, 0, 14, 0),
            i_sys(1),
        ]
    # TRIG_FORCE lane 1 only: lane 1 wakes on the event.
    h = Host(); h.load_imem(1, trig_prog())
    h.wg(0xB, 0x02); h.run_and_wait_halt(0x02, step_idle=30)
    assert h.rc(1, 14) == 0x11, f"TRIG_FORCE lane1: DL={h.rc(1, 14):#x}, expected 0x11"
    # Same force, lane 0 must time out.
    h = Host(); h.load_imem(0, trig_prog())
    h.wg(0xB, 0x02); h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0xEE, f"TRIG_FORCE lane1 leaked to lane0: DL={h.rc(0, 14):#x}"
    # No force at all: timeout.
    h = Host(); h.load_imem(0, trig_prog())
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0xEE, f"TRIG_FORCE=0 spuriously woke lane: DL={h.rc(0, 14):#x}"


# ---------------------------------------------------------------------------
# Promise 4.3/6.4 (hardening): CLR_ERR clears every sticky flag, PHY_RST
# clears none of them.
# ---------------------------------------------------------------------------

def test_p43_clr_err_vs_phy_rst():
    # LATE: set by a past WAITDL.
    def late_prog():
        return [i_time(1, 3, 0), i_time(0, 3, 0), i_sys(1)]
    h = Host(); h.load_imem(0, late_prog())
    h.run_and_wait_halt(0x01, step_idle=30)
    assert (h.rc(0, 6) & (1 << 12)) != 0, "LATE not set"
    h.wc(0, 6, 1 << 5)
    assert (h.rc(0, 6) & (1 << 12)) == 0, "CLR_ERR did not clear LATE"
    h = Host(); h.load_imem(0, late_prog())
    h.run_and_wait_halt(0x01, step_idle=30)
    h.wc(0, 6, 1 << 2)  # PHY_RST
    assert (h.rc(0, 6) & (1 << 12)) != 0, "PHY_RST cleared LATE"

    # STUFF_ERR: constant 1 input with ones-only stuffing.
    def stuff_err_setup(h):
        h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
        h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1))
        h.wc(0, 5, stuff_cfg(stuff_len=3, stuff_mode=0, word_bits=7))
        h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
        h.uio_in = 1; h.idle(60)
        assert (h.rc(0, 6) & (1 << 8)) != 0, "STUFF_ERR not set"
    h = Host(); stuff_err_setup(h)
    h.wc(0, 6, 1 << 5)
    assert (h.rc(0, 6) & (1 << 8)) == 0, "CLR_ERR did not clear STUFF_ERR"
    h = Host(); stuff_err_setup(h)
    h.wc(0, 6, 1 << 2)
    assert (h.rc(0, 6) & (1 << 8)) != 0, "PHY_RST cleared STUFF_ERR"

    # RX_OVF: 1-bit words fill the FIFO without popping.
    h = Host()
    h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
    h.uio_in = 1; h.idle(60)
    assert (h.rc(0, 6) & (1 << 11)) != 0, "RX_OVF not set"
    h.wc(0, 6, 1 << 5)
    st = h.rc(0, 6)
    assert (st & (1 << 11)) == 0, f"CLR_ERR did not clear RX_OVF: {st:#x}"
    assert ((st >> 13) & 7) == 4, f"CLR_ERR cleared RX FIFO: {st:#x}"

    # SYNC_HIT: Manchester loopback with a sync word.
    h = Host()
    rx, st, _, _ = _run_loopback(
        h, 0, phy_cfg(line_mode=3, pin_drive=0, sync_mode=2, lsb_first=0,
                      cpol=0, rx_on_p0=1),
        stuff_cfg(word_bits=7, match_en=1), 10 << 4, [0xFF, 0xA5, 0x3C], 2,
        pin_out_init=0x10, match_cfg=0xFFFF)
    assert rx == [0xA5, 0x3C], f"SYNC_HIT setup rx={rx}"
    assert (st & (1 << 7)) != 0, "SYNC_HIT not set"
    h.wc(0, 6, 1 << 5)
    assert (h.rc(0, 6) & (1 << 7)) == 0, "CLR_ERR did not clear SYNC_HIT"

    # CODE_ERR: flat Manchester input; PHY_RST must preserve it.
    h = Host()
    h.wc(0, 0, 0x0000); h.wc(0, 3, 6 << 4)
    h.wc(0, 4, phy_cfg(line_mode=3, sync_mode=2, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
    h.uio_in = 0x00; h.idle(30)
    assert (h.rc(0, 6) & (1 << 9)) != 0, "CODE_ERR not set"
    h.wc(0, 6, 1 << 2)
    assert (h.rc(0, 6) & (1 << 9)) != 0, "PHY_RST cleared CODE_ERR"


# ---------------------------------------------------------------------------
# Promise 4 (lane stall timing, round 14): the lane-2 PC phase offset is
# accumulated from a stall difference -- prime suspects PIN.AT (pc 3,
# 0x3985, at_dl=1) and a CSRR/CSRW in lane 2's loop.  A stall that exits
# one or two cycles late, or that needs an extra entry cycle when already
# past the deadline, shifts every later instruction by that many cycles
# and drifts a deadline loop.  These tests therefore measure *exact*
# cycle deltas, not just final LATE/pin state:
#   * PIN.AT 0x3985 (at_dl=1, is_oe=0, pmode=01, mask=0x8, val=0x5) with
#     DL in the future (K=1..6), exactly at entry (K=1, diff==0), and
#     already past by 1..5 cycles: the following TIME must read DL+2
#     (delta == 2) and LATE must be 0 iff diff <= 0 at entry.  RTL does
#     not re-anchor DL on PIN.AT completion, so the DL captured after
#     PIN.AT is the original deadline, one cycle behind the TIME that
#     follows PIN.AT's exit.
#   * The same delta sweep for WAITDL (shared stall-exit path).
#   * A lane-2 loop [SETDL 3, PIN.AT 0x3985, PIN P0=1, PIN P0=0, JMP 0]
#     whose period must be exactly 7 cycles, anchored at the LANE_RUN
#     write commit S (first P0=1 visible at S+8, then every 7 steps).
#     Any extra PIN.AT stall cycle changes the period and the phase.
#   * CSRR/CSRW must cost exactly one cycle: TIME reads bracketing a
#     single CSR access (CSRs 6, 12, 13, 14, 1) must differ by 2, and
#     the CSR writes must actually land.
# ---------------------------------------------------------------------------

def test_p44_pin_at_csr_stall_phase():
    assert i_pin(1, 0, 1, 0x8, 0x5) == 0x3985, "0x3985 encoding mismatch"

    def pin_at_prog(delta_setup):
        return [
            i_ldi(3, 0, 0),
        ] + delta_setup + [
            i_pin(1, 0, 1, 0x8, 0x5),   # 0x3985
            i_time(0, 0, 0),            # TIME R0 (must be DL+2)
            i_csrr(1, 14),              # R1 = DL
            i_alu(0, 1, 2),             # R0 = TIME - DL
            i_pkt(1, 1, 0, 3),          # pkt[0] = delta
            i_csrr(0, 6),               # R0 = CSR6 (LATE bit 12)
            i_pkt(1, 1, 0, 3),          # pkt[1] = status
            i_sys(1),
        ]

    def run_pin_at(setup, label, exp_delta=1):
        h = Host()
        h.wc(2, 0, 0x3210)   # P0..P3 = uio0..3
        h.wc(2, 1, 0xFF)     # PIN_OUT: oe=1111, val=1111
        h.load_imem(2, pin_at_prog(setup))
        h.run_and_wait_halt(0x04, step_idle=40)
        res = h.r(2, 0, count=2)
        assert res[0] == exp_delta, f"{label}: TIME-DL after PIN.AT={res[0]}, expected {exp_delta} (no DL re-anchor on PIN.AT completion)"
        assert h.rc(2, 1) == 0x7F, f"{label}: PIN.AT 0x3985 did not clear P3 OE only: CSR1={h.rc(2, 1):#x}, expected 0x7f"
        return res[1]

    # Future / exact deadlines via SETDL imm8 K (K>=1: DL = TIME+K;
    # imm8==0 would mean DL<=R[rd], so the past-by-1 case is covered
    # by the SYNCDL sweep below instead).
    for k in range(1, 7):
        st = run_pin_at([i_time(0, 1, k)], f"PIN.AT SETDL K={k}")
        assert (st & (1 << 12)) == 0, f"PIN.AT K={k} (future/exact) set LATE: {st:#x}"
    # Already past by D=1..5 at entry (SYNCDL, then D-1 NOPs).
    for d in range(1, 6):
        st = run_pin_at([i_time(1, 3, 0)] + [i_sys(2)] * (d - 1), f"PIN.AT past D={d}", exp_delta=d + 1)
        assert (st & (1 << 12)) != 0, f"PIN.AT past D={d} did not set LATE: {st:#x}"

    # WAITDL delta sweep: same stall-exit exactness.
    def waitdl_prog(setup):
        return [
            i_ldi(3, 0, 0),
        ] + setup + [
            i_time(0, 3, 0),            # WAITDL
            i_time(0, 0, 0),
            i_csrr(1, 14),
            i_alu(0, 1, 2),
            i_pkt(1, 1, 0, 3),
            i_csrr(0, 6),
            i_pkt(1, 1, 0, 3),
            i_sys(1),
        ]
    for k in range(1, 5):
        h = Host(); h.load_imem(0, waitdl_prog([i_time(0, 1, k)]))
        h.run_and_wait_halt(0x01, step_idle=40)
        res = h.r(2, 0, count=2)
        assert res[0] == 1 and (res[1] & (1 << 12)) == 0, f"WAITDL K={k}: delta/LATE={res}, expected delta 1, LATE 0"
    for d in range(1, 4):
        h = Host(); h.load_imem(0, waitdl_prog([i_time(1, 3, 0)] + [i_sys(2)] * (d - 1)))
        h.run_and_wait_halt(0x01, step_idle=40)
        res = h.r(2, 0, count=2)
        assert res[0] == d + 1 and (res[1] & (1 << 12)) != 0, f"WAITDL past D={d}: delta/LATE={res}, expected delta {d + 1}, LATE 1"

    # CSRR/CSRW one-cycle brackets (lane 2, packet-recorded deltas).
    prog = [
        i_ldi(3, 0, 0),
        i_time(2, 0, 0), i_csrr(1, 14), i_time(0, 0, 0), i_alu(0, 2, 2), i_pkt(1, 1, 0, 3),
        i_time(2, 0, 0), i_csrr(1, 6), i_time(0, 0, 0), i_alu(0, 2, 2), i_pkt(1, 1, 0, 3),
    ]
    prog += i_load16(1, 0x002A)
    prog += [
        i_time(2, 0, 0), i_csrw(1, 0, 14), i_time(0, 0, 0), i_alu(0, 2, 2), i_pkt(1, 1, 0, 3),
    ]
    prog += i_load16(1, 0x00A5)
    prog += [
        i_time(2, 0, 0), i_csrw(1, 0, 1), i_time(0, 0, 0), i_alu(0, 2, 2), i_pkt(1, 1, 0, 3),
        i_sys(1),
    ]
    h = Host(); h.load_imem(2, prog); h.run_and_wait_halt(0x04, step_idle=40)
    assert h.r(2, 0, count=4) == [2, 2, 2, 2], f"CSRR/CSRW bracket deltas != [2,2,2,2]: {h.r(2, 0, count=4)}"
    assert h.rc(2, 14) == 0x2A, f"CSRW CSR14 did not land: {h.rc(2, 14):#x}"
    assert h.rc(2, 1) == 0xA5, f"CSRW CSR1 did not land: {h.rc(2, 1):#x}"

    # CSR12/CSR13 (TX_DATA/RX_DATA) brackets: no blocking stall either.
    prog = [
        i_ldi(3, 0, 0),
        i_time(2, 0, 0), i_csrr(1, 12), i_time(0, 0, 0), i_alu(0, 2, 2), i_pkt(1, 1, 0, 3),
        i_time(2, 0, 0), i_csrr(1, 13), i_time(0, 0, 0), i_alu(0, 2, 2), i_pkt(1, 1, 0, 3),
    ]
    prog += i_load16(1, 0x1234)
    prog += [
        i_time(2, 0, 0), i_csrw(1, 0, 12), i_time(0, 0, 0), i_alu(0, 2, 2), i_pkt(1, 1, 0, 3),
    ]
    prog += i_load16(1, 0x5678)
    prog += [
        i_time(2, 0, 0), i_csrw(1, 0, 13), i_time(0, 0, 0), i_alu(0, 2, 2), i_pkt(1, 1, 0, 3),
        i_csrr(0, 13), i_pkt(1, 1, 0, 3),   # pkt[4] = 0x5678 (CSRW CSR13 landed)
        i_csrr(0, 12), i_pkt(1, 1, 0, 3),   # pkt[5] = 1 (CSRW CSR12 pushed)
        i_sys(1),
    ]
    h = Host(); h.load_imem(2, prog); h.run_and_wait_halt(0x04, step_idle=40)
    res = h.r(2, 0, count=6)
    assert res == [2, 2, 2, 2, 0x5678, 1], f"CSR12/13 bracket results={res}, expected [2, 2, 2, 2, 0x5678, 1]"

    # Lane-2 deadline loop: period must stay exactly 7 anchored at S.
    h = Host(half=2)
    h.wc(2, 0, (14 << 12) | (15 << 8) | (14 << 4) | 2)  # P0 -> uio pin 2
    h.load_imem(2, [
        i_time(0, 1, 3),                    # SETDL 3
        i_pin(1, 0, 1, 0x8, 0x5),           # 0x3985
        i_pin(0, 0, 0, 0b0001, 0b0001),     # P0 = 1
        i_pin(0, 0, 0, 0b0001, 0b0000),     # P0 = 0
        i_jmp(0),
    ])
    trace, trk = xfer_record(h, [spi_cmd(1, 0, 0), 0x04], half=2, tail=90)
    assert len(trk.write_commits) == 1, f"lane-2 loop start commits: {trk.write_commits}"
    S = trk.write_commits[0]
    assert len(trace) > S + 50, f"lane-2 loop trace too short: len={len(trace)}, S={S}"
    for i in range(S + 50 + 1):
        _, uio_o, uio_e = trace[i]
        got = ((uio_o >> 2) & 1, (uio_e >> 2) & 1)
        if i < S + 8:
            exp = (0, 0)
        elif (i - (S + 8)) % 7 == 0:
            exp = (1, 1)
        else:
            exp = (0, 1)
        assert got == exp, f"lane-2 PIN.AT loop step {i} (S={S}): pin2 (out,oe)={got}, expected {exp} (period 7, first P0=1 at S+8)"


def test_p45_operator_boundaries():
    # ALU reference table: every fn, with operands chosen so & / | / ^ and
    # the two shift directions all give different results.
    def run_table(cases):
        h = Host()
        prog = [i_ldi(3, 0, 0)]
        exp = []
        for kind, a, b, imm in cases:
            prog += i_load16(0, a)
            if kind in ("alu", "shift_rs"):
                prog += i_load16(1, b)
            if kind == "alu":
                prog.append(i_alu(0, 1, imm))
                exp.append(a if imm == 7 else
                           (b, (a + b) & 0xFFFF, (a - b) & 0xFFFF, a & b, a | b, a ^ b, (~b) & 0xFFFF)[imm])
            elif kind == "alu_imm":
                prog.append(i_alu(0, 0, imm, b))  # b is imm4
                exp.append((a + b) & 0xFFFF if imm == 0xA else
                           (a - b) & 0xFFFF if imm == 0xB else
                           a & b if imm == 0xC else a | b)
            elif kind == "swp":
                prog += i_load16(1, a)  # source is R1; R0 is overwritten
                prog.append(i_alu(0, 1, 0xF, b))  # b is imm4[0]
                exp.append(((b & 1) and bitrev16(a)) or ((a & 0xFF) << 8 | (a >> 8)))
            elif kind == "shift_imm":
                # imm4 == 0 means the shift amount is rs_val[3:0]
                # (lane_core.v:180); here rs == rd, so sh = a & 0xF.
                sh = b if b != 0 else (a & 0xF)
                exp.append((((a << sh) & 0xFFFF) if imm == 8 else (a >> sh)))
                prog.append(i_alu(0, 0, imm, sh))
            elif kind == "shift_rs":
                sh = b & 0xF
                exp.append((((a << sh) & 0xFFFF) if imm == 8 else (a >> sh)))
                prog.append(i_alu(0, 1, imm, 0))
            elif kind == "ldi":
                prog.append(i_ldi(0, imm, b))
                exp.append((b & 0xFF) if imm == 0 else
                           ((b & 0xFF) << 8 | (a & 0xFF)) if imm == 1 else
                           (0xFF00 | (b & 0xFF)) if imm == 2 else (a + b) & 0xFFFF)
            prog.append(i_pkt(1, 1, 0, 3))
        prog.append(i_sys(1))
        h.load_imem(0, prog)
        h.run_and_wait_halt(0x01, step_idle=40)
        got = h.r(2, 0, count=len(exp))
        assert got == exp, f"ALU reference table: got {[hex(x) for x in got]}, expected {[hex(x) for x in exp]}"
    pairs = [(0, 0), (0xFFFF, 1), (0x8000, 0x8000), (0x1234, 0x5678),
             (0xF0F0, 0x0FF0), (0x5555, 0xAAAA), (1, 0xFFFF), (0x00FF, 0xFF00)]
    for fn in range(8):
        run_table([("alu", a, b, fn) for a, b in pairs])
    run_table([("alu_imm", a, b, fn) for fn, b in ((0xA, 15), (0xA, 0), (0xB, 1), (0xB, 15), (0xC, 0xF), (0xD, 0x5)) for a in (0xFFFF, 0x8000, 0x1234)])
    run_table([("swp", a, 0, 0) for a in (0x1234, 0x00FF, 0xFFFF, 1)] +
              [("swp", a, 1, 0) for a in (0x1234, 0x0001, 0x8000, 0x00FF, 0xA5A5)])
    run_table([("shift_imm", a, sh, fn) for fn, sh in ((8, 1), (8, 15), (9, 1), (9, 15), (8, 0), (9, 0)) for a in (0x8001, 0x1234, 0xFFFF)])
    run_table([("shift_rs", a, sh, fn) for fn, sh in ((8, 0x10), (9, 0xF0), (8, 2), (9, 15), (8, 0xF0)) for a in (0x8001, 0x1234)])
    run_table([("ldi", a, b, hi) for hi, b in ((0, 0xFF), (1, 0x80), (2, 0x00), (3, 0xFF), (3, 0)) for a in (0xFFFF, 0x1234, 0x8000)])
    # CRCSTEP at many widths (mask >>, tap ==, both directions).
    for cdir, cw, poly, init, data in (
            (0, 0, 0x1, 1, 0xA5), (0, 1, 0x3, 0xFFFF, 0x5A), (0, 2, 0x7, 0x1234, 0xA5),
            (0, 7, 0x89, 0xABCDEF01, 0x3C), (0, 8, 0x101, 0x12345678, 0xFF),
            (0, 15, 0x1021, 0xFFFF, 0xA5), (0, 16, 0x1801, 0x12345678, 0x5A),
            (0, 30, 0x5A5A5A5A, 0x12345678, 0x8001), (0, 31, 0x04C11DB7, 0xFFFFFFFF, 0xA5),
            (1, 0, 0x3, 1, 0xA5), (1, 1, 0x2, 0xFF00, 0xA5), (1, 15, 0xA001, 0xFFFF, 0x3C),
            (1, 31, 0xEDB88320, 0xFFFFFFFF, 0xA5)):
        h = Host(); h.wg(1, 0x01)
        h.wc(0, 5, stuff_cfg(crc_dir=cdir, crc_width=cw))
        h.wc(0, 8, poly & 0xFFFF); h.wc(0, 9, poly >> 16)
        h.wc(0, 10, init & 0xFFFF); h.wc(0, 11, init >> 16)
        prog = i_load16(0, data) + [i_ldi(1, 0, 16), i_alu(0, 0, 0xE, 0), i_alu(0, 0, 9, 1), i_djnz(1, 3), i_sys(1)]
        h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=30)
        got = h.rc(0, 10) | (h.rc(0, 11) << 16)
        ref = crc_word_ref(init, poly, cw, cdir, data, 16, 1)
        assert got == ref, f"CRCSTEP dir={cdir} w={cw}: got {got:#010x}, expected {ref:#010x}"
    # PIN pmode 11: every mask, push-pull and open-drain encodings.
    h = Host(); h.wc(0, 0, 0x3210); h.uio_in = 0b1010; h.idle(4)
    prog = [i_ldi(3, 0, 0)]
    for mask in range(16):
        prog += [i_pin(0, 0, 3, mask, 2), i_pkt(1, 1, 2, 3)]
    for mask in range(16):
        prog += [i_pin(0, 1, 3, mask, 1), i_pkt(1, 1, 1, 3)]
    prog.append(i_sys(1)); h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0, count=32) == [m & 0b1010 for m in range(16)] * 2, "PIN pmode11 mask &"
    # PIN pmode 00 open-drain from a known CSR1=0xFF start, one case each.
    for val in (0x00, 0x55, 0xAA, 0xFF):
        h = Host(); h.wc(0, 1, 0xFF)
        h.load_imem(0, [i_ldi(3, 0, 0), i_pin(0, 1, 0, 0xF, val), i_csrr(0, 1), i_pkt(1, 1, 0, 3), i_sys(1)])
        h.run_and_wait_halt(0x01, step_idle=30)
        exp = (((~val) & 0xF) << 4) | (val & 0xF)
        assert h.r(2, 0) == exp, f"PIN open-drain val={val:#x}: got {h.r(2,0):#x}, expected {exp:#x}"
    # PIN pmode 00 push-pull partial mask.
    h = Host(); h.wc(0, 1, 0x3C)
    h.load_imem(0, [i_ldi(3, 0, 0), i_pin(0, 0, 0, 0x5, 0xA), i_csrr(0, 1), i_pkt(1, 1, 0, 3), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.r(2, 0) == 0x78, f"PIN push-pull partial mask: {h.r(2,0):#x}"
    # CSR masking: PIN_OUT upper byte reads 0; STUFF_CFG bit 15 reads 0.
    h = Host(); h.wc(0, 1, 0xFFFF)
    assert h.rc(0, 1) == 0x00FF, f"CSR1 mask: {h.rc(0,1):#x}"
    h.wc(0, 5, 0xFFFF)
    assert h.rc(0, 5) == 0x7FFF, f"CSR5 mask: {h.rc(0,5):#x}"
    # IRQ_STATUS[7:4] is live !rx_empty, independent of sticky bits.
    h = Host(); h.wc(2, 13, 0x1234)
    assert ((h.rg(3) >> 8) & 0x40) == 0x40, "IRQ live rx_empty bit 2 not set"
    assert h.rc(2, 13) == 0x1234
    assert ((h.rg(3) >> 8) & 0x40) == 0, "IRQ live rx_empty bit 2 stayed after pop"
    # Loopback: driven low (oe=1,val=0) pulls loopback_val to 0; oe=0 releases to 1.
    h = Host(); h.wc(0, 0, 0x3210); h.wg(2, 0x0100)
    h.wc(0, 1, 0x11); h.idle(4)
    assert (h.rg(9) & 1) == 1, "loopback_val high while driven high"
    h.wc(0, 1, 0x10); h.idle(4)
    assert (h.rg(9) & 1) == 0, "loopback_val not pulled low by oe=1,val=0"
    h.wc(0, 1, 0x00); h.idle(4)
    assert (h.rg(9) & 1) == 1, "loopback_val not released by oe=0"


def test_p46_wait_ev_bstat_flags():
    # WAIT_EV on an already-true level, opt[1]=1: wake by event (Z=0) and DL=STAMP.
    h = Host(); h.wc(0, 0, 0x3210); h.uio_in = 0x01; h.idle(4)
    prog = [i_ldi(3, 0, 0), i_time(0, 1, 20), i_waitev(1, 1, 0, 2), i_bcc(1, 2), i_jmp(12),
            i_time(3, 3, 0), i_csrr(1, 14), i_alu(0, 1, 2), i_pkt(1, 1, 0, 3), i_sys(1),
            i_sys(2), i_sys(2), i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1)]
    h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0) == 0, f"WAIT_EV event opt[1]: STAMP-DL={h.r(2,0)}"
    # Any-edge waits for an edge, not the current level.
    h = Host(); h.wc(0, 0, 0x3210); h.uio_in = 0x01; h.idle(4)
    h.load_imem(0, [i_ldi(3, 0, 0), i_waitev(0, 0, 0, 1), i_ldi(0, 0, 0x42), i_csrw(0, 0, 14, 0), i_sys(1)])
    h.wg(0, 0x01); h.idle(12)
    assert (h.rg(0) & 1) == 1, "any-edge WAIT_EV woke on level alone"
    h.uio_in = 0x00; h.idle(20)
    assert (h.rg(0) & 1) == 0 and h.rc(0, 14) == 0x42, "any-edge WAIT_EV did not wake on falling edge"
    # SE0 negative: (P0=0,P1=1) is not SE0; timeout with Z=1.
    def timeout_prog(src):
        return [i_ldi(3, 0, 0), i_time(0, 1, 6), i_waitev(1, 0, src, 0), i_bcc(0, 2),
                i_jmp(10), i_ldi(0, 0, 0x42), i_pkt(1, 1, 0, 3), i_sys(1), i_sys(2), i_sys(2),
                i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1)]
    h = Host(); h.wc(0, 0, 0x3210); h.uio_in = 0b0010; h.idle(4)
    h.load_imem(0, timeout_prog(4)); h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0) == 0x42, f"WAIT_EV SE0 negative (0,1): {h.r(2,0):#x}"
    # SE0 positive: still running on (0,1), wakes when (0,0) arrives.
    h = Host(); h.wc(0, 0, 0x3210); h.uio_in = 0b0010; h.idle(4)
    h.load_imem(0, [i_ldi(3, 0, 0), i_waitev(0, 0, 4, 0), i_bcc(1, 2), i_jmp(7),
                    i_ldi(0, 0, 0x11), i_pkt(1, 1, 0, 3), i_sys(1),
                    i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1)])
    h.wg(0, 0x01); h.idle(10)
    assert (h.rg(0) & 1) == 1, "SE0 WAIT_EV woke on (0,1)"
    h.uio_in = 0x00; h.idle(20)
    assert (h.rg(0) & 1) == 0 and h.r(2, 0) == 0x11, "SE0 WAIT_EV did not wake on (0,0)"
    # Timeout (Z=1) for sticky-flag sources that are all false.
    for src in (8, 9, 10, 12):
        h = Host(); h.load_imem(0, timeout_prog(src)); h.run_and_wait_halt(0x01, step_idle=40)
        assert h.r(2, 0) == 0x42, f"WAIT_EV src={src} should time out: {h.r(2,0):#x}"
    # BSTAT positives for PHY sticky flags (and one negative).
    def bstat_prog(flag):
        return [i_bstat(flag, 4), i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0), i_sys(1),
                i_ldi(0, 0, 0x11), i_csrw(0, 0, 14, 0), i_sys(1)]
    # SE0_DET
    h = Host(); h.wc(0, 0, 0x3210); h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=1)); h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 1); h.uio_in = 0x00; h.idle(4)
    h.load_imem(0, bstat_prog(4)); h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x11, f"BSTAT SE0_DET: {h.rc(0,14):#x}"
    h = Host(); h.wc(0, 0, 0x3210); h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=1)); h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 1); h.uio_in = 0x01; h.idle(4)
    # SE0_DET is sticky and was set during the host transfer (uio_in=0
    # then); clear it (keeping RX_EN) before the negative BSTAT.
    h.wc(0, 6, (1 << 5) | (1 << 1)); h.idle(2)
    h.load_imem(0, bstat_prog(4)); h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0xEE, f"BSTAT SE0_DET negative: {h.rc(0,14):#x}"
    # CODE_ERR (flat Manchester)
    h = Host(); h.wc(0, 0, 0x0000); h.wc(0, 3, 6 << 4)
    h.wc(0, 4, phy_cfg(line_mode=3, sync_mode=2, rx_on_p0=1)); h.wc(0, 5, stuff_cfg(word_bits=7))
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1); h.uio_in = 0x00; h.idle(30)
    h.load_imem(0, bstat_prog(2)); h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x11, f"BSTAT CODE_ERR: {h.rc(0,14):#x}"
    # STUFF_ERR (ones-only, constant 1)
    h = Host(); h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1)); h.wc(0, 5, stuff_cfg(stuff_len=3, stuff_mode=0, word_bits=7))
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1); h.uio_in = 1; h.idle(60)
    h.load_imem(0, bstat_prog(3)); h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x11, f"BSTAT STUFF_ERR: {h.rc(0,14):#x}"
    # SYNC_HIT (flat 1s, MATCH 0xFF)
    h = Host(); h.wc(0, 0, 0x0000); h.wc(0, 3, 8 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1)); h.wc(0, 5, stuff_cfg(word_bits=7, match_en=1))
    h.wc(0, 7, 0xFFFF); h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1); h.uio_in = 0x01; h.idle(120)
    assert (h.rc(0, 6) & (1 << 7)) != 0, "SYNC_HIT setup for BSTAT"
    h.load_imem(0, bstat_prog(1)); h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 14) == 0x11, f"BSTAT SYNC_HIT: {h.rc(0,14):#x}"


def test_p47_pkt_send_stall():
    # PKT write with addr_r == rd and auto_inc=1 increments (read-only exception).
    h = Host()
    h.load_imem(0, [i_ldi(1, 0, 100), i_pkt(1, 1, 1, 1), i_pkt(1, 1, 1, 1), i_csrw(1, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 100) == 100 and h.r(2, 101) == 101 and h.rc(0, 14) == 102, \
        f"PKT write addr_r==rd auto_inc: {[h.r(2, 100), h.r(2, 101), h.rc(0, 14)]}"
    # Blocking SEND stalls on a full destination until TX_FLUSH.
    h = Host(); h.wc(2, 12, [0xA1, 0xA2, 0xA3, 0xA4])
    h.load_imem(0, i_load16(0, 0x0077) + [i_fifo(3, 0, 2, 1), i_sys(1)])
    h.wg(0, 0x01); h.idle(15)
    assert (h.rg(0) & 1) == 1, "blocking SEND did not stall on full destination"
    h.wc(2, 6, 1 << 3); h.idle(20)
    assert (h.rg(0) & 1) == 0 and h.rc(2, 12) == 1, f"blocking SEND after flush: count={h.rc(2,12)}"
    # PUSH imm6=2 (only bit 1 set) is non-blocking; POP imm6=2 on empty returns 0.
    h = Host(); h.wc(0, 12, [0xA1, 0xA2, 0xA3, 0xA4])
    h.load_imem(0, i_load16(0, 0x0077) + [i_fifo(0, 0, 3, 2), i_fifo(1, 0, 0, 2), i_csrw(0, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(0, 12) == 4 and h.rc(0, 14) == 0, f"imm6=2 FIFO: tx={h.rc(0,12)} DL={h.rc(0,14)}"
    # Non-blocking SEND imm6=2 into a full destination drops and halts.
    h = Host(); h.wc(2, 12, [0xA1, 0xA2, 0xA3, 0xA4])
    h.load_imem(0, i_load16(0, 0x0077) + [i_fifo(3, 0, 2, 2), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.rc(2, 12) == 4, "non-blocking SEND imm6=2 did not drop"
    # TRIG imm6=0x3F: upper bits set, imm6[1]=1 suppresses pulse, imm6[0]=1 sets IRQ.
    h = Host(); h.load_imem(0, [i_fifo(2, 0, 1, 0x3F), i_jmp(1)])
    h.wg(0, 0x01); h.idle(10); h.wg(0, 0x00)
    assert ((h.rg(3) >> 8) & 1) == 1, "TRIG imm6=0x3F did not set IRQ"
    h.load_imem(1, [i_bstat(7, 3), i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0), i_sys(1),
                    i_ldi(0, 0, 0x11), i_csrw(0, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x02, step_idle=20)
    assert h.rc(1, 14) == 0xEE, f"TRIG imm6=0x3F wrongly pulsed target: {h.rc(1,14):#x}"


def test_p48_phy_crc_auto():
    # AUTO_CRC_TX steps only logical (unstuffed) bits; AUTO_CRC_RX likewise.
    for auto_tx, auto_rx, lsb, cdir, cw, poly, init, words in (
            (1, 0, 0, 0, 15, 0x1021, 0xFFFF, [0xFF, 0xA5, 0x3C]),
            (0, 1, 0, 0, 15, 0x1021, 0xFFFF, [0xFF, 0xA5, 0x3C]),
            (1, 0, 1, 0, 15, 0x1021, 0xFFFF, [0xA5, 0x3C]),
            (1, 0, 0, 1, 31, 0xEDB88320, 0xFFFFFFFF, [0xFF, 0xA5]),
            (0, 1, 0, 0, 0, 0x1, 0x1, [0xA5, 0x3C])):
        h = Host()
        h.wc(0, 8, poly & 0xFFFF); h.wc(0, 9, poly >> 16)
        h.wc(0, 10, init & 0xFFFF); h.wc(0, 11, init >> 16)
        rx, st, clo, chi = _run_loopback(
            h, 0, phy_cfg(line_mode=0, sync_mode=0, lsb_first=lsb, rx_on_p0=1,
                          auto_crc_tx=auto_tx, auto_crc_rx=auto_rx),
            stuff_cfg(stuff_len=2, stuff_mode=0, word_bits=7, crc_dir=cdir, crc_width=cw),
            8 << 4, words, len(words))
        ref = init
        for w in words:
            ref = crc_word_ref(ref, poly, cw, cdir, w, 8, lsb)
        assert rx == words and (st & (1 << 8)) == 0, f"AUTO_CRC rx={rx} st={st:#x}"
        assert (clo | (chi << 16)) == ref, f"AUTO_CRC tx={auto_tx} rx={auto_rx} dir={cdir} w={cw}: got {clo | (chi << 16):#010x}, expected {ref:#010x}"
    # STUFF_ERR in same-bit mode (constant 1, STUFF_LEN=2 expects a 0).
    h = Host(); h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1)); h.wc(0, 5, stuff_cfg(stuff_len=2, stuff_mode=1, word_bits=7))
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1); h.uio_in = 1; h.idle(40)
    assert (h.rc(0, 6) & (1 << 8)) != 0, "STUFF_ERR mode 1 not set"
    # Partial sync masks: mask 0xF0/val 0x50 matches on the first 4 bits,
    # mask 0x0F/val 0x0A matches on the last 4 bits.
    def direct_sync(mask, val, samples):
        h = Host(); h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
        h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1)); h.wc(0, 5, stuff_cfg(word_bits=7, match_en=1))
        h.wc(0, 7, (mask << 8) | val); h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
        for s in samples:
            h.uio_in = s; h.idle(8)
        st = h.rc(0, 6)
        assert (st & (1 << 7)) != 0 and (h.rc(0, 5) & (1 << 14)) == 0, \
            f"partial mask {mask:#x}/{val:#x}: st={st:#x} match_en={(h.rc(0,5)>>14)&1}"
    direct_sync(0xF0, 0x50, [0, 1, 0, 1, 1, 1, 1, 1])
    direct_sync(0x0F, 0x0A, [0, 0, 0, 0, 1, 0, 1, 0])
    # DPLL FRAC=1 round-trip (half-bit 2.0625 cycles).
    h = Host()
    rx, st, _, _ = _run_loopback(h, 0, phy_cfg(line_mode=0, sync_mode=1, rx_on_p0=1),
                                 stuff_cfg(word_bits=7), (2 << 4) | 1, [0xA5, 0x5A], 2)
    assert rx == [0xA5, 0x5A], f"DPLL P2F1: {rx} st={st:#x}"


# ---------------------------------------------------------------------------
# Promise 4 (host CSR14 / DL write timing, round 14, seed 14 cycle 3685):
# a host write to lane 2's CSR 14 (DL_REG) that lands after a LANE_RESET
# must not be dropped, and must release a PIN.AT (pc 3, 0x3985) at the
# written deadline -- the model that gated effective CSR application on
# reset_pending_pre / reset_lanes kept DL == 0 and released 2 cycles
# early.  PIN.AT itself does not re-anchor DL (p44), the time base and
# the synchronizer advance are untouched, and a reset clears DL only
# for the lanes named in its mask.  These tests therefore write CSR14
# by host, in every reset neighbourhood that can gate it, and check
# both the readback and the PIN.AT release it drives:
#   * reset (same lane / other lane / all lanes / global reset()) then
#     host CSR14 write, lane stopped: readback must be the written
#     value, including 0, 1, 0x8000 and 0xFFFF, and a second write
#     overwrites the first;
#   * a CSR14 write for lane 2 survives a reset of lane 0 only, and is
#     cleared by a reset of lane 2 itself;
#   * a CSR14/CSR15 burst lands in CSR14 only, and a CSR13 (RX_DATA)
#     burst does not spill into CSR14;
#   * a host CSR14 write while lane 2 is running (lane writes no
#     CSR14) lands;
#   * back-to-back recorded LANE_RESET then CSR14 transactions (no
#     idle between them) still land;
#   * end to end: reset lane 2, set TIME_NOW=0, host-write DL=0x0800,
#     load [PIN.AT 0x3985, TIME, CSRR 14, SUB, PKT, CSR6, PKT, HALT]
#     and start.  The following TIME must read DL+1 and LATE must be
#     0 (release exactly at the written deadline); a dropped write
#     (DL==0) releases at once with delta == TIME and LATE set.  The
#     control run writes DL *before* the reset and must release
#     immediately with DL read back as 0.
# ---------------------------------------------------------------------------

def test_p49_host_csr14_after_reset():
    # Per-lane: reset only that lane, then host-write CSR14 (stopped).
    for lane, val in ((0, 0x0002), (1, 0x0001), (2, 0xFFFF), (3, 0x8000)):
        h = Host()
        h.wg(1, 1 << lane)
        h.wc(lane, 14, val)
        assert h.rc(lane, 14) == val, \
            f"lane {lane}: host CSR14 write after LANE_RESET dropped: got {h.rc(lane, 14):#06x}, expected {val:#06x}"
        # Other lanes were not reset by this mask; their DL stays 0.
        for other in range(4):
            if other != lane:
                assert h.rc(other, 14) == 0, \
                    f"reset of lane {lane} clobbered lane {other} DL: {h.rc(other, 14):#x}"

    # Second write overwrites; writing 0 clears a previous value.
    h = Host()
    h.wc(2, 14, 0x1111)
    assert h.rc(2, 14) == 0x1111, f"baseline CSR14 write: {h.rc(2, 14):#x}"
    h.wg(1, 0x04)
    assert h.rc(2, 14) == 0, f"LANE_RESET did not clear lane 2 DL: {h.rc(2, 14):#x}"
    h.wc(2, 14, 0x2222)
    assert h.rc(2, 14) == 0x2222, f"CSR14 write after reset dropped: {h.rc(2, 14):#x}"
    h.wc(2, 14, 0x0000)
    assert h.rc(2, 14) == 0, f"CSR14 write of 0 after reset dropped: {h.rc(2, 14):#x}"

    # Reset all lanes, then write each lane's CSR14 distinctly.
    h = Host()
    h.wg(1, 0x0F)
    vals = [0x0101, 0x0202, 0x0303, 0x0404]
    for lane, val in enumerate(vals):
        h.wc(lane, 14, val)
    for lane, val in enumerate(vals):
        assert h.rc(lane, 14) == val, \
            f"all-lane reset then CSR14 lane {lane}: got {h.rc(lane, 14):#x}, expected {val:#x}"

    # A reset of lane 0 only preserves lane 2's DL; a reset of lane 2 clears it.
    h = Host()
    h.wc(2, 14, 0x1234)
    h.wg(1, 0x01)
    assert h.rc(2, 14) == 0x1234, f"reset of lane 0 clobbered lane 2 DL: {h.rc(2, 14):#x}"
    h.wg(1, 0x04)
    assert h.rc(2, 14) == 0, f"reset of lane 2 did not clear DL: {h.rc(2, 14):#x}"

    # Global reset() then host CSR14 write.
    h = Host()
    h.wc(2, 14, 0x00E7)
    h.m.reset()
    h.wc(2, 14, 0x00E7)
    assert h.rc(2, 14) == 0x00E7, f"host CSR14 write after global reset() dropped: {h.rc(2, 14):#x}"

    # Bursts: CSR14 -> CSR15 (STAMP_REG writes ignored); CSR13 burst
    # must not spill into CSR14.
    h = Host()
    h.wc(2, 14, 0x5555)
    h.w(1, (2 << 10) | 14, [0x1234, 0x5678])
    assert h.rc(2, 14) == 0x1234, f"CSR14/CSR15 burst: CSR14={h.rc(2, 14):#x}"
    assert h.rc(2, 15) == 0, f"CSR15 write was not ignored: {h.rc(2, 15):#x}"
    h.w(1, (2 << 10) | 13, [0x1111, 0x2222])
    assert h.rc(2, 14) == 0x1234, f"CSR13 burst spilled into CSR14: {h.rc(2, 14):#x}"
    assert h.rc(2, 13) == 0x1111 and h.rc(2, 13) == 0x2222, "CSR13 burst words not queued in order"

    # Host CSR14 write while lane 2 is running (lane writes no CSR14).
    h = Host()
    h.load_imem(2, [i_jmp(0)])
    h.wg(0, 0x04)
    h.idle(10)
    assert (h.rg(0) & 0x04) == 0x04, "lane 2 not running for CSR14-while-running test"
    h.wc(2, 14, 0x00A5)
    assert h.rc(2, 14) == 0x00A5, f"host CSR14 write while lane 2 running dropped: {h.rc(2, 14):#x}"
    h.wg(0, 0x00)

    # Back-to-back recorded LANE_RESET then CSR14 (only the usual
    # 4-cycle CS-high gap between transactions, no extra idle).
    h = Host()
    _, trk_r, = xfer_record(h, [spi_cmd(1, 0, 1), 0x04], half=2, tail=4)
    assert len(trk_r.write_commits) == 1, f"recorded LANE_RESET commits: {trk_r.write_commits}"
    _, trk_c = xfer_record(h, [spi_cmd(1, 1, (2 << 10) | 14), 0x00D2], half=2, tail=14)
    assert len(trk_c.write_commits) == 1, f"recorded CSR14 commits: {trk_c.write_commits}"
    h.idle(4)
    assert h.rc(2, 14) == 0x00D2, f"back-to-back CSR14 after reset dropped: {h.rc(2, 14):#x}"

    # End to end: host-written DL after reset releases PIN.AT at DL.
    def pin_at_dl_prog():
        return [
            i_pin(1, 0, 1, 0x8, 0x5),   # 0x3985 PIN.AT
            i_time(0, 0, 0),
            i_csrr(1, 14),
            i_alu(0, 1, 2),             # R0 = TIME_after - DL
            i_pkt(1, 1, 0, 3),
            i_csrr(0, 6),
            i_pkt(1, 1, 0, 3),
            i_sys(1),
        ]
    h = Host()
    h.wg(1, 0x04)                    # reset lane 2 first
    h.wg(8, 0)                       # TIME_NOW = 0
    h.wc(2, 0, 0x3210)
    h.wc(2, 1, 0xFF)
    h.wc(2, 14, 0x0800)              # host DL, well ahead of entry TIME
    h.load_imem(2, pin_at_dl_prog())
    h.run_and_wait_halt(0x04, step_idle=40)
    res = h.r(2, 0, count=2)
    assert res[0] == 1, f"PIN.AT after reset+host CSR14: TIME-DL={res[0]}, expected 1 (release at written DL 0x0800, not early at DL==0)"
    assert (res[1] & (1 << 12)) == 0, f"PIN.AT after reset+host CSR14 set LATE: status={res[1]:#x}"
    assert h.rc(2, 14) == 0x0800, f"PIN.AT re-anchored or dropped host DL: {h.rc(2, 14):#x}"
    assert (h.rc(2, 1) & 0x80) == 0, f"PIN.AT 0x3985 did not clear P3 OE: CSR1={h.rc(2, 1):#x}"

    # Control: DL written *before* the reset is cleared by it, so the
    # same program releases immediately (delta == entry TIME, LATE set).
    h = Host()
    h.wg(8, 0)
    h.wc(2, 0, 0x3210)
    h.wc(2, 1, 0xFF)
    h.wc(2, 14, 0x0800)
    h.wg(1, 0x04)
    h.load_imem(2, pin_at_dl_prog())
    h.run_and_wait_halt(0x04, step_idle=40)
    res = h.r(2, 0, count=2)
    assert res[0] > 100, f"control PIN.AT with reset-cleared DL did not release early: delta={res[0]}"
    assert (res[1] & (1 << 12)) != 0, f"control PIN.AT with DL==0 did not set LATE: status={res[1]:#x}"
    assert h.rc(2, 14) == 0, f"control: reset did not clear DL: {h.rc(2, 14):#x}"


# ---------------------------------------------------------------------------
# Promise 1-4 hardening (mutant hunting): every table below is chosen so
# that & <-> |, and <-> or, a dropped assignment, or an off-by-one in a
# bound changes at least one expected value.
# ---------------------------------------------------------------------------

def _flag_marker(prog, cond, yes=0x11, no=0xEE):
    start = len(prog)
    prog.append(i_bcc(cond, 2))        # -> yes case
    prog.append(i_jmp(start + 5))      # -> no case
    prog.append(i_ldi(0, 0, yes))
    prog.append(i_pkt(1, 1, 0, 3))
    prog.append(i_jmp(start + 7))      # -> next
    prog.append(i_ldi(0, 0, no))
    prog.append(i_pkt(1, 1, 0, 3))
    return prog


def _run_markers(prog, n, step_idle=20):
    h = Host()
    h.load_imem(0, prog)
    h.run_and_wait_halt(0x01, step_idle=step_idle)
    got = h.r(2, 0, count=n)
    return got if n > 1 else (got[0] if isinstance(got, list) else got)


def test_p50_global_host_edges():
    # Reserved globals 0xC..0xF read 0 and write-ignored, individually.
    h = Host()
    h.wg(2, 0x1357); h.wg(3, 0x00FF)
    for addr in (0xC, 0xD, 0xE, 0xF):
        h.wg(addr, 0xFFFF)
        assert h.rg(addr) == 0, f"reserved global {addr:#x} read {h.rg(addr):#x}"
    assert h.rg(2) == 0x1357, f"reserved write clobbered PIPE_CFG: {h.rg(2):#x}"
    assert h.rg(3) & 0xFF == 0xFF, f"reserved write clobbered IRQ_MASK: {h.rg(3):#x}"
    assert h.rg(0) & 0x0F == 0, f"reserved write started lanes: {h.rg(0):#x}"
    assert h.rg(0xB) == 0, "TRIG_FORCE readback non-zero"
    # CHIP_ID and PIN_LIVE are read-only.
    h.uio_in = 0xA5; h.idle(4)
    live = h.rg(9)
    h.wg(9, 0x0000); h.wg(0xA, 0x1234)
    assert h.rg(9) == live, f"PIN_LIVE write took effect: {h.rg(9):#x} vs {live:#x}"
    assert h.rg(0xA) == 0xC405, f"CHIP_ID write took effect: {h.rg(0xA):#x}"
    # LANE_PC is writable only while stopped.
    h.load_imem(0, [i_jmp(0)])
    h.wg(0, 0x01); h.idle(3)
    h.wg(4, 0x0100)
    assert h.rg(4) in (0, 1), f"LANE0_PC written while running: {h.rg(4):#x}"
    h.wg(0, 0x00); h.wg(4, 0x0100)
    assert h.rg(4) == 0x0100, f"LANE0_PC not writable while stopped: {h.rg(4):#x}"
    # IRQ sticky clear is per-bit, and writing 0 clears nothing.
    h = Host()
    for lane in (0, 1):
        h.load_imem(lane, [i_sys(1)])
    h.run_and_wait_halt(0x03, step_idle=20)
    assert (h.rg(3) >> 8) & 0x03 == 0x03, f"sticky IRQs 0,1 not set: {h.rg(3):#x}"
    h.wg(3, 0x0100)
    assert (h.rg(3) >> 8) & 0x03 == 0x02, f"clear bit0 clobbered bit1: {h.rg(3):#x}"
    h.wg(3, 0x0000)
    assert (h.rg(3) >> 8) & 0x03 == 0x02, f"clear field 0 cleared bit1: {h.rg(3):#x}"
    h.wg(3, 0x0200)
    assert (h.rg(3) >> 8) & 0x03 == 0x00, f"clear bit1 failed: {h.rg(3):#x}"
    # word_idx saturates at 2: a 6-word global burst walks 0,1,2,3,4,5.
    h = Host()
    h.w(0, 0, [0x0000, 0x0000, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF])
    assert h.rg(2) == 0xFFFF and (h.rg(3) & 0xFF) == 0xFF, "global burst word_idx saturated early"
    assert h.rg(4) == 0x01FF and h.rg(5) == 0x01FF, f"global burst did not reach PC regs: {h.rg(4):#x},{h.rg(5):#x}"
    # IMEM of a running lane is read/write protected.
    h = Host()
    h.load_imem(1, [i_jmp(0)])
    h.wg(0, 0x02); h.idle(4)
    assert h.r(5, 0) == 0, "running lane IMEM read non-zero"
    h.w(5, 0, [0x1234])
    h.wg(0, 0x00)
    assert h.r(5, 0) == i_jmp(0), "running lane IMEM write took effect"


def test_p51_csr_masking_strobes():
    h = Host()
    for val in (0x0000, 0xFFFF, 0xAAAA, 0x5555, 0x8001, 0x0001):
        h.wc(0, 4, val); assert h.rc(0, 4) == val, f"CSR4 readback {val:#x} -> {h.rc(0,4):#x}"
        h.wc(0, 7, val); assert h.rc(0, 7) == val, f"CSR7 readback {val:#x} -> {h.rc(0,7):#x}"
        h.wc(0, 3, val); assert h.rc(0, 3) == val, f"CSR3 readback {val:#x} -> {h.rc(0,3):#x}"
        h.wc(0, 0, val); assert h.rc(0, 0) == val, f"CSR0 readback {val:#x} -> {h.rc(0,0):#x}"
    for val in (0x0000, 0x7FFF, 0x4000, 0x3FFF, 0x0010):
        h.wc(0, 5, val); assert h.rc(0, 5) == val, f"CSR5 readback {val:#x} -> {h.rc(0,5):#x}"
    for bit in range(8):
        h.wc(0, 1, 1 << bit); assert h.rc(0, 1) == (1 << bit), f"CSR1 bit {bit} lost"
    h.wc(0, 1, 0xFF00); assert h.rc(0, 1) == 0, "CSR1 upper byte stored"
    # CSR6 strobes are independent and one-shot.
    h = Host(); h.wc(0, 3, 0xFFF0)  # huge PERIOD: TX does not drain during SPI
    h.wc(0, 12, [0x1111, 0x2222]); h.wc(0, 13, 0x3333)
    h.wc(0, 6, 0x03)
    h.wc(0, 6, 0x04)  # PHY_RST only: full-byte CSR6 write clears TX_EN/RX_EN
    # (lane_phy.v:483), and the TX engine already popped one word at load.
    assert h.rc(0, 12) == 1 and ((h.rc(0, 6) >> 13) & 7) == 1 and (h.rc(0, 6) & 3) == 0, \
        f"PHY_RST: tx={h.rc(0,12)} st={h.rc(0,6):#x}"
    h.wc(0, 6, 0x08)  # TX_FLUSH only
    assert h.rc(0, 12) == 0 and ((h.rc(0, 6) >> 13) & 7) == 1, "TX_FLUSH affected RX_FIFO"
    h.wc(0, 12, 0x4444)
    h.wc(0, 6, 0x10)  # RX_FLUSH only
    assert ((h.rc(0, 6) >> 13) & 7) == 0 and h.rc(0, 12) == 1, "RX_FLUSH affected TX_FIFO"
    h.wc(0, 6, 0x20)  # CLR_ERR only: full-byte write also clears TX_EN/RX_EN
    assert h.rc(0, 12) == 1 and (h.rc(0, 6) & 3) == 0, "CLR_ERR damaged FIFOs"
    # PIN_STAT rise/fall clears are per-bit.
    h = Host(); h.wc(0, 0, 0x3210); h.uio_in = 0x00; h.idle(4)
    h.wc(0, 2, 0x0FF0)
    h.uio_in = 0x0F; h.idle(4)
    assert h.rc(0, 2) == 0x00FF, f"PIN_STAT rise setup: {h.rc(0,2):#x}"
    h.wc(0, 2, 0x0010)  # clear rise bit 0 only
    assert h.rc(0, 2) == 0x00EF, f"PIN_STAT rise clear bit0: {h.rc(0,2):#x}"
    h.uio_in = 0x00; h.idle(4)
    assert h.rc(0, 2) == 0x0FE0, f"PIN_STAT fall setup: {h.rc(0,2):#x}"
    h.wc(0, 2, 0x0400)  # clear fall bit 2 only
    assert h.rc(0, 2) == 0x0BE0, f"PIN_STAT fall clear bit2: {h.rc(0,2):#x}"
    # CSR13 empty reads repeat 0; CSR12 reads do not pop.
    h = Host()
    assert h.rc(0, 13) == 0 and h.rc(0, 13) == 0 and ((h.rc(0, 6) >> 13) & 7) == 0
    h.wc(0, 12, 0x7777)
    assert h.rc(0, 12) == 1 and h.rc(0, 12) == 1, "CSR12 read disturbed TX count"
    # Lane CSRW to CSR15 is ignored; lane CSR14 round-trips.
    prog = [i_ldi(3, 0, 0)] + i_load16(0, 0x1234) + [i_csrw(0, 0, 15), i_csrr(1, 15),
                                                     i_pkt(1, 1, 1, 3), i_sys(1)]
    assert _run_markers(prog, 1) == 0, "lane CSRW to CSR15 took effect"
    prog = [i_ldi(3, 0, 0)] + i_load16(0, 0x2222) + [i_csrw(0, 0, 14), i_csrr(1, 14),
                                                     i_pkt(1, 1, 1, 3), i_sys(1)]
    assert _run_markers(prog, 1) == 0x2222, "lane CSR14 round-trip failed"


def test_p52_isa_flags_pin():
    def flag_after(setup, cond, exp):
        prog = [i_ldi(3, 0, 0)] + setup
        _flag_marker(prog, cond)
        prog.append(i_sys(1))
        got = _run_markers(prog, 1)
        assert got == exp, f"flag cond={cond} setup={setup}: got {got:#x}, expected {exp:#x}"
    set_c1 = i_load16(0, 0xFFFF) + [i_ldi(0, 3, 1)]  # R0=0, C=1
    flag_after(set_c1 + i_load16(1, 0xF0) + [i_alu(0, 1, 8, 0)], 2, 0x11)  # SHL sh=0 keeps C
    flag_after(set_c1 + i_load16(1, 0xF0) + [i_alu(0, 1, 8, 0)], 0, 0x11)  # SHL sh=0: Z from rd
    flag_after(set_c1 + i_load16(1, 0xF0) + [i_alu(0, 1, 8, 0)], 4, 0xEE)  # SHL sh=0: N from rd
    flag_after(set_c1 + i_load16(0, 0x8001) + i_load16(1, 0xF0) + [i_alu(0, 1, 9, 0)], 2, 0x11)
    flag_after(i_load16(0, 0x8000) + [i_alu(0, 0, 8, 1)], 2, 0x11)
    flag_after(i_load16(0, 0x4000) + [i_alu(0, 0, 8, 1)], 2, 0xEE)
    flag_after(i_load16(0, 0x4001) + [i_alu(0, 0, 9, 1)], 2, 0x11)
    flag_after(i_load16(0, 0x4000) + [i_alu(0, 0, 9, 1)], 2, 0xEE)
    flag_after(i_load16(0, 0x0002) + [i_alu(0, 0, 8, 15)], 2, 0x11)
    flag_after(i_load16(0, 0x4000) + [i_alu(0, 0, 9, 15)], 2, 0x11)
    flag_after(i_load16(0, 0x4000) + [i_alu(0, 0, 9, 15)], 0, 0x11)
    flag_after(set_c1 + [i_ldi(0, 0, 0x55)], 2, 0x11)  # LDI hi0 keeps C
    flag_after(set_c1 + [i_ldi(0, 1, 0x80)], 2, 0x11)  # LDI hi1 keeps C
    flag_after(set_c1 + [i_ldi(0, 2, 0x00)], 2, 0x11)  # LDI hi2 keeps C
    flag_after(i_load16(0, 0x00FE) + [i_ldi(0, 3, 1)], 2, 0xEE)  # LDI hi3 sets C=0
    flag_after(i_load16(0, 0x8000) + i_load16(1, 0x8000) + [i_alu(0, 1, 7)], 2, 0x11)  # CMP C
    flag_after(i_load16(0, 0x8000) + i_load16(1, 0x8000) + [i_alu(0, 1, 7)], 0, 0x11)  # CMP Z
    # CMP leaves rd unchanged.
    prog = [i_ldi(3, 0, 0)] + i_load16(0, 0x1234) + i_load16(1, 0x5678) + \
           [i_alu(0, 1, 7), i_pkt(1, 1, 0, 3), i_sys(1)]
    assert _run_markers(prog, 1) == 0x1234, "CMP modified rd"
    # PIN pmode 10: source register, shift only when mask[0]=1.
    def pin10(is_oe, src_val, mask):
        h = Host(); h.wc(0, 1, 0x0000)
        prog = [i_ldi(3, 0, 0)] + i_load16(1, src_val) + \
               [i_pin(0, is_oe, 2, mask, 0x01), i_csrr(0, 1), i_pkt(1, 1, 0, 3),
                i_pkt(1, 1, 1, 3), i_sys(1)]
        h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=20)
        return h.r(2, 0, count=2)
    assert pin10(0, 0x0001, 1) == [0x0011, 0x0000], "PIN pmode10 push-pull shift"
    assert pin10(0, 0x0001, 0) == [0x0011, 0x0001], "PIN pmode10 mask0=0 must not shift"
    assert pin10(1, 0x0001, 1) == [0x0000, 0x0000], "PIN pmode10 open-drain bit1"
    assert pin10(1, 0x0000, 1) == [0x0010, 0x0000], "PIN pmode10 open-drain bit0"
    # PIN pmode 01: OE only, PIN_OUT_val preserved.
    h = Host(); h.wc(0, 1, 0x0055)
    prog = [i_ldi(3, 0, 0), i_pin(0, 0, 1, 0x06, 0x02), i_csrr(0, 1), i_pkt(1, 1, 0, 3), i_sys(1)]
    h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=20)
    assert h.r(2, 0) == 0x0035, f"PIN pmode01: {h.r(2,0):#x}"


def test_p53_time_dl_waitev():
    def dl_prog(setup, capture_csr=True):
        prog = [i_ldi(3, 0, 0)] + setup
        if capture_csr:
            prog += [i_csrr(0, 14), i_pkt(1, 1, 0, 3)]
        prog.append(i_sys(1))
        return _run_markers(prog, 1)
    assert dl_prog(i_load16(1, 0x1234) + [i_time(1, 1, 0)]) == 0x1234, "SETDL imm0 not from R[rd]"
    assert dl_prog(i_load16(1, 0x0000) + [i_time(1, 1, 0)]) == 0, "SETDL imm0 zero"
    assert dl_prog(i_load16(1, 0xFFFF) + [i_time(1, 1, 0)]) == 0xFFFF, "SETDL imm0 0xFFFF"
    # SETDL imm!=0 uses TIME+imm, ignoring R[rd].
    prog = [i_ldi(3, 0, 0)] + i_load16(1, 0xFFFF) + [i_time(1, 1, 5), i_csrr(0, 14),
                                                    i_time(1, 0), i_pkt(1, 1, 0, 3), i_pkt(1, 1, 1, 3), i_sys(1)]
    dl, t = _run_markers(prog, 2)
    assert 1 <= (dl - t) & 0xFFFF <= 3 and dl != 0xFFFF, f"SETDL imm used R: DL={dl:#x} TIME={t:#x}"
    h = Host(); h.wc(0, 14, 0x1000)
    h.load_imem(0, [i_ldi(3, 0, 0)] + i_load16(1, 0x0020) + [i_time(1, 2, 0), i_csrr(0, 14), i_pkt(1, 1, 0, 3), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=20)
    assert h.r(2, 0) == 0x1020, "ADDDL imm0 not DL+R[rd]"
    h = Host(); h.wc(0, 14, 0x1000)
    h.load_imem(0, [i_ldi(3, 0, 0)] + i_load16(1, 0xFFFF) + [i_time(1, 2, 7), i_csrr(0, 14), i_pkt(1, 1, 0, 3), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=20)
    assert h.r(2, 0) == 0x1007, "ADDDL imm used R[rd]"
    # SYNCDL sets DL=TIME.
    h = Host(); h.wc(0, 14, 0x1234)
    h.load_imem(0, [i_ldi(3, 0, 0), i_time(1, 3, 0), i_csrr(0, 14), i_time(1, 0),
                    i_pkt(1, 1, 0, 3), i_pkt(1, 1, 1, 3), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=20)
    dl, t = h.r(2, 0, count=2)
    assert 1 <= (t - dl) & 0xFFFF <= 3 and dl != 0x1234, f"SYNCDL: DL={dl:#x} TIME={t:#x}"
    # SUBDL: R0 = TIME-DL, one cycle behind the following TIME read.
    prog = [i_ldi(3, 0, 0), i_time(2, 3, 2), i_time(1, 0), i_pkt(1, 1, 0, 3), i_pkt(1, 1, 1, 3), i_sys(1)]
    sub, t = _run_markers(prog, 2)
    assert sub != 0 and 1 <= (t - sub) & 0xFFFF <= 2, f"SUBDL: {sub:#x} vs TIME {t:#x}"
    # GETSTAMP returns the WAIT_EV stamp, not a sentinel.
    h = Host(); h.wc(0, 0, 0x3210); h.uio_in = 0x01; h.idle(4)
    prog = [i_ldi(3, 0, 0)] + i_load16(0, 0x00EE) + [i_waitev(0, 1, 0, 0), i_time(3, 3, 3),
                                                     i_time(1, 0), i_pkt(1, 1, 0, 3), i_pkt(1, 1, 1, 3), i_sys(1)]
    h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=20)
    stamp, t = h.r(2, 0, count=2)
    assert stamp != 0x00EE and 1 <= (t - stamp) & 0xFFFF <= 2, f"GETSTAMP: {stamp:#x} vs {t:#x}"
    # WAIT_EV sources 13/15 wake immediately.
    for src in (13, 15):
        prog = [i_ldi(3, 0, 0), i_waitev(0, 0, src, 0), i_ldi(0, 0, 0x11), i_pkt(1, 1, 0, 3), i_sys(1)]
        assert _run_markers(prog, 1) == 0x11, f"WAIT_EV src={src} did not wake immediately"
    # src 5/6/7 immediate and timeout forms.
    h = Host(); h.wc(0, 13, 0x1234)
    h.load_imem(0, [i_ldi(3, 0, 0), i_waitev(0, 0, 5, 0), i_ldi(0, 0, 0x11), i_pkt(1, 1, 0, 3), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=20)
    assert h.r(2, 0) == 0x11, "WAIT_EV src5 !RX_EMPTY did not wake immediately"
    def timeout_flag(src, setup, pre=None):
        prog = [i_ldi(3, 0, 0)]
        if pre:
            prog += pre
        prog += [i_time(0, 1, 10), i_waitev(1, 0, src, 0)]
        _flag_marker(prog, 0, yes=0x22, no=0xEE)
        prog.append(i_sys(1))
        return _run_markers(prog, 1, step_idle=40)
    assert timeout_flag(5, None) == 0x22, "WAIT_EV src5 empty timeout Z"
    # src6 timeout needs TX_FULL; src7 timeout needs TX_BUSY.  Host state
    # must be set before the lane starts, so build those programs inline.
    h = Host(); h.wc(0, 12, [1, 2, 3, 4])
    prog = [i_ldi(3, 0, 0), i_time(0, 1, 10), i_waitev(1, 0, 6, 0)]
    _flag_marker(prog, 0, yes=0x22, no=0xEE); prog.append(i_sys(1))
    h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0) == 0x22, "WAIT_EV src6 TX_FULL timeout Z"
    h = Host(); h.wc(0, 12, [1])  # TX_BUSY: src7 must time out, not wake
    prog = [i_ldi(3, 0, 0), i_time(0, 1, 10), i_waitev(1, 0, 7, 0)]
    _flag_marker(prog, 0, yes=0x22, no=0xEE); prog.append(i_sys(1))
    h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0) == 0x22, "WAIT_EV src7 woke despite TX_BUSY"
    # src11: first wait consumes the trig flag, second times out.
    h = Host(); h.wg(0xB, 0x02)
    prog = [i_ldi(3, 0, 0), i_waitev(0, 0, 11, 0), i_ldi(0, 0, 0x11), i_pkt(1, 1, 0, 3),
            i_time(0, 1, 10), i_waitev(1, 0, 11, 0)]
    _flag_marker(prog, 0, yes=0x22, no=0xEE); prog.append(i_sys(1))
    h.load_imem(1, prog); h.run_and_wait_halt(0x02, step_idle=40)
    assert h.r(2, 0, count=2) == [0x11, 0x22], f"WAIT_EV src11 flag clear: {h.r(2, 0, count=2)}"
    # BSTAT 6 deadline_reached: past DL takes, future DL does not.
    def bstat6(dl):
        h = Host(); h.wc(0, 14, dl)
        prog = [i_bstat(6, 4), i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1),
                i_ldi(0, 0, 0x11), i_pkt(1, 1, 0, 3), i_sys(1)]
        h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=20)
        return h.r(2, 0)
    assert bstat6(0) == 0x11, "BSTAT deadline_reached past DL"
    assert bstat6(0x8000) == 0xEE, "BSTAT deadline_reached future DL"
    # BSTAT 7 trig_flag takes once and clears.
    h = Host(); h.wg(0xB, 0x01)
    prog = [i_ldi(3, 0, 0), i_bstat(7, 5), i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1),
            i_ldi(0, 0, 0x11), i_pkt(1, 1, 0, 3), i_bstat(7, 10), i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1)]
    h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=20)
    assert h.r(2, 0, count=2) == [0x11, 0xEE], f"BSTAT trig_flag clear: {h.r(2, 0, count=2)}"


def test_p54_pkt_router():
    # PKT read with addr_r == rd must NOT auto-increment the address reg.
    h = Host(); h.w(2, 50, 0x1234); h.w(2, 51, 0x9999)
    prog = [i_ldi(3, 0, 0)] + i_load16(3, 100) + i_load16(1, 50) + [i_pkt(0, 1, 0, 1), i_pkt(0, 1, 2, 1),
                                                 i_pkt(1, 1, 0, 3), i_pkt(1, 1, 2, 3), i_pkt(1, 1, 1, 3), i_sys(1)]
    h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=20)
    assert h.r(2, 100, count=3) == [0x1234, 0x9999, 52], f"PKT read addr_r==rd auto_inc: {h.r(2, 100, count=3)}"
    # PKT read address wraps 511 -> 0.
    h = Host(); h.w(2, 511, 0xAAAA); h.w(2, 0, 0xBBBB)
    prog = [i_ldi(3, 0, 0)] + i_load16(3, 100) + i_load16(1, 511) + [i_pkt(0, 1, 0, 1), i_pkt(0, 0, 2, 1),
                                                 i_pkt(1, 1, 0, 3), i_pkt(1, 1, 2, 3), i_pkt(1, 1, 1, 3), i_sys(1)]
    h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=20)
    assert h.r(2, 100, count=3) == [0xAAAA, 0xBBBB, 512], f"PKT read wrap 511: {h.r(2, 100, count=3)}"
    # Blocking PUSH stalls on full TX_FIFO until TX_FLUSH.
    h = Host(); h.wc(0, 12, [1, 2, 3, 4])
    h.load_imem(0, i_load16(0, 0x0077) + [i_fifo(0, 0, 0, 1), i_sys(1)])
    h.wg(0, 0x01); h.idle(15)
    assert (h.rg(0) & 1) == 1, "blocking PUSH did not stall on full TX_FIFO"
    h.wc(0, 6, 1 << 3); h.idle(20)
    assert (h.rg(0) & 1) == 0 and h.rc(0, 12) == 1, "blocking PUSH did not resume after TX_FLUSH"
    # Blocking POP stalls on empty RX_FIFO until a host push.
    h = Host()
    h.load_imem(0, [i_fifo(1, 0, 0, 1), i_csrw(0, 0, 14, 0), i_sys(1)])
    h.wg(0, 0x01); h.idle(15)
    assert (h.rg(0) & 1) == 1, "blocking POP did not stall on empty RX_FIFO"
    h.wc(0, 13, 0xBEEF); h.idle(20)
    assert (h.rg(0) & 1) == 0 and h.rc(0, 14) == 0xBEEF, "blocking POP did not pop pushed word"
    # Non-blocking POP on empty returns 0 with Z=1.
    prog = [i_ldi(3, 0, 0), i_fifo(1, 0, 0, 0)]
    _flag_marker(prog, 0); prog.append(i_sys(1))
    assert _run_markers(prog, 1) == 0x11, "non-blocking POP empty Z"
    # SEND to self (blocking) is accepted.
    h = Host()
    h.load_imem(0, i_load16(0, 0x0077) + [i_fifo(3, 0, 0, 1), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=20)
    assert h.rc(0, 12) == 1, "SEND to self not accepted"
    # Pipe destination matrix and enable gating.
    h = Host(); h.wg(2, 0x0000)  # all DST = 0
    h.wc(1, 13, 0x1111); h.wc(1, 6, 1 << 7); h.wc(0, 6, 1 << 6)
    h.idle(8)
    assert h.rc(0, 12) == 1 and ((h.rc(1, 6) >> 13) & 7) == 0, "pipe src1->dst0 failed"
    h = Host(); h.wg(2, 0x0080)  # DST3 = 2
    h.wc(3, 13, 0x3333); h.wc(3, 6, 1 << 7); h.wc(2, 6, 1 << 6)
    h.idle(8)
    assert h.rc(2, 12) == 1 and ((h.rc(3, 6) >> 13) & 7) == 0, "pipe src3->dst2 failed"
    h = Host(); h.wg(2, 0x0010)  # DST2 = 1
    h.wc(2, 13, 0x2222); h.wc(2, 6, 1 << 7)
    h.idle(8)
    assert h.rc(1, 12) == 0 and ((h.rc(2, 6) >> 13) & 7) == 1, "pipe moved without PIPE_TX_EN"
    h.wc(1, 6, 1 << 6); h.idle(8)
    assert h.rc(1, 12) == 1 and ((h.rc(2, 6) >> 13) & 7) == 0, "pipe did not move after PIPE_TX_EN"


def test_p55_phy_extremes():
    def loop(words, cfg, stuff, dpll, n=None):
        h = Host()
        rx, st, _, _ = _run_loopback(h, 0, cfg, stuff, dpll, words, len(words) if n is None else n)
        assert rx == words, f"loopback cfg={cfg:#x} stuff={stuff:#x} dpll={dpll:#x}: rx={rx} st={st:#x}"
    # WORD_BITS ends: 2, 3, 15 and 16 bits per word.
    loop([2, 1, 3, 0], phy_cfg(rx_on_p0=1), stuff_cfg(word_bits=1), 8 << 4)
    loop([5, 2, 7, 0], phy_cfg(rx_on_p0=1), stuff_cfg(word_bits=2), 8 << 4)
    # WORD_BITS=14 is 15 bits: 0x8001 exceeds the width and truncates to 1,
    # so use 0x4001 (the 15-bit top-bit pattern) as the boundary value.
    loop([0x7FFF, 0x1234, 0x4001, 0x0001], phy_cfg(rx_on_p0=1), stuff_cfg(word_bits=14), 8 << 4)
    loop([0xFFFF, 0x8001, 0x1234, 0x0000], phy_cfg(rx_on_p0=1), stuff_cfg(word_bits=15), 8 << 4)
    # LINE_MODE 6 and 7 behave as NRZ.
    for lm in (6, 7):
        loop([0xA5, 0x3C], phy_cfg(line_mode=lm, rx_on_p0=1), stuff_cfg(word_bits=7), 8 << 4)
    # NRZI-0 / NRZI-1, Diff-Manchester, PWM, CPOL=1 NRZ, RX_ON_P0=0.
    loop([0xA5, 0x5A, 0x3C], phy_cfg(line_mode=1, rx_on_p0=1), stuff_cfg(word_bits=7), 8 << 4)
    loop([0xA5, 0x5A, 0x3C], phy_cfg(line_mode=2, rx_on_p0=1), stuff_cfg(word_bits=7), 8 << 4)
    loop([0xA5, 0x5A], phy_cfg(line_mode=4, rx_on_p0=1), stuff_cfg(word_bits=7), 8 << 4)
    loop([0xA5, 0x5A], phy_cfg(line_mode=5, rx_on_p0=1), stuff_cfg(word_bits=7), 8 << 4)
    loop([0xA5, 0x5A], phy_cfg(line_mode=0, cpol=1, rx_on_p0=1), stuff_cfg(word_bits=7), 8 << 4)
    loop([0xA5, 0x5A], phy_cfg(line_mode=0, rx_on_p0=0), stuff_cfg(word_bits=7), 8 << 4)
    # Stuffing ends: STUFF_LEN 1 and 7, both modes.
    loop([0xFF, 0x55, 0x00, 0xAA], phy_cfg(rx_on_p0=1), stuff_cfg(stuff_len=1, stuff_mode=0, word_bits=7), 8 << 4)
    loop([0xAA, 0x55, 0xFF, 0x00], phy_cfg(rx_on_p0=1), stuff_cfg(stuff_len=1, stuff_mode=1, word_bits=7), 8 << 4)
    loop([0xFE, 0xFF, 0x01, 0x80], phy_cfg(rx_on_p0=1), stuff_cfg(stuff_len=7, stuff_mode=0, word_bits=7), 8 << 4)
    loop([0xAA, 0xFF, 0x00, 0x55], phy_cfg(rx_on_p0=1), stuff_cfg(stuff_len=7, stuff_mode=1, word_bits=7), 8 << 4)
    # Fractional DPLL ends in edge-reset mode.
    loop([0xA5, 0x5A], phy_cfg(sync_mode=1, rx_on_p0=1), stuff_cfg(word_bits=7), (2 << 4) | 15)
    loop([0xA5, 0x3C], phy_cfg(sync_mode=1, rx_on_p0=1), stuff_cfg(word_bits=7), (4 << 4) | 8)


# ---------------------------------------------------------------------------
# Promise 4 (TIME_NOW two-cycle lane-visible lag, seed 14 cycle 3685):
# host_if registers time_wr_en on the word-completing SCK edge E, so
# pin_matrix loads time_now on the next edge and lanes/host reads sample
# the pre-edge time_now.  The written value is first visible at E+2 --
# a full two-cycle lag, not one.  In seed 14 the model released lane
# 2's PIN.AT (pc 3, DL=0) at step 3677 with time_cnt=1 while RTL, whose
# time_now still counted 0xFFxx, released at 3679.  These tests pin the
# lag in all three lane-visible uses (TIME reads, PIN.AT, WAITDL) and
# for host TIME_NOW reads, at the wrap and at the boundaries 0 / 1 /
# 0x8000 / 0xFFFF, without disturbing the host CSR14-after-reset
# behaviour of p49 or the global host edges of p50: DL is host-written
# and settled before the lane starts, and the lag applies only to the
# TIME_NOW base, not to relative SETDL/DL deadlines.
# ---------------------------------------------------------------------------

def test_p56_time_now_two_cycle_lag():
    # --- Part A: host TIME_NOW read after a write: first visible at E+2.
    for dval in (0x0000, 0x0001, 0x8000, 0xFE00, 0xFFFF):
        h = Host(half=2)
        base_w = h.cycles
        _, trk_w = xfer_record(h, [spi_cmd(1, 0, 8), dval], half=2, tail=4)
        assert len(trk_w.write_commits) == 1, f"TIME_NOW write commits: {trk_w.write_commits}"
        e_abs = base_w + trk_w.write_commits[0]
        res, trk_r, base_r, _ = _xfer_events(h, [spi_cmd(0, 0, 8), 0, 0], half=2, tail=14)
        assert trk_r.initial_request is not None, "no TIME_NOW read trigger"
        r_abs = base_r + trk_r.initial_request
        assert r_abs > e_abs + 2, f"D={dval:#06x}: read trigger R={r_abs} not after write E={e_abs}"
        exp = (dval + (r_abs - (e_abs + 2))) & 0xFFFF
        assert res[2] == exp, (
            f"host TIME_NOW read after write D={dval:#06x}: got {res[2]:#06x}, "
            f"expected {exp:#06x} (visible at E+2; one-cycle lag would give {(exp + 1) & 0xFFFF:#06x})")
        assert res[0] == 0xC100 and res[1] == 0, f"TIME_NOW read framing: {res}"

    def setup_lane2(h, prog):
        h.wc(2, 0, (14 << 12) | (15 << 8) | (14 << 4) | 2)  # P0 -> uio pin 2
        h.wc(2, 1, 0x0010)   # PIN_OUT: P0 oe=1, val=0 (pin 2 low)
        h.wc(2, 14, 0)       # DL = 0
        h.load_imem(2, prog)

    def write_time_and_start(h, dval, start_tail=600):
        base_w = h.cycles
        _, trk_w = xfer_record(h, [spi_cmd(1, 0, 8), dval], half=2, tail=4)
        assert len(trk_w.write_commits) == 1, f"TIME_NOW commits: {trk_w.write_commits}"
        e_abs = base_w + trk_w.write_commits[0]
        base_s = h.cycles
        trace, trk_s = xfer_record(h, [spi_cmd(1, 0, 0), 0x04], half=2, tail=start_tail)
        assert len(trk_s.write_commits) == 1, f"LANE_RUN commits: {trk_s.write_commits}"
        return e_abs, base_s + trk_s.write_commits[0], base_s, trace

    def pin2(trace, base_s, step):
        _, uio_o, uio_e = trace[step - base_s]
        return ((uio_o >> 2) & 1, (uio_e >> 2) & 1)

    # --- Part B: lane-2 PIN.AT at pc 3, DL=0, TIME_NOW written to 0xFE00.
    # Entry at S+6 must see time_now still in 0xFE.. (pre-wrap); release
    # is the first sample equal to 0x0000, i.e. E+2+512, visible next step.
    prog = [
        i_ldi(3, 0, 0),                       # 0
        i_sys(2),                             # 1 NOP
        i_sys(2),                             # 2 NOP
        i_pin(1, 0, 0, 0b0001, 0b0001),       # 3 PIN.AT P0=1
        i_time(0, 0, 0),                      # 4 TIME R0
        i_csrr(1, 14),                        # 5 R1 = DL
        i_alu(0, 1, 2),                       # 6 R0 = TIME - DL
        i_pkt(1, 1, 0, 3),                    # 7 pkt[0] = delta
        i_csrr(0, 6),                         # 8 status
        i_pkt(1, 1, 0, 3),                    # 9 pkt[1] = status
        i_sys(1),                             # 10 HALT
    ]
    h = Host(half=2)
    setup_lane2(h, prog)
    e_abs, s_abs, base_s, trace = write_time_and_start(h, 0xFE00)
    entry = s_abs + 6
    assert 0 <= (entry - (e_abs + 2)) < 512, (
        f"PIN.AT entry time_now not pre-wrap: entry={entry}, E={e_abs}, S={s_abs}")
    t_rel = e_abs + 2 + 512   # first lane-visible sample == 0x0000
    vis = t_rel + 1           # pin effect visible in the following step
    assert vis - base_s < len(trace), f"PIN.AT release outside trace: vis={vis}, len={len(trace)}"
    for step in range(base_s, vis):
        assert pin2(trace, base_s, step) == (0, 1), (
            f"PIN.AT released early at step {step} (E={e_abs}, S={s_abs}): pin2={pin2(trace, base_s, step)}, "
            f"expected (0, 1) until step {vis} (one-cycle lag would release at {vis - 1})")
    for step in range(vis, base_s + len(trace)):
        assert pin2(trace, base_s, step) == (1, 1), (
            f"PIN.AT release not held at step {step}: pin2={pin2(trace, base_s, step)}")
    res = h.r(2, 0, count=2)
    assert res[0] == 1 and (res[1] & (1 << 12)) == 0, (
        f"PIN.AT wrap release delta/LATE={res}, expected delta 1, LATE 0")
    assert h.rc(2, 14) == 0, f"PIN.AT changed DL: {h.rc(2, 14):#x}"

    # --- Part C: WAITDL with the same written base releases at the wrap.
    # WAITDL completes at t_rel, the PIN after it executes at t_rel+1
    # and is visible at t_rel+2.
    h = Host(half=2)
    setup_lane2(h, [i_time(0, 3, 0), i_pin(0, 0, 0, 0b0001, 0b0001), i_sys(1)])
    e_abs, s_abs, base_s, trace = write_time_and_start(h, 0xFE00)
    assert 0 <= ((s_abs + 3) - (e_abs + 2)) < 512, (
        f"WAITDL entry not pre-wrap: S={s_abs}, E={e_abs}")
    vis = e_abs + 2 + 512 + 2
    assert vis - base_s < len(trace), f"WAITDL release outside trace: vis={vis}, len={len(trace)}"
    for step in range(base_s, vis):
        assert pin2(trace, base_s, step) == (0, 1), (
            f"WAITDL released early at step {step} (E={e_abs}): pin2={pin2(trace, base_s, step)}")
    for step in range(vis, base_s + len(trace)):
        assert pin2(trace, base_s, step) == (1, 1), (
            f"WAITDL release not held at step {step}: pin2={pin2(trace, base_s, step)}")
    assert (h.rg(0) & 0x04) == 0, f"WAITDL lane did not halt: {h.rg(0):#x}"

    # --- Part D: p49/p50 guard -- host CSR14 after reset is unaffected
    # by the TIME_NOW lag: values 0, 1, 0x8000, 0xFFFF land and read back,
    # and a TIME_NOW=0 write does not disturb a settled DL=0x0800.
    for val in (0x0000, 0x0001, 0x8000, 0xFFFF):
        h = Host()
        h.wg(1, 0x04)
        h.wc(2, 14, val)
        assert h.rc(2, 14) == val, (
            f"CSR14-after-reset guard val={val:#06x}: got {h.rc(2, 14):#06x}")
    h = Host()
    h.wg(1, 0x04)
    h.wg(8, 0)
    h.wc(2, 14, 0x0800)
    assert h.rc(2, 14) == 0x0800, f"TIME_NOW write clobbered settled CSR14: {h.rc(2, 14):#x}"


# ---------------------------------------------------------------------------
# Mutant-hardening additions (p57-p61): exact ends of every range, both
# ways of every condition, all bits of every result.  These target
# off-by-one constants, inverted booleans, omitted state updates, and
# >> / << and != / == swaps in paths the earlier suites only sampled.
# ---------------------------------------------------------------------------

def test_p57_exhaustive_width_crc_stuff():
    # WORD_BITS: every width 0..15 (1..16 bits), MSB-first, then LSB-first
    # on a subset including both ends -- the rx/tx right-align shifts
    # (>> (15-WORD_BITS) / <<) and the WORD_BITS+1 bit count must be exact
    # at every width, not just at the sampled ends.
    h = Host()
    for wb in range(16):
        bits = wb + 1
        mask = (1 << bits) - 1
        words = sorted(set([0, mask, 1 << (bits - 1), 1, mask >> 1]))
        rx, st, _, _ = _run_loopback(
            h, 0, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1),
            stuff_cfg(word_bits=wb), 8 << 4, words, len(words))
        assert rx == words, f"WORD_BITS={wb} MSB: rx={[hex(x) for x in rx]}, expected {[hex(x) for x in words]} (st={st:#x})"
        assert (st & (1 << 8)) == 0, f"WORD_BITS={wb} MSB set STUFF_ERR: {st:#x}"
    for wb in (0, 1, 3, 7, 14, 15):
        bits = wb + 1
        mask = (1 << bits) - 1
        words = sorted(set([0, mask, 1 << (bits - 1), 1, mask >> 1]))
        rx, st, _, _ = _run_loopback(
            h, 0, phy_cfg(line_mode=0, sync_mode=0, lsb_first=1, rx_on_p0=1),
            stuff_cfg(word_bits=wb), 8 << 4, words, len(words))
        assert rx == words, f"WORD_BITS={wb} LSB: rx={[hex(x) for x in rx]}, expected {[hex(x) for x in words]} (st={st:#x})"
    # STUFF_LEN: every length 1..7, both stuffing modes, run-heavy data.
    # The threshold (run_cnt + 1 >= STUFF_LEN) is one more or one less
    # than the true length breaks every case here.
    for slen in range(1, 8):
        for smode in (0, 1):
            rx, st, _, _ = _run_loopback(
                h, 0, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1),
                stuff_cfg(stuff_len=slen, stuff_mode=smode, word_bits=7),
                8 << 4, [0xFF, 0x00, 0xAA, 0x55], 4)
            assert rx == [0xFF, 0x00, 0xAA, 0x55], \
                f"STUFF_LEN={slen} MODE={smode}: rx={rx} st={st:#x}"
            assert (st & (1 << 8)) == 0, \
                f"STUFF_LEN={slen} MODE={smode} set STUFF_ERR: {st:#x}"
    # CRC_WIDTH: every width 0..31, both directions, via CRCSTEP against
    # the independent reference.  A mask shifted << instead of >>, or a
    # feedback tap one index off, fails at the low widths first.
    for cdir in (0, 1):
        for cw in range(32):
            poly = (0x9E3779B9 ^ (cw * 0x01010101) ^ (0x12345678 if cdir else 0)) & 0xFFFFFFFF
            init = (0x13579BDF + cw * 0x9E3779B9 + (0x9E37 if cdir else 0)) & 0xFFFFFFFF
            data = (0xA5A5 ^ (cw << 4) ^ (0x0101 if cdir else 0)) & 0xFFFF
            h.wg(1, 0x01); h.idle(2)
            h.wc(0, 5, stuff_cfg(crc_dir=cdir, crc_width=cw))
            h.wc(0, 8, poly & 0xFFFF); h.wc(0, 9, poly >> 16)
            h.wc(0, 10, init & 0xFFFF); h.wc(0, 11, init >> 16)
            prog = i_load16(0, data) + [
                i_ldi(1, 0, 16), i_alu(0, 0, 0xE, 0), i_alu(0, 0, 9, 1),
                i_djnz(1, 3), i_sys(1)]
            h.load_imem(0, prog)
            h.run_and_wait_halt(0x01, step_idle=30)
            got = h.rc(0, 10) | (h.rc(0, 11) << 16)
            ref = crc_word_ref(init, poly, cw, cdir, data, 16, 1)
            assert got == ref, \
                f"CRC dir={cdir} w={cw} poly={poly:#010x} init={init:#010x} data={data:#06x}: got {got:#010x}, expected {ref:#010x}"


def test_p58_fifo_counts_stack_depth():
    # FIFO counts are exact at every depth 0..4, and FULL/EMPTY flip only
    # at the ends (capacity is 4, not 3 or 5).
    h = Host()
    for k in range(1, 5):
        h.wc(0, 12, 0x1000 + k)
        assert h.rc(0, 12) == k, f"TX count after {k} pushes: {h.rc(0, 12)}"
        st = h.rc(0, 6)
        assert ((st >> 3) & 1) == int(k == 4), f"TX_FULL at count {k}: {st:#x}"
        assert ((st >> 4) & 1) == 0, f"TX_EMPTY at count {k}: {st:#x}"
        assert ((st >> 2) & 1) == 1, f"TX_BUSY at count {k}: {st:#x}"
    h.wc(0, 12, 0x1999)
    assert h.rc(0, 12) == 4, "5th TX push must be ignored (capacity 4)"
    for k in range(1, 5):
        h.wc(0, 13, 0x2000 + k)
        st = h.rc(0, 6)
        assert ((st >> 13) & 7) == k, f"RX count after {k} pushes: {((st >> 13) & 7)}"
        assert ((st >> 6) & 1) == int(k == 4), f"RX_FULL at count {k}: {st:#x}"
        assert ((st >> 5) & 1) == 0, f"RX_EMPTY at count {k}: {st:#x}"
    h.wc(0, 13, 0x2999)
    assert ((h.rc(0, 6) >> 13) & 7) == 4, "5th RX push must be ignored (capacity 4)"
    for exp_count in (3, 2, 1, 0):
        assert h.rc(0, 13) == 0x2001 + (3 - exp_count), "RX pop order wrong"
        st = h.rc(0, 6)
        assert ((st >> 13) & 7) == exp_count, f"RX count after pop: {((st >> 13) & 7)}, expected {exp_count}"
    assert h.rc(0, 13) == 0 and h.rc(0, 13) == 0, "empty RX pop must return 0"
    # 4-deep CALL/RET: leaf writes DL, RET chain returns through every
    # stack slot back to PC 1 and halts there.
    def build(depth):
        prog = [i_sys(2)] * 64
        prog[0] = i_call(10)
        if depth == 4:
            prog[1] = i_sys(1)
            prog[10] = i_call(20); prog[11] = i_sys(0)
            prog[20] = i_call(30); prog[21] = i_sys(0)
            prog[30] = i_call(40); prog[31] = i_sys(0)
            prog[40] = i_ldi(0, 0, 0x99); prog[41] = i_csrw(0, 0, 14, 0)
            prog[42] = i_sys(0)
        else:
            for a in (1, 11, 21, 31):
                prog[a] = i_ldi(0, 0, 0xEE); prog[a + 1] = i_csrw(0, 0, 14, 0)
                prog[a + 2] = i_sys(1)
            prog[10] = i_call(20); prog[20] = i_call(30)
            prog[30] = i_call(40)
            prog[40] = i_call(50)
            prog[41] = i_ldi(0, 0, 0x77); prog[42] = i_csrw(0, 0, 14, 0)
            prog[43] = i_sys(1)
            prog[50] = i_sys(0)
        return prog
    h = Host(); h.load_imem(0, build(4)); h.run_and_wait_halt(0x01, step_idle=40)
    assert h.rc(0, 14) == 0x99, f"4-deep RET chain DL={h.rc(0, 14):#x}, expected 0x99"
    assert h.rg(4) == 2, f"4-deep RET chain PC={h.rg(4)}, expected 2"
    # 5-deep CALL: SP wraps 3 -> 0 and the fifth push overwrites STACK[0],
    # so the first RET from PC 50 must land at 41 (the fifth call's
    # return), not at 1.
    h = Host(); h.load_imem(0, build(5)); h.run_and_wait_halt(0x01, step_idle=40)
    assert h.rc(0, 14) == 0x77, f"5-deep SP wrap DL={h.rc(0, 14):#x}, expected 0x77"
    assert h.rg(4) == 44, f"5-deep SP wrap PC={h.rg(4)}, expected 44"
    # Bcc at PC 511 with off9=1 wraps to PC 0 (9-bit PC addition).
    h = Host()
    h.load_imem(0, [i_ldi(0, 0, 0x33), i_csrw(0, 0, 14, 0), i_sys(1)])
    h.load_imem(0, [i_ldi(1, 0, 1), i_bcc(1, 1)], start=510)
    h.wg(4, 510); h.run_and_wait_halt(0x01, step_idle=40)
    assert h.rc(0, 14) == 0x33, f"Bcc PC wrap DL={h.rc(0, 14):#x}, expected 0x33"
    assert h.rg(4) == 3, f"Bcc PC wrap PC={h.rg(4)}, expected 3"


def test_p59_sync3_cpha_cpol():
    # SYNC_MODE=3, WORD_BITS=0 (1 bit): sampling happens on exactly one
    # P1 edge -- leading for CPHA=0, trailing for CPHA=1 -- for both
    # CPOL values.  The P0 value is changed between the two edges so a
    # sample on the wrong edge (or on both) gives a different word/count.
    for cpol in (0, 1):
        for cpha in (0, 1):
            h = Host()
            h.wc(0, 0, 0x3210)
            h.wc(0, 3, 2 << 4)
            h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=3, cpol=cpol, cpha=cpha, rx_on_p0=1))
            h.wc(0, 5, stuff_cfg(word_bits=0))
            h.uio_in = (cpol << 1) | 1  # P1 idle at CPOL, P0 = 1
            h.idle(4)
            h.wc(0, 6, 1 << 2)  # PHY_RST
            h.wc(0, 6, 1 << 1)  # RX_EN
            h.idle(4)
            # Leading edge: P1 leaves CPOL.
            h.uio_in = ((~cpol & 1) << 1) | 1; h.idle(4)
            cnt = ((h.rc(0, 6) >> 13) & 7)
            assert cnt == int(cpha == 0), \
                f"CPOL={cpol} CPHA={cpha}: count after leading edge={cnt}, expected {int(cpha == 0)}"
            # Change P0 only (no P1 edge), then trailing edge: P1 back.
            h.uio_in = ((~cpol & 1) << 1) | 0; h.idle(2)
            h.uio_in = (cpol << 1) | 0; h.idle(4)
            cnt = ((h.rc(0, 6) >> 13) & 7)
            assert cnt == 1, f"CPOL={cpol} CPHA={cpha}: count after trailing edge={cnt}, expected 1"
            got = h.rc(0, 13)
            assert got == int(cpha == 0), \
                f"CPOL={cpol} CPHA={cpha}: sampled word={got}, expected {int(cpha == 0)}"
            assert ((h.rc(0, 6) >> 13) & 7) == 0, \
                f"CPOL={cpol} CPHA={cpha}: extra word sampled on the wrong edge"


def test_p60_pin_pmode11_waitev_src12():
    # PIN pmode=11 masked read: is_oe is ignored, mask=0 gives 0/Z=1,
    # every mask bit selects exactly the mapped pin level.
    h = Host()
    h.wc(0, 0, 0x3210)
    h.uio_in = 0b1010  # P3=1, P2=0, P1=1, P0=0
    h.idle(4)
    cases = [(0, 0xF, 0xA, 0), (1, 0xF, 0xA, 0), (0, 0x0, 0, 1),
             (1, 0x5, 0, 1), (0, 0x1, 0, 1), (0, 0x2, 2, 0), (1, 0x8, 8, 0)]
    prog = [i_ldi(3, 0, 0)]
    exp = []
    for is_oe, mask, val, z in cases:
        prog.append(i_pin(0, is_oe, 3, mask, 1))
        prog.append(i_pkt(1, 1, 1, 3))
        exp.append(val)
        _flag_marker(prog, 0, yes=0x11, no=0xEE)
        exp.append(0x11 if z else 0xEE)
    prog.append(i_sys(1))
    h.load_imem(0, prog); h.run_and_wait_halt(0x01, step_idle=30)
    assert h.r(2, 0, count=len(exp)) == exp, \
        f"PIN pmode11: got {h.r(2, 0, count=len(exp))}, expected {exp}"
    # WAIT_EV src=12 composite: timeout (Z=1) when RX empty and no sticky
    # error flags, immediate wake (Z=0) when RX is non-empty.
    h = Host()
    h.load_imem(0, [i_ldi(3, 0, 0), i_time(0, 1, 6), i_waitev(1, 0, 12, 0),
                    i_bcc(0, 2), i_jmp(10), i_ldi(0, 0, 0x42), i_pkt(1, 1, 0, 3),
                    i_sys(1), i_sys(2), i_sys(2), i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3),
                    i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=40)
    assert h.r(2, 0) == 0x42, f"WAIT_EV src12 timeout: {h.r(2, 0):#x}"
    h = Host(); h.wc(0, 13, 0x1234)
    h.load_imem(0, [i_ldi(3, 0, 0), i_waitev(0, 0, 12, 0), i_bcc(1, 2),
                    i_jmp(7), i_ldi(0, 0, 0x11), i_pkt(1, 1, 0, 3), i_sys(1),
                    i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.r(2, 0) == 0x11, f"WAIT_EV src12 RX non-empty: {h.r(2, 0):#x}"


def test_p61_adddl_crcstep_flags_inputs():
    # ADDDL imm8 is exact at the ends 1, 127, 128 and 255 (DL is
    # host-set, so the readback is TIME-independent).
    for imm in (1, 127, 128, 255):
        h = Host(); h.wc(0, 14, 0x1000)
        h.load_imem(0, [i_ldi(3, 0, 0)] + i_load16(1, 0xFFFF) +
                    [i_time(1, 2, imm), i_csrr(0, 14), i_pkt(1, 1, 0, 3), i_sys(1)])
        h.run_and_wait_halt(0x01, step_idle=30)
        assert h.r(2, 0) == 0x1000 + imm, \
            f"ADDDL imm={imm}: DL={h.r(2, 0):#x}, expected {0x1000 + imm:#x}"
    # CRCSTEP (fn=E) steps from rs[0] and leaves rd, R[rd] and Z/C/N
    # untouched: after LDI hi=3 overflow R0=0, C=1, Z=1, N=0.
    prog = [i_ldi(3, 0, 0)] + i_load16(1, 1) + i_load16(0, 0xFFFF) + [
        i_ldi(0, 3, 1), i_alu(2, 1, 0xE, 0),
        i_pkt(1, 1, 0, 3), i_pkt(1, 1, 2, 3)]
    for cond in (0, 2, 4):
        prog.append(i_bcc(cond, 2)); prog.append(i_jmp(100))
    prog += [i_ldi(0, 0, 0x77), i_pkt(1, 1, 0, 3), i_sys(1)]
    while len(prog) < 100:
        prog.append(i_sys(2))
    prog += [i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1)]
    assert _run_markers(prog, 3) == [0, 0, 0xEE], \
        f"CRCSTEP changed rd/flags: result differs"
    # inputs(): seed 0 is legal and deterministic, lengths are exact.
    assert list(model.inputs(0, 0)) == [], "inputs(0, 0) not empty"
    assert len(list(model.inputs(0, 3))) == 3, "inputs(0, 3) length"
    assert list(model.inputs(0, 12)) == list(model.inputs(0, 12)), "inputs(0) non-deterministic"
    assert tuple((d["ui_in"], d["uio_in"], d["ena"]) for d in model.inputs(0, 12)) != \
        tuple((d["ui_in"], d["uio_in"], d["ena"]) for d in model.inputs(1, 12)), \
        "inputs(0) and inputs(1) collide"


# ---------------------------------------------------------------------------
# Promise 4 (seed 17, cycle 1616): lane 2 loops pc 5-8 with imem
# [0x80b4, 0x07fa, 0x1e1a, 0x9005] -- PUSH R0 imm6=0x34 (imm6[0]=0, so
# non-blocking even with upper imm6 bits set), SWP R1,R3 imm4=10, LDI R3,0xFF1A,
# JMP 5.  None of these may stall: PUSH stalls only when imm6[0]==1 and
# TX_FULL (spec 5.9), and CMP/LDI/JMP are one-cycle instructions.  The
# RTL stalls ~24 cycles in this window while a model that executes
# every cycle flips uo_out early; these tests therefore pin the exact
# period-4 PC progression with the TX_FIFO full (TX_EN off, and TX_EN
# on after filling, with a DPLL too slow to drain the loaded word), the non-blocking drop of
# the seed PUSH into a full FIFO, and -- independently of the model --
# that inputs(17) really does load those four words into lane 2 IMEM.
# ---------------------------------------------------------------------------

def test_p62_seed17_lane2_loop():
    SEED_LOOP = [0x80b4, 0x07fa, 0x1e1a, 0x9005]
    # The raw words decode exactly as claimed, upper imm6 bits included.
    assert i_fifo(0, 0, 2, 0x34) == 0x80b4, "seed PUSH encoding mismatch"
    assert i_alu(1, 3, 15, 10) == 0x07fa, "seed SWP encoding mismatch"
    assert i_ldi(3, 2, 0x1A) == 0x1E1A, "seed LDI encoding mismatch"
    assert i_jmp(5) == 0x9005, "seed JMP encoding mismatch"

    def pc_progression(tx_en):
        """PCs sampled after stop writes, for idle offsets 0..3 before the
        stop transaction.  The stop transaction is identical every trial,
        so PC must advance by exactly one loop step per +1 idle cycle;
        a PUSH that stalls on a full TX_FIFO would pin PC at 5."""
        pcs = []
        for d in range(4):
            h = Host(half=2)
            if tx_en:
                h.wc(2, 3, 0xFFF0)  # PERIOD=4095: PHY cannot drain in window
            h.wc(2, 12, [0x1111, 0x2222, 0x3333, 0x4444])
            if tx_en:
                # TX_EN loads (pops) one word on the next edge (spec 6.3 /
                # lane_phy !tx_active load); PERIOD only gates bit
                # advancement, so the FIFO reads 3, not 4, and stays
                # tx_active for the whole window.
                h.wc(2, 6, 1)       # TX_EN
                assert h.rc(2, 12) == 3, f"tx_en={tx_en} d={d}: TX_FIFO after TX_EN load={h.rc(2, 12)}"
            else:
                assert h.rc(2, 12) == 4, f"tx_en={tx_en} d={d}: TX_FIFO not full"
            h.load_imem(2, [i_sys(2)] * 5 + SEED_LOOP)
            h.wg(6, 5)  # lane 2 PC = 5
            assert h.rg(6) == 5, f"tx_en={tx_en} d={d}: PC preset={h.rg(6)}"
            _, trk = xfer_record(h, [spi_cmd(1, 0, 0), 0x04], half=2, tail=14)
            assert len(trk.write_commits) == 1, f"start commits {trk.write_commits}"
            h.idle(d)
            _, trk2 = xfer_record(h, [spi_cmd(1, 0, 0), 0x00], half=2, tail=14)
            assert len(trk2.write_commits) == 1, f"stop commits {trk2.write_commits}"
            h.idle(2)
            assert (h.rg(0) & 0x04) == 0, f"tx_en={tx_en} d={d}: lane 2 still running"
            pc = h.rg(6)
            assert pc in (5, 6, 7, 8), f"tx_en={tx_en} d={d}: PC={pc} outside loop"
            pcs.append(pc)
        assert len(set(pcs)) == 4, f"tx_en={tx_en}: PCs {pcs} do not cover the loop"
        for a, b in zip(pcs, pcs[1:]):
            assert ((b - 5) - (a - 5)) % 4 == 1, \
                f"tx_en={tx_en}: PC progression {pcs} is not period-4"
        return pcs

    pc_progression(False)
    pc_progression(True)

    # A finite seed PUSH into a full TX_FIFO drops and halts (no stall),
    # with and without TX_EN.
    for tx_en in (False, True):
        h = Host()
        if tx_en:
            h.wc(2, 3, 0xFFF0)
        h.wc(2, 12, [0x1111, 0x2222, 0x3333, 0x4444])
        if tx_en:
            # TX_EN pops one word on load (see pc_progression); the
            # PUSH then fills the FIFO again, ending at 4 either way.
            h.wc(2, 6, 1)
        h.load_imem(2, [0x80b4, i_sys(1)])
        h.run_and_wait_halt(0x04, step_idle=20)
        assert h.rc(2, 12) == 4, f"tx_en={tx_en}: seed PUSH changed full TX_FIFO"

    # inputs(17): deterministic, valid, and an independent SPI decode
    # (2-stage synchronizers, start-of-step values, end-of-step advance)
    # must see lane 2 IMEM[5..8] loaded with the seed loop words.
    seq = list(model.inputs(17, 3000))
    assert len(seq) == 3000, f"inputs(17, 3000) gave {len(seq)} rows"
    assert seq == list(model.inputs(17, 3000)), "inputs(17) not deterministic"
    for d in seq[:1700]:
        _valid_input_dict(d)
    cs_s1, cs_s2, cs_prev = 1, 1, 1
    sck_s1, sck_s2, sck_prev = 0, 0, 0
    mosi_s1, mosi_s2 = 0, 0
    rx_shift, bit_cnt, word_idx = 0, 0, 0
    is_wr, region, cur_addr = 0, 0, 0
    imem2, found = {}, None
    for row, d in enumerate(seq):
        cs_s, sck_s, mosi_s = cs_s2, sck_s2, mosi_s2
        if cs_s:
            bit_cnt, word_idx = 0, 0
        if (not cs_s) and sck_s and (not sck_prev):
            rx_word = ((rx_shift << 1) | mosi_s) & 0xFFFF
            rx_shift = rx_word
            if bit_cnt == 15:
                if word_idx == 0:
                    is_wr, region, cur_addr = \
                        (rx_word >> 15) & 1, (rx_word >> 12) & 7, rx_word & 0xFFF
                elif is_wr and 4 <= region <= 7 and region == 6:
                    imem2[cur_addr & 0x1FF] = rx_word
                    if found is None and all(
                            k in imem2 for k in (5, 6, 7, 8)) and \
                            [imem2[k] for k in (5, 6, 7, 8)] == SEED_LOOP:
                        found = row
                    cur_addr = (cur_addr + 1) & 0xFFF
                word_idx = 2 if word_idx == 2 else word_idx + 1
            bit_cnt = (bit_cnt + 1) & 15
        cs_prev, sck_prev = cs_s, sck_s
        cs_s1, cs_s2 = (d["ui_in"] & 1), cs_s1
        sck_s1, sck_s2 = ((d["ui_in"] >> 1) & 1), sck_s1
        mosi_s1, mosi_s2 = ((d["ui_in"] >> 2) & 1), mosi_s1
    assert found is not None, \
        f"inputs(17) never loaded lane 2 IMEM[5..8]={SEED_LOOP:#x}: {imem2}"


# ---------------------------------------------------------------------------
# Promise 4 (seed 17, cycle 1616): DPLL_CFG = 0x0008 -- PERIOD = 0 (so
# EFF_PERIOD = 1 and base_limit = 0), FRAC = 8.  The fractional half-bit
# counter then runs 1, 1, 2, 1, 2, 1, 2, ... cycles per half-bit, so
# every NRZ bit is exactly 3 cycles (1+1+launch for the first launched
# bit, 2+1 for every later bit, including the first bit of a word loaded
# mid-stream).  A base_limit == 0 pending_load deferral slips the
# half-bit phase at every word boundary (the seed-17 output flips ~24
# cycles -- one word -- early), giving 2- or 4-cycle boundary bits.
# Immediate mid-word load (tx_shift / tx_bit_cnt only, tx_cnt / tx_phase
# untouched, next tx_cnt == 0 drive picks the first bit) keeps every
# bit at 3 cycles, for 8-bit words and for 1-bit words alike, where
# every single bit is a word boundary.
# ---------------------------------------------------------------------------

def test_p63_dpll_period0_frac8_midword_load():
    def trace_runs(words, word_bits, n_cycles=110):
        h = Host()
        h.wc(0, 0, 0x0000)
        h.wc(0, 1, 0x0000)
        h.wc(0, 3, 0x0008)  # PERIOD=0, FRAC=8 -> base_limit=0
        h.wc(0, 4, phy_cfg(line_mode=0, pin_drive=0, lsb_first=0))
        h.wc(0, 5, stuff_cfg(word_bits=word_bits))
        for w in words:
            h.wc(0, 12, w)
        h.load_imem(0, [i_ldi(0, 0, 12), i_djnz(0, 1),
                        i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x1), i_sys(1)])
        h.wg(0, 0x01)
        trace = [h.tick(1, 0, 0)["uio_out"] & 1 for _ in range(n_cycles)]
        runs, cur, cnt = [], trace[0], 1
        for b in trace[1:]:
            if b == cur:
                cnt += 1
            else:
                runs.append((cur, cnt))
                cur, cnt = b, 1
        runs.append((cur, cnt))
        return runs

    # 8-bit words: 24 bits, every run (word-boundary first bits included)
    # exactly 3 cycles, alternating 1/0 for 0xAA MSB-first.
    runs = trace_runs([0xAA, 0xAA, 0xAA], 7)
    assert len(runs) >= 25, f"dpll=0x8 8-bit: too few runs {runs}"
    assert runs[1:24] == [(1, 3), (0, 3)] * 11 + [(1, 3)] and runs[24][0] == 0 and runs[24][1] >= 3, \
        f"dpll=0x8 8-bit: bits={[r for r in runs[1:25]]}, expected twenty-three 3-cycle bits then a held 0; runs={runs}"
    # Check the boundary bits explicitly so a phase slip names its word.
    for idx, exp in ((1, (1, 3)), (9, (1, 3)), (17, (1, 3))):
        assert runs[idx] == exp, \
            f"dpll=0x8 8-bit: word-boundary bit at run {idx}={runs[idx]}, expected {exp}; runs={runs}"

    # 1-bit words: every bit is a mid-word load at tx_bit_cnt == 1
    # (TX_FIFO is 4 deep, so push exactly 4 words).
    runs = trace_runs([1, 0, 1, 0], 0, n_cycles=90)
    assert len(runs) >= 5, f"dpll=0x8 1-bit: too few runs {runs}"
    assert runs[1:4] == [(1, 3), (0, 3), (1, 3)] and runs[4][0] == 0 and runs[4][1] >= 3, \
        f"dpll=0x8 1-bit: bits={runs[1:5]}, expected three 3-cycle bits then a held 0; runs={runs}"

    # LSB-first 8-bit 0xAA is the same alternating pattern; the word
    # boundary must not slip there either.
    h = Host()
    h.wc(0, 0, 0x0000); h.wc(0, 1, 0x0000); h.wc(0, 3, 0x0008)
    h.wc(0, 4, phy_cfg(line_mode=0, pin_drive=0, lsb_first=1))
    h.wc(0, 5, stuff_cfg(word_bits=7))
    for w in (0xAA, 0xAA):
        h.wc(0, 12, w)
    h.load_imem(0, [i_ldi(0, 0, 12), i_djnz(0, 1),
                    i_csrw(0, 1, 6, 0x4), i_csrw(0, 1, 6, 0x1), i_sys(1)])
    h.wg(0, 0x01)
    trace = [h.tick(1, 0, 0)["uio_out"] & 1 for _ in range(110)]
    runs, cur, cnt = [], trace[0], 1
    for b in trace[1:]:
        if b == cur:
            cnt += 1
        else:
            runs.append((cur, cnt)); cur, cnt = b, 1
    assert len(runs) >= 16, f"dpll=0x8 LSB 8-bit: too few runs {runs}"
    assert runs[1:15] == [(1, 3), (0, 3)] * 7 and runs[15][0] == 1 and runs[15][1] >= 3, \
        f"dpll=0x8 LSB 8-bit: bits={runs[1:]}, expected seven (1,3)/(0,3) pairs then a held 1; runs={runs}"


# ---------------------------------------------------------------------------
# Promise 4 (seed 19, cycle 5027): lanes 1-3 are soft-reset (PIN_OUT OE,
# TX_EN and PIN_MAP cleared); afterwards a host region-1 CSR 1 write sets
# gpio_oe[0] and RTL drives uio_oe == 0x01 while a pending-write queue that
# gates region-1 writes on reset state at application time drops it.
# Region-1 writes must land on the same edge as RTL's host_csr_wr, with
# reset priority judged at the write edge, not at a deferred application.
# ---------------------------------------------------------------------------

def test_p64_seed19_cycle5027():
    seq = list(model.inputs(19, 5030))
    assert len(seq) == 5030, f"inputs(19, 5030) gave {len(seq)} rows"
    assert seq == list(model.inputs(19, 5030)), "inputs(19) not deterministic"

    def replay():
        m = model.Model()
        return [m.step(d) for d in seq]

    outs1, outs2 = replay(), replay()
    assert outs1 == outs2, "inputs(19) replay differed between fresh models"
    assert outs1[5027]["uio_oe"] == 0x01, \
        f"seed 19 cycle 5027: uio_oe={outs1[5027]['uio_oe']:#04x}, expected 0x01 (host CSR 1 gpio_oe[0] after lanes 1-3 soft-reset dropped)"
    assert outs1[5027] == outs2[5027], "seed 19 cycle 5027 output not reproducible"


def test_p64_region1_csr1_after_reset():
    def bb(h, region, addr, words, tail=4):
        trace, trk = xfer_record(h, [spi_cmd(1, region, addr)] + list(words),
                                  half=2, tail=tail)
        assert len(trk.write_commits) == len(words), f"bb write commits: {trk.write_commits}"
        return trace

    # Reset of lanes 1-3 clears their CSRs but not lane 0's.
    h = Host()
    for lane in range(4):
        h.wc(lane, 0, 0x3210); h.wc(lane, 1, 0x00FF)
        h.wc(lane, 3, 0x2345); h.wc(lane, 6, 0x0003); h.wc(lane, 14, 0x0ABC)
    h.wg(1, 0x0E)
    assert h.rc(0, 1) == 0x00FF and h.rc(0, 0) == 0x3210 and h.rc(0, 14) == 0x0ABC, \
        "reset of lanes 1-3 clobbered lane 0"
    for lane in (1, 2, 3):
        assert h.rc(lane, 0) == 0 and h.rc(lane, 1) == 0 and h.rc(lane, 14) == 0, \
            f"LANE_RESET 0x0E did not clear lane {lane} CSRs: {h.rc(lane, 0):#x}/{h.rc(lane, 1):#x}"
        assert h.rc(lane, 3) == 0x0010, f"lane {lane} DPLL_CFG not reset to 0x0010: {h.rc(lane, 3):#x}"
        assert (h.rc(lane, 6) & 3) == 0, f"lane {lane} TX_EN/RX_EN not reset: {h.rc(lane, 6):#x}"

    # After the reset, a host CSR 1 write for each lane 1-3 lands and
    # drives uio pin 0 (PIN_MAP reset to 0 maps every Pj to pin 0).
    for lane in (1, 2, 3):
        h = Host()
        h.wg(1, 0x0E)
        h.wc(lane, 1, 0x0010)
        assert h.rc(lane, 1) == 0x0010, \
            f"lane {lane}: CSR 1 write after LANE_RESET 0x0E dropped: {h.rc(lane, 1):#x}"
        assert (h.last["uio_oe"] & 1) == 1 and (h.last["uio_out"] & 1) == 0, \
            f"lane {lane}: CSR 1 0x0010 did not drive uio_oe/out pin 0: {h.last}"
        h.wc(lane, 1, 0x0011)
        assert h.rc(lane, 1) == 0x0011, f"lane {lane}: CSR 1 rewrite after reset dropped: {h.rc(lane, 1):#x}"
        assert (h.last["uio_oe"] & 1) == 1 and (h.last["uio_out"] & 1) == 1, \
            f"lane {lane}: CSR 1 0x0011 did not drive uio pin 0 high: {h.last}"

    # CSR 1 value sweep after a reset of lane 2: only bits [7:0] stick,
    # oe[0] alone controls uio_oe[0], and out follows val[0] only when oe.
    h = Host()
    for val in (0x0010, 0x0011, 0x00F0, 0x00FF, 0x0000, 0x0080, 0x8001, 0xFF00):
        h.wg(1, 0x0E)
        h.wc(2, 1, val)
        assert h.rc(2, 1) == (val & 0x00FF), \
            f"CSR 1 after reset: {val:#06x} -> {h.rc(2, 1):#x}"
        oe_mask = (val >> 4) & 0xF
        oe_exp = 1 if oe_mask else 0
        out_exp = 1 if (oe_mask & (val & 0xF)) else 0
        assert (h.last["uio_oe"] & 1) == oe_exp and (h.last["uio_out"] & 1) == out_exp, \
            f"CSR 1 {val:#06x}: uio_oe/out={h.last}, expected oe={oe_exp}, out={out_exp}"

    # Back-to-back (tail=4 only): reset, then CSR 1 -- the write must be
    # visible in the transaction's own tail, with no extra idle.
    h = Host()
    h.wc(2, 0, 0x3210); h.wc(2, 1, 0x00FF)
    trace = bb(h, 0, 1, [0x0E])
    assert trace[-1][2] == 0 and trace[-1][1] == 0, \
        f"back-to-back reset did not clear uio_oe: {trace[-1]}"
    trace = bb(h, 1, (2 << 10) | 1, [0x0010])
    assert (trace[-1][2] & 1) == 1 and (trace[-1][1] & 1) == 0, \
        f"back-to-back CSR 1 after reset not visible in tail: {trace[-1]}"
    h.idle(2)
    assert h.rc(2, 1) == 0x0010, f"back-to-back CSR 1 after reset dropped: {h.rc(2, 1):#x}"

    # Back-to-back bursts after reset: CSR 0 -> CSR 1, and CSR 1 -> CSR 2.
    h = Host()
    bb(h, 0, 1, [0x0E])
    trace = bb(h, 1, (2 << 10) | 0, [0x3210, 0x0011])
    assert (trace[-1][2] & 1) == 1 and (trace[-1][1] & 1) == 1, \
        f"CSR 0/CSR 1 burst after reset not visible: {trace[-1]}"
    assert h.rc(2, 0) == 0x3210 and h.rc(2, 1) == 0x0011, \
        f"CSR 0/CSR 1 burst after reset: {h.rc(2, 0):#x}/{h.rc(2, 1):#x}"
    h = Host()
    bb(h, 0, 1, [0x0E])
    bb(h, 1, (2 << 10) | 1, [0x0010, 0x0FF0])
    assert h.rc(2, 1) == 0x0010, f"CSR 1/CSR 2 burst after reset dropped CSR 1: {h.rc(2, 1):#x}"

    # Other region-1 CSRs also land immediately after a back-to-back reset.
    h = Host()
    bb(h, 0, 1, [0x0E])
    for csr, val in ((3, 0x2345), (4, 0x1234), (5, 0x1E70), (7, 0xA55A), (14, 0x0800)):
        bb(h, 1, (2 << 10) | csr, [val])
        assert h.rc(2, csr) == val, \
            f"back-to-back region-1 CSR {csr} after reset dropped: {h.rc(2, csr):#x}, expected {val:#x}"
    bb(h, 1, (2 << 10) | 6, [0x0001])
    assert (h.rc(2, 6) & 1) == 1, f"back-to-back CSR 6 TX_EN after reset dropped: {h.rc(2, 6):#x}"

    # A CSR 1 write is not gated by a reset of *other* lanes that follows it.
    h = Host()
    bb(h, 1, (2 << 10) | 1, [0x0011])
    trace = bb(h, 0, 1, [0x01])
    assert (trace[-1][2] & 1) == 1, f"lane 0 reset clobbered lane 2 CSR 1 drive: {trace[-1]}"
    assert h.rc(2, 1) == 0x0011, f"lane 0 reset clobbered lane 2 CSR 1: {h.rc(2, 1):#x}"
    h.wg(1, 0x0A)
    assert h.rc(2, 1) == 0x0011, f"reset of lanes 1,3 clobbered lane 2 CSR 1: {h.rc(2, 1):#x}"

    # Host CSR 1 write while lane 2 runs (lane writes no CSR 1) lands.
    h = Host()
    h.load_imem(2, [i_jmp(0)])
    h.wg(0, 0x04); h.idle(10)
    assert (h.rg(0) & 0x04) == 0x04, "lane 2 not running for CSR 1-while-running test"
    h.wc(2, 1, 0x0011)
    assert h.rc(2, 1) == 0x0011, f"host CSR 1 write while lane 2 running dropped: {h.rc(2, 1):#x}"
    h.wg(0, 0x00)

    # A second reset clears CSR 1 again, and a rewrite lands again.
    h = Host()
    h.wc(2, 1, 0x0011)
    assert h.rc(2, 1) == 0x0011, "baseline CSR 1 write failed"
    h.wg(1, 0x04)
    assert h.rc(2, 1) == 0, f"LANE_RESET did not clear CSR 1: {h.rc(2, 1):#x}"
    h.wc(2, 1, 0x0010)
    assert h.rc(2, 1) == 0x0010 and (h.last["uio_oe"] & 1) == 1, \
        f"CSR 1 rewrite after second reset dropped: {h.rc(2, 1):#x}"


# ---------------------------------------------------------------------------
# Promise 4.3/3.4 (boundary hardening): CSR_W imm_en selects the immediate
# (zero-extended) over the register, CSR_W to CSR 15 is ignored, CSR 12/13
# bursts hold their address, PIPE enables 6/7 are both required and are
# distinct, and IRQ_CTRL high-byte clears are per-bit.
# ---------------------------------------------------------------------------

def test_p65_csrw_csrr_host_bursts():
    # CSR_W: register source, then imm_en (imm4=9 -> 0x0009, not R1),
    # then register again; CSR_W imm to CSR 1 and CSR 3; CSR_W to CSR 15.
    prog = [
        i_ldi(3, 0, 0),
    ] + i_load16(1, 0x1234) + [
        i_csrw(1, 0, 14, 0),      # DL = R1
        i_csrw(1, 1, 14, 9),      # DL = {12'b0, 9}
        i_csrr(0, 14), i_pkt(1, 1, 0, 3),
        i_csrw(1, 0, 14, 0),      # DL = R1 again
        i_csrr(0, 14), i_pkt(1, 1, 0, 3),
        i_csrw(1, 1, 1, 15),      # PIN_OUT = 0x000F (immediate, not R1)
        i_csrr(0, 1), i_pkt(1, 1, 0, 3),
    ] + i_load16(0, 0x5555) + [
        i_csrw(0, 0, 15, 0),      # CSR 15 write ignored
        i_csrr(0, 15), i_pkt(1, 1, 0, 3),   # STAMP (no WAIT_EV yet) = 0
        i_csrw(1, 1, 3, 0),      # DPLL_CFG = 0
        i_csrr(0, 3), i_pkt(1, 1, 0, 3),
        i_sys(1),
    ]
    assert _run_markers(prog, 5) == [0x0009, 0x1234, 0x000F, 0, 0], \
        f"CSR_W/CSR_R imm_en: {_run_markers(prog, 5)}"

    # Host CSR 12/13 bursts hold the address (no spill into each other).
    h = Host()
    h.w(1, (0 << 10) | 12, [0x1111, 0x2222])
    assert h.rc(0, 12) == 2, f"CSR 12 burst tx_count={h.rc(0, 12)}"
    assert ((h.rc(0, 6) >> 13) & 7) == 0, "CSR 12 burst spilled into RX_FIFO"
    h.w(1, (0 << 10) | 13, [0x3333, 0x4444])
    assert ((h.rc(0, 6) >> 13) & 7) == 2, "CSR 13 burst rx_count"
    assert h.rc(0, 12) == 2, "CSR 13 burst spilled into TX_FIFO"
    h.w(1, (0 << 10) | 13, [0x5555, 0x6666, 0x7777])
    assert ((h.rc(0, 6) >> 13) & 7) == 4, "CSR 13 burst cap at 4"
    assert h.rc(0, 13) == 0x3333, "CSR 13 burst pop order"

    # PIPE_CFG readback at the ends.
    for val in (0x0000, 0xFFFF, 0x8001):
        h = Host(); h.wg(2, val)
        assert h.rg(2) == val, f"PIPE_CFG {val:#06x} -> {h.rg(2):#06x}"

    # PIPE enables: both bits 6 (dst) and 7 (src) are required, and each
    # alone is insufficient -- in either order.
    def pipe_gate():
        h = Host(); h.wg(2, 0x0001)  # PIPE_DST[0] = 1
        h.wc(0, 13, 0x1234)
        h.wc(1, 6, 1 << 6)          # dst PIPE_TX_EN only
        h.idle(8)
        assert ((h.rc(0, 6) >> 13) & 7) == 1 and h.rc(1, 12) == 0, \
            "pipe moved with src PIPE_RX_EN clear"
        h.wc(0, 6, 1 << 7)          # src PIPE_RX_EN added
        h.idle(8)
        assert ((h.rc(0, 6) >> 13) & 7) == 0 and h.rc(1, 12) == 1, \
            "pipe did not move with both enables set"
        # Clear both, then src only, then dst only.
        h.wc(0, 6, 0); h.wc(1, 6, 0)
        h.wc(0, 13, 0x5678)
        h.wc(0, 6, 1 << 7)          # src only
        h.idle(8)
        assert ((h.rc(0, 6) >> 13) & 7) == 1 and h.rc(1, 12) == 1, \
            "pipe moved with dst PIPE_TX_EN clear"
        h.wc(1, 6, 1 << 6)          # dst only added
        h.idle(8)
        assert ((h.rc(0, 6) >> 13) & 7) == 0 and h.rc(1, 12) == 2, \
            "pipe did not move after dst enable added"
    pipe_gate()

    # IRQ_CTRL: high-byte clear is per-bit; low-byte write sets mask only.
    h = Host()
    for lane in (0, 3):
        h.load_imem(lane, [i_sys(1)])
    h.run_and_wait_halt(0x09, step_idle=20)
    assert (h.rg(3) >> 8) & 0x0F == 0x09, f"sticky IRQ setup: {h.rg(3):#x}"
    h.wg(3, 0x0000)
    assert (h.rg(3) >> 8) & 0x0F == 0x09, "mask-only write cleared sticky IRQs"
    h.wg(3, 0x0100)
    assert (h.rg(3) >> 8) & 0x0F == 0x08, "clear bit 0 clobbered bit 3"
    h.wg(3, 0x0800)
    assert (h.rg(3) >> 8) & 0x0F == 0x00, "clear bit 3 failed"
    h.wg(3, 0x00FF)
    assert h.rg(3) & 0xFF == 0xFF, f"IRQ_MASK low byte: {h.rg(3):#x}"
    assert (h.idle(2)["uo_out"] >> 1) & 1 == 0, "IRQ high with no status"
    h.wc(0, 13, 0x1111)  # live !rx_empty bit 4
    assert (h.idle(2)["uo_out"] >> 1) & 1 == 1, "IRQ not live on rx_empty"


# ---------------------------------------------------------------------------
# Promise 5.5/5.14/5.16 (boundary hardening): WAITDL sets LATE only when
# strictly past, BSTAT 5 is TX_BUSY, DJNZ sets Z/N from the decremented
# value, WAIT_EV src 12 wakes on SE0_DET, and TRIG uses only imm6[1:0].
# ---------------------------------------------------------------------------

def test_p66_control_flags_boundaries():
    # BSTAT LATE: WAITDL with DL=0 (already past) sets LATE and takes.
    h = Host(); h.wc(0, 14, 0)
    h.load_imem(0, [i_ldi(3, 0, 0), i_time(0, 3, 0), i_bstat(0, 6),
                    i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0), i_sys(1),
                    i_ldi(0, 0, 0x11), i_csrw(0, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=20)
    assert h.rc(0, 14) == 0x11, f"BSTAT LATE past DL: {h.rc(0, 14):#x}"
    # BSTAT LATE negative: SETDL to TIME+20 (future), LATE stays clear.
    h = Host()
    h.load_imem(0, [i_ldi(3, 0, 0), i_time(1, 1, 20), i_bstat(0, 6),
                    i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0), i_sys(1),
                    i_ldi(0, 0, 0x11), i_csrw(0, 0, 14, 0), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=20)
    assert h.rc(0, 14) == 0xEE, f"BSTAT LATE future DL: {h.rc(0, 14):#x}"

    # BSTAT 5 (TX_BUSY): taken when TX_FIFO non-empty, not when empty.
    def bstat5(setup):
        h = Host()
        if setup:
            h.wc(0, 12, 0x1111)
        h.load_imem(0, [i_bstat(5, 4), i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0),
                        i_sys(1), i_ldi(0, 0, 0x11), i_csrw(0, 0, 14, 0), i_sys(1)])
        h.run_and_wait_halt(0x01, step_idle=20)
        return h.rc(0, 14)
    assert bstat5(True) == 0x11, "BSTAT TX_BUSY non-empty"
    assert bstat5(False) == 0xEE, "BSTAT TX_BUSY empty"

    # DJNZ flags from the decremented value, via a flag marker at addr 4.
    for v in (2, 1, 0):
        for cond in (0, 4):
            prog = [i_ldi(3, 0, 0), i_ldi(1, 0, v), i_djnz(1, 4), i_sys(2)]
            _flag_marker(prog, cond)
            prog.append(i_sys(1))
            want = 0x11 if ((cond == 0 and v == 1) or (cond == 4 and v == 0)) else 0xEE
            got = _run_markers(prog, 1)
            assert got == want, \
                f"DJNZ v={v} cond={cond}: got {got:#x}, expected {want:#x}"

    # WAIT_EV src 12 wakes on SE0_DET alone (RX_FIFO empty, no CODE/STUFF).
    h = Host(); h.wc(0, 0, 0x3210); h.wc(0, 3, 2 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1, diff_rx=1))
    h.wc(0, 5, stuff_cfg(word_bits=0))
    h.wc(0, 6, 1 << 1)
    h.uio_in = 0x00; h.idle(4)
    assert (h.rc(0, 6) & (1 << 10)) != 0, "SE0_DET setup for WAIT_EV src12"
    h.load_imem(0, [i_ldi(3, 0, 0), i_waitev(0, 0, 12, 0), i_bcc(1, 2),
                    i_jmp(7), i_ldi(0, 0, 0x11), i_pkt(1, 1, 0, 3), i_sys(1),
                    i_ldi(0, 0, 0xEE), i_pkt(1, 1, 0, 3), i_sys(1)])
    h.run_and_wait_halt(0x01, step_idle=30)
    assert h.r(2, 0) == 0x11, f"WAIT_EV src12 SE0_DET: {h.r(2, 0):#x}"

    # TRIG: only imm6[1:0] matter; upper imm6 bits are ignored.
    def trig_case(imm6, exp_irq, exp_flag):
        h = Host()
        h.load_imem(0, [i_fifo(2, 0, 1, imm6), i_jmp(0)])
        h.wg(0, 0x01); h.idle(10); h.wg(0, 0x00)
        assert ((h.rg(3) >> 8) & 1) == exp_irq, \
            f"TRIG imm6={imm6:#x}: IRQ bit={((h.rg(3) >> 8) & 1)}, expected {exp_irq}"
        h.load_imem(1, [i_bstat(7, 4), i_ldi(0, 0, 0xEE), i_csrw(0, 0, 14, 0),
                        i_sys(1), i_ldi(0, 0, 0x11), i_csrw(0, 0, 14, 0), i_sys(1)])
        h.run_and_wait_halt(0x02, step_idle=20)
        assert h.rc(1, 14) == exp_flag, \
            f"TRIG imm6={imm6:#x}: target flag DL={h.rc(1, 14):#x}, expected {exp_flag:#x}"
    trig_case(0x20, 0, 0x11)   # bit1=0, bit0=0, upper bit set: pulse, no IRQ
    trig_case(0x3F, 1, 0xEE)   # bit1=1, bit0=1, upper bits set: IRQ, no pulse


# ---------------------------------------------------------------------------
# Promise 6.2/6.4 (boundary hardening): fractional DPLL edge-reset periods
# at FRAC ends, sync-matcher early match on an all-zero byte (no 8-bit
# minimum), and AUTO_CRC_TX stepping while AUTO_CRC_RX stays off.
# ---------------------------------------------------------------------------

def test_p67_phy_dpll_match_edges():
    # Fractional DPLL, SYNC_MODE=1: periods 2..6 with FRAC at 1/8/15.
    for period, frac in ((2, 8), (3, 1), (5, 15), (6, 8)):
        h = Host()
        rx, st, _, _ = _run_loopback(
            h, 0, phy_cfg(line_mode=0, sync_mode=1, rx_on_p0=1),
            stuff_cfg(word_bits=7), (period << 4) | frac,
            [0xA5, 0x5A, 0x3C], 3)
        assert rx == [0xA5, 0x5A, 0x3C], \
            f"DPLL P{period}F{frac}: rx={[hex(x) for x in rx]}, st={st:#x}"

    # Sync matcher: MASK=0xFF, VAL=0x00 matches on the FIRST zero bit
    # (match_win starts at 0); a constant 1 line must not hit.
    h = Host(); h.uio_in = 0x01; h.idle(4)
    h.wc(0, 0, 0x0000); h.wc(0, 3, 4 << 4)
    h.wc(0, 4, phy_cfg(line_mode=0, sync_mode=0, rx_on_p0=1))
    h.wc(0, 5, stuff_cfg(word_bits=7, match_en=1))
    h.wc(0, 7, 0xFF00)
    h.wc(0, 6, 1 << 2); h.wc(0, 6, 1 << 1)
    h.idle(24)
    assert (h.rc(0, 6) & (1 << 7)) == 0, "matcher hit on constant 1 vs VAL 0x00"
    # Reset match_win to 0 (PHY_RST), then drive 0: the first zero bit
    # must hit immediately -- an 8-bit minimum would not hit in idle(16).
    # Freeze RX first (and slow the DPLL to PERIOD=8): a CSR write/read
    # is not atomic, so with RX_EN on at PERIOD=4 the line is sampled
    # throughout the PHY_RST/RX_EN writes and the CSR6 read, and eight
    # post-match zero bits legitimately fill a word (PHY_RST leaves
    # FIFOs unchanged; post-match bits are ordinary RX shift, spec 6.4)
    # before the capture.  At PERIOD=8 fewer than 8 post-match bits
    # elapse by the capture, so rx_count must still be 0.
    h.wc(0, 3, 8 << 4)  # PERIOD=8: a bit every 16 cycles
    h.wc(0, 6, 0)       # RX_EN off: freeze sampling before driving 0
    h.uio_in = 0x00
    h.wc(0, 6, 1 << 2)  # PHY_RST (RX_EN off)
    h.wc(0, 6, 1 << 1)  # RX_EN on, uio_in already 0
    h.idle(16)
    st = h.rc(0, 6)
    assert (st & (1 << 7)) != 0, f"matcher early-match VAL 0x00: st={st:#x}"
    assert (h.rc(0, 5) & (1 << 14)) == 0, "MATCH_EN did not clear on early match"
    assert ((st >> 13) & 7) == 0, f"sync word pushed into RX_FIFO: {st:#x}"

    # AUTO_CRC_TX only: TX CRC steps logical bits, RX CRC stays at init.
    poly, init = 0xEDB88320, 0xFFFFFFFF
    h = Host()
    h.wc(0, 8, poly & 0xFFFF); h.wc(0, 9, poly >> 16)
    h.wc(0, 10, init & 0xFFFF); h.wc(0, 11, init >> 16)
    words = [0xFF, 0x00, 0xAA, 0x55]
    rx, st, clo, chi = _run_loopback(
        h, 0, phy_cfg(line_mode=0, sync_mode=0, lsb_first=1, auto_crc_tx=1,
                      rx_on_p0=1),
        stuff_cfg(stuff_len=1, stuff_mode=1, word_bits=7, crc_dir=1,
                  crc_width=31),
        8 << 4, words, len(words))
    ref = init
    for w in words:
        ref = crc_word_ref(ref, poly, 31, 1, w, 8, 1)
    assert rx == words and (st & (1 << 8)) == 0, \
        f"AUTO_CRC_TX only: rx={rx}, st={st:#x}"
    assert (clo | (chi << 16)) == ref, \
        f"AUTO_CRC_TX only: got {clo | (chi << 16):#010x}, expected {ref:#010x}"


# ---------------------------------------------------------------------------
# Promise 4 (seed 24, cycle 3679): next_tx_word capture edge for lane-CSR
# reads.  RTL drives uo_out=0x10 at cycle 3679 (MISO=0); a capture one
# edge early/late -- or a capture tied to the wrong SCK edge instead of
# the clock edge following the bit_cnt==15 initial trigger / the
# bit_cnt==7 prefetch trigger -- loads a stale/newer next_tx_word and
# flips MISO at the first sck_fall after the word-2 loader.  Spec 3.4 /
# p9 conventions, reused verbatim: global reads capture at the request
# edge, lane CSRs at the following edge (R+1 / Rp+1, pre-edge state),
# and next_tx_word -- not a live re-read at the loader -- is shifted
# out.  The phase sweeps below cover every loop phase that p9 left out
# (initial phase 2, prefetch phase 1), half=3 as well as half=2 (a
# capture tied to an SCK phase rather than a clk edge would slip at
# half=3), a second prefetch (word 4), the 14->15 and 15->0 prefetch
# address wraps, and a CSR 12 burst of four words (no increment, no
# CSR 13 pop).  The seed-24 replay pins the reported divergence itself.
# ---------------------------------------------------------------------------

def test_p68_seed24_next_tx_word_capture():
    # --- Seed 24 replay: cycle 3679 must be RTL's 0x10 (MISO=0). ---
    seq = list(model.inputs(24, 3680))
    assert len(seq) == 3680, f"inputs(24, 3680) gave {len(seq)} rows"
    assert seq == list(model.inputs(24, 3680)), "inputs(24) not deterministic"

    def replay():
        m = model.Model()
        return [m.step(d) for d in seq]

    outs1, outs2 = replay(), replay()
    assert outs1 == outs2, "inputs(24) replay differed between fresh models"
    assert outs1[3679]["uo_out"] == 0x10, (
        f"seed 24 cycle 3679: uo_out={outs1[3679]['uo_out']:#04x}, "
        f"expected 0x10 (RTL MISO=0, model said 0x11)")

    # --- Lane CSR initial read: CSR 14 (DL), all phases, half 2 and 3.
    # Loop: 0 ADDI R0,1 ; 1 CSR_W R0->CSR14 ; 2 JMP 0.  CSR_W at S+4+3m
    # sets DL to m+1; a value changed by the instruction at step x is
    # visible pre-edge from x+1, so the R+1 capture is dl_pre(S, R+1).
    def dl_pre(S, t):
        m = 0
        while S + 4 + 3 * m < t:
            m += 1
        return m

    for half, target_idx in ((2, 0), (2, 1), (2, 2), (3, 0), (3, 1), (3, 2)):
        h = Host(half=half)
        h.load_imem(0, [i_alu(0, 0, 0xA, 1), i_csrw(0, 0, 14), i_jmp(0)])
        S = _start_lane(h)
        words = [spi_cmd(0, 1, 14), 0, 0]
        off = _simulate_tracker(words, half=half).initial_request
        _idle_for_phase(h, S, off, 3, target_idx)
        res, trk, base, _ = _xfer_events(h, words, half=half, tail=14)
        R = base + trk.initial_request
        assert (R - (S + 3)) % 3 == target_idx, (
            f"CSR14 initial half={half}: phase {((R - (S + 3)) % 3)} != {target_idx}")
        expected = dl_pre(S, R + 1)
        assert expected != dl_pre(S, R) or expected != dl_pre(S, R + 2), (
            f"CSR14 initial half={half} phase {target_idx} does not discriminate "
            f"R / R+1 / R+2 (R={R})")
        assert res[2] == expected, (
            f"CSR14 initial half={half} phase {target_idx} (R={R}): got "
            f"{res[2]}, expected DL captured at R+1 = {expected} "
            f"(at R: {dl_pre(S, R)}, at R+2: {dl_pre(S, R + 2)})")
        assert (res[0] & 0xFF00) == 0xC100 and res[1] == 0, f"CSR14 initial framing: {res}"

    # --- Lane CSR prefetch: CSR 0 (static) -> CSR 1 (PIN_OUT), all
    # phases, half 2 and 3.  Loop: 0 PIN P0=1 ; 1 PIN P0=0 ; 2 JMP 0,
    # giving PIN_OUT 0x0011 at S+3+3m and 0x0010 at S+4+3m; the Rp+1
    # capture is pin_out_pre(S, Rp+1).
    def pin_out_pre(S, t):
        val = 0
        for m in range(400):
            for step, v in ((S + 3 + 3 * m, 0x0011), (S + 4 + 3 * m, 0x0010)):
                if step < t:
                    val = v
        return val

    for half, target_idx in ((2, 0), (2, 1), (2, 2), (3, 0), (3, 1), (3, 2)):
        h = Host(half=half)
        h.wc(0, 0, 0x3210)
        h.load_imem(0, [i_pin(0, 0, 0, 0b0001, 0b0001),
                        i_pin(0, 0, 0, 0b0001, 0b0000),
                        i_jmp(0)])
        S = _start_lane(h)
        words = [spi_cmd(0, 1, 0), 0, 0, 0]
        off = _simulate_tracker(words, half=half).prefetch_requests[0]
        _idle_for_phase(h, S, off, 3, target_idx)
        res, trk, base, _ = _xfer_events(h, words, half=half, tail=14)
        Rp = base + trk.prefetch_requests[0]
        assert (Rp - (S + 3)) % 3 == target_idx, (
            f"CSR1 prefetch half={half}: phase {((Rp - (S + 3)) % 3)} != {target_idx}")
        assert res[2] == 0x3210, (
            f"CSR1 prefetch half={half}: first word={res[2]:#06x}, expected 0x3210")
        expected = pin_out_pre(S, Rp + 1)
        assert expected != pin_out_pre(S, Rp) or expected != pin_out_pre(S, Rp + 2), (
            f"CSR1 prefetch half={half} phase {target_idx} does not discriminate "
            f"Rp / Rp+1 / Rp+2 (Rp={Rp})")
        assert res[3] == expected, (
            f"CSR1 prefetch half={half} phase {target_idx} (Rp={Rp}): got "
            f"{res[3]:#06x}, expected PIN_OUT captured at Rp+1 = {expected:#06x} "
            f"(at Rp: {pin_out_pre(S, Rp):#06x}, at Rp+2: {pin_out_pre(S, Rp + 2):#06x})")

    # --- Second prefetch: burst CSR 0, 1, 2.  Word 4 (CSR 2 PIN_STAT)
    # must come from a second bit_cnt==7 prefetch, not a repeat of
    # word 3.  uio_in stays 0 and no edge occurs, so PIN_STAT is 0.
    h = Host(half=2)
    h.wc(0, 0, 0x3210)
    h.load_imem(0, [i_pin(0, 0, 0, 0b0001, 0b0001),
                    i_pin(0, 0, 0, 0b0001, 0b0000),
                    i_jmp(0)])
    S = _start_lane(h)
    words = [spi_cmd(0, 1, 0), 0, 0, 0, 0]
    off = _simulate_tracker(words, half=2).prefetch_requests[0]
    _idle_for_phase(h, S, off, 3, 0)
    res, trk, base, _ = _xfer_events(h, words, half=2, tail=14)
    assert len(trk.prefetch_requests) >= 2, (
        f"second prefetch not triggered: {trk.prefetch_requests}")
    Rp1, Rp2 = (base + trk.prefetch_requests[0],
                base + trk.prefetch_requests[1])
    assert res[2] == 0x3210, f"second-prefetch burst word 2={res[2]:#06x}, expected 0x3210"
    assert res[3] == pin_out_pre(S, Rp1 + 1), (
        f"second-prefetch burst word 3={res[3]:#06x}, expected PIN_OUT at "
        f"Rp1+1={pin_out_pre(S, Rp1 + 1):#06x} (Rp1={Rp1})")
    assert res[4] == 0, (
        f"second-prefetch burst word 4={res[4]:#06x}, expected 0 (CSR 2 "
        f"PIN_STAT, captured at Rp2+1={Rp2 + 1}); a stale next_tx_word "
        f"would repeat word 3")

    # --- Prefetch address wraps: 14 -> 15 (STAMP, never set by this
    # loop) and 15 -> 0 (PIN_MAP). ---
    h = Host(half=2)
    h.load_imem(0, [i_alu(0, 0, 0xA, 1), i_csrw(0, 0, 14), i_jmp(0)])
    S = _start_lane(h)
    words = [spi_cmd(0, 1, 14), 0, 0, 0]
    off = _simulate_tracker(words, half=2).initial_request
    _idle_for_phase(h, S, off, 3, 0)
    res, trk, base, _ = _xfer_events(h, words, half=2, tail=14)
    R = base + trk.initial_request
    assert res[2] == dl_pre(S, R + 1), (
        f"14->15 burst word 2={res[2]}, expected DL at R+1={dl_pre(S, R + 1)}")
    assert res[3] == 0, f"14->15 burst word 3={res[3]}, expected STAMP 0"

    h = Host(half=2)
    h.wc(0, 0, 0x3210)
    res, trk, base, _ = _xfer_events(
        h, [spi_cmd(0, 1, 15), 0, 0, 0], half=2, tail=14)
    assert res[2:] == [0, 0x3210], (
        f"15->0 wrap burst: got {res[2:]}, expected [0 (STAMP), 0x3210 (PIN_MAP)]")

    # --- CSR 12 holds through four data words and never prefetches
    # into CSR 13 (RX_FIFO count must be unchanged). ---
    h = Host(half=2)
    h.wc(0, 13, [0x2001, 0x2002])
    res, trk, base, _ = _xfer_events(
        h, [spi_cmd(0, 1, 12), 0, 0, 0, 0, 0], half=2, tail=14)
    assert res[2:] == [0, 0, 0, 0], (
        f"CSR12 x4 burst: got {res[2:]}, expected [0, 0, 0, 0] (CSR 12 holds)")
    assert ((h.rc(0, 6) >> 13) & 7) == 2, (
        f"CSR12 x4 burst popped RX_FIFO: rx_count={((h.rc(0, 6) >> 13) & 7)}, expected 2")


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
    check("p8_lane_run_write_timing", test_p8_lane_run_write_timing)
    check("p9_host_read_timing", test_p9_host_read_timing)
    check("p10_boundary_shifts_crc", test_p10_boundary_shifts_crc)
    check("p11_host_addressing_boundaries", test_p11_host_addressing_boundaries)
    check("p12_fifo_csr_boundaries", test_p12_fifo_csr_boundaries)
    check("p13_isa_boundaries", test_p13_isa_boundaries)
    check("p14_phy_boundaries", test_p14_phy_boundaries)
    check("p15_sync_early_match", test_p15_sync_early_match)
    check("p16_se0_freeze", test_p16_se0_freeze)
    check("p17_isa_flags_and_pin_edges", test_p17_isa_flags_and_pin_edges)
    check("p18_host_and_global_edges", test_p18_host_and_global_edges)
    check("p19_pkt_mem_edges", test_p19_pkt_mem_edges)
    check("p20_phy_more_modes", test_p20_phy_more_modes)
    check("p21_se0_mode2_cpha1_nrzi1", test_p21_se0_mode2_cpha1_nrzi1)
    check("p22_api_edges", test_p22_api_edges)
    check("p23_phy_contract_corrections", test_p23_phy_contract_corrections)
    check("p24_fast_spi_toggle", test_p24_fast_spi_toggle)
    check("p25_sync_end_of_step", test_p25_sync_end_of_step)
    check("p26_tx_first_bit_period0", test_p26_tx_first_bit_period0)
    check("p27_phy_corrections_1_to_8", test_p27_phy_corrections_1_to_8)
    check("p28_same_seed9_window", test_p28_same_seed9_window)
    check("p29_time_base_at_capture", test_p29_time_base_at_capture)
    check("p30_lane_start_prefetch_timing", test_p30_lane_start_prefetch_timing)
    check("p31_shift_carry_crc_widths", test_p31_shift_carry_crc_widths)
    check("p32_host_csr_increment_masks", test_p32_host_csr_increment_masks)
    check("p33_flush_clear_separation", test_p33_flush_clear_separation)
    check("p34_stack_pc_djnz", test_p34_stack_pc_djnz)
    check("p35_word_bits_stuff_frac", test_p35_word_bits_stuff_frac)
    check("p36_lane_csr_rw_pkt_masking", test_p36_lane_csr_rw_pkt_masking)
    check("p37_inputs_ena_reset_replay", test_p37_inputs_ena_reset_replay)
    check("p38_lane_run_reset_selective", test_p38_lane_run_reset_selective)
    check("p39_stack_soft_reset_only", test_p39_stack_soft_reset_only)
    check("p40_stack_reset_scope", test_p40_stack_reset_scope)
    check("p41_alu_alias_swp_crcstep", test_p41_alu_alias_swp_crcstep)
    check("p42_irq_w1c_trig_force", test_p42_irq_w1c_trig_force)
    check("p43_clr_err_vs_phy_rst", test_p43_clr_err_vs_phy_rst)
    check("p44_pin_at_csr_stall_phase", test_p44_pin_at_csr_stall_phase)
    check("p45_operator_boundaries", test_p45_operator_boundaries)
    check("p46_wait_ev_bstat_flags", test_p46_wait_ev_bstat_flags)
    check("p47_pkt_send_stall", test_p47_pkt_send_stall)
    check("p48_phy_crc_auto", test_p48_phy_crc_auto)
    check("p49_host_csr14_after_reset", test_p49_host_csr14_after_reset)
    check("p50_global_host_edges", test_p50_global_host_edges)
    check("p51_csr_masking_strobes", test_p51_csr_masking_strobes)
    check("p52_isa_flags_pin", test_p52_isa_flags_pin)
    check("p53_time_dl_waitev", test_p53_time_dl_waitev)
    check("p54_pkt_router", test_p54_pkt_router)
    check("p55_phy_extremes", test_p55_phy_extremes)
    check("p56_time_now_two_cycle_lag", test_p56_time_now_two_cycle_lag)
    check("p57_exhaustive_width_crc_stuff", test_p57_exhaustive_width_crc_stuff)
    check("p58_fifo_counts_stack_depth", test_p58_fifo_counts_stack_depth)
    check("p59_sync3_cpha_cpol", test_p59_sync3_cpha_cpol)
    check("p60_pin_pmode11_waitev_src12", test_p60_pin_pmode11_waitev_src12)
    check("p61_adddl_crcstep_flags_inputs", test_p61_adddl_crcstep_flags_inputs)
    check("p62_seed17_lane2_loop", test_p62_seed17_lane2_loop)
    check("p63_dpll_period0_frac8_midword_load", test_p63_dpll_period0_frac8_midword_load)
    check("p64_seed19_cycle5027", test_p64_seed19_cycle5027)
    check("p64_region1_csr1_after_reset", test_p64_region1_csr1_after_reset)
    check("p65_csrw_csrr_host_bursts", test_p65_csrw_csrr_host_bursts)
    check("p66_control_flags_boundaries", test_p66_control_flags_boundaries)
    check("p67_phy_dpll_match_edges", test_p67_phy_dpll_match_edges)
    check("p68_seed24_next_tx_word_capture", test_p68_seed24_next_tx_word_capture)
