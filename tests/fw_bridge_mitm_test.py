"""Tests for fw/bridge_mitm.s -- four-lane UART bridge + two pin sniffers.

One function per numbered promise of contracts/fw_bridge_mitm.md.  Each prints
exactly one line, ``PASS <promise>`` or ``FAIL <what was wrong>``, and catches
every exception so the remaining promises still run.  All randomness uses fixed
seeds.  The firmware is loaded the way the contract says a host loads it: the
complete assembled image into every lane, started at PC 0/128/256/384 with
start_lanes(0xF), after writing PKT[0]=N, PKT[1]=S, PKT[2]=DPLL_CFG and the
trailing guard words.
"""
import os
import random
import sys

if "sw" not in sys.path and os.path.isdir("sw"):
    sys.path.insert(0, "sw")

from assembler import CSR_NAMES, assemble, disassemble
from loader import (
    GLOBAL_IRQ_CTRL,
    GLOBAL_LANE_RUN,
    GLOBAL_TIME_NOW,
    ChronosDriver,
    run_spi_on_step,
)

try:
    from chip_board import Chip
except Exception:  # quick engine without a board: board promises fail cleanly
    Chip = None

SYS_CLK_HZ = 60_000_000
DPLL_1M = 0x01E0       # PERIOD=30, FRAC=0   -> 60 cycles/bit   = 1 Mbaud @ 60 MHz
DPLL_115200 = 0x1047   # PERIOD=260, FRAC=7  -> ~520.875 cycles/bit ~= 115200 baud

FW_PATH = "fw/bridge_mitm.s"
GUARD = 0xDEAD

# Host pin idle levels: ui_in[0]=CS_N high; uio[0]=UART RX idle high, uio[1..3] low.
UI_IN_IDLE = 0x01
UIO_IN_IDLE = 0x01

CSR_PIN_MAP = CSR_NAMES["PIN_MAP"]
CSR_PIN_OUT = CSR_NAMES["PIN_OUT"]
CSR_DPLL_CFG = CSR_NAMES["DPLL_CFG"]
CSR_PHY_CFG = CSR_NAMES["PHY_CFG"]
CSR_STUFF_CFG = CSR_NAMES["STUFF_CFG"]
CSR_PHY_CTRL = CSR_NAMES["PHY_CTRL"]

PIN_MAPS = [0x0000, 0x0001, 0x0002, 0x0003]   # lane k -> P0 = uio[k]
LANE1_PIN_OUT = 0x0011                        # lane 1 idles high, P0 driven
LANE0_PHY_CFG = 0x40A0                        # NRZ, edge-reset CDR, LSB-first, RX on P0
LANE1_PHY_CFG = 0x0080                        # NRZ, free-run, LSB-first, TX on P0
STUFF_CFG = 0x0090                            # 10-bit frames
ENTRY_PCS = [0, 128, 256, 384]


# --------------------------------------------------------------------------- #
# harness helpers
# --------------------------------------------------------------------------- #

def load_image():
    with open(FW_PATH, "r", encoding="utf-8") as f:
        return assemble(f.read())


def bit_cycles(dpll_cfg):
    """Chip bit period in cycles implied by DPLL_CFG (two half-bit phases)."""
    period = (dpll_cfg >> 4) & 0xFFF
    if period == 0:
        period = 1
    frac = dpll_cfg & 0xF
    return 2.0 * (period + frac / 16.0)


def new_chip_and_driver(half_period=4):
    if Chip is None:
        raise RuntimeError("chip_board is not available in this environment")
    chip = Chip()
    chip.reset(ui_in=UI_IN_IDLE, uio_in=UIO_IN_IDLE)
    chip.step(4)

    def step_fn(ui_in, uio_in):
        chip.set(ui_in=ui_in, uio_in=uio_in)
        chip.step(1)
        # Sample HOST_MISO only while cs_n=0 and sck=1.  A burst read prefetches
        # addr+1 and can drive an unknown bit onto MISO while sck=0 afterwards.
        miso = chip.bit("uo_out[0]") if (ui_in & 0x3) == 0x2 else 0
        return (miso, 0, 0)

    def xfer(tx_words):
        # uio_in is held at the idle level during every SPI transfer, so no SPI
        # transaction may overlap a UART frame or a sniff pulse on uio_in.
        return run_spi_on_step(step_fn, tx_words, half_period=half_period,
                               ui_hi=0, uio_in=UIO_IN_IDLE)

    return chip, ChronosDriver(xfer)


class Pins:
    """Raw control of the chip input pins while no SPI transfer is running."""

    def __init__(self, chip, uio=UIO_IN_IDLE, ui=UI_IN_IDLE):
        self.chip = chip
        self.uio = uio
        self.ui = ui
        chip.set(ui_in=ui, uio_in=uio)

    @property
    def cycle(self):
        return self.chip.cycle

    def set_bit(self, bit, level):
        self.uio = (self.uio & ~(1 << bit)) | ((level & 1) << bit)
        self.chip.set(uio_in=self.uio)

    def step(self, n):
        if n > 0:
            self.chip.step(n)


def send_uart_frame(pins, byte, bc, bit=0):
    """Drive one 8N1 frame (start=0, data LSB-first, stop=1) on uio bit `bit`."""
    values = [0] + [(byte >> k) & 1 for k in range(8)] + [1]
    start = pins.cycle
    for idx, v in enumerate(values, start=1):
        pins.set_bit(bit, v)
        target = start + round(idx * bc)
        pins.step(target - pins.cycle)
    pins.set_bit(bit, 1)  # line back to idle high


def all_halted(status):
    """LANE_RUN read: [15:12]rx_not_empty [11:8]tx_busy [7:4]halted_inst [3:0]lane_run."""
    return ((status >> 4) & 0xF) == 0xF and (status & 0xF) == 0


def run_scenario(words, dpll_cfg, n, s, uart_bytes, sniff2, sniff3,
                 interleave=False, sniff_high=250, sniff_low=250, settle=600):
    """Run the full four-lane scenario on a fresh chip and collect observations.

    uart_bytes: 8N1 frames driven on uio[0] (may be longer than n=PKT[0]).
    sniff2/sniff3: number of rising edges driven on uio[2]/uio[3].
    """
    chip, drv = new_chip_and_driver()
    c0 = chip.cycle

    # Load the complete image into every lane, started at the four entries.
    for lane in range(4):
        drv.load_lane(lane, words, start_pc=ENTRY_PCS[lane])
    # Pin map per the loading contract; lane 1 idles high.
    for lane in range(4):
        drv.write_csr(lane, CSR_PIN_MAP, PIN_MAPS[lane])
    drv.write_csr(1, CSR_PIN_OUT, LANE1_PIN_OUT)
    drv.configure_irq(0xF, clear_sw_mask=0xF)
    # Packet parameters plus the trailing guard words (PKT[3] is an extra guard
    # so that reading PKT[0..2] never prefetches uninitialised SRAM).
    drv.write_pkt(0, [n, s, dpll_cfg, GUARD])
    drv.write_pkt(16 + n, [GUARD])
    drv.write_pkt(32 + 2 * s, [GUARD])
    drv.write_pkt(64 + 2 * s, [GUARD])
    idle1 = (chip.bit("uio_out[1]"), chip.bit("uio_oe[1]"))

    drv.start_lanes(0xF)
    c_start = chip.cycle
    pins = Pins(chip)
    chip.step(settle)  # lanes configure CSRs and reach their wait states

    bc = bit_cycles(dpll_cfg)
    baud = int(round(SYS_CLK_HZ / bc))
    u = chip.uart(tx="uio[1]", baud=baud)  # external partner: decodes the chip TX
    edge_cycles = {2: [], 3: []}

    # Traffic schedule: UART frames on uio[0], rising edges on uio[2]/uio[3].
    streams = [
        [("u", b) for b in uart_bytes],
        [("s", 2)] * sniff2,
        [("s", 3)] * sniff3,
    ]
    if interleave:
        acts = []
        while any(streams):
            for st in streams:
                if st:
                    acts.append(st.pop(0))
    else:
        acts = [a for st in streams for a in st]
    for act in acts:
        if act[0] == "u":
            send_uart_frame(pins, act[1], bc)
            pins.step(int(round(bc)) + 16)  # inter-frame gap, line idle high
        else:
            bit = act[1]
            edge_cycles[bit].append(pins.cycle)
            pins.set_bit(bit, 1)
            pins.step(sniff_high)
            pins.set_bit(bit, 0)
            pins.step(sniff_low)
    # Everything back to idle; from here on SPI transfers are safe again.
    pins.set_bit(0, 1)
    pins.set_bit(2, 0)
    pins.set_bit(3, 0)

    # Let the lanes finish (lane 1 may still be shifting the last frame).
    frame_cycles = int(round(10 * bc))
    chip.step(frame_cycles + 400)
    if n > 0:
        u.wait(n, most=50000)  # external partner must decode the n forwarded bytes

    # Poll until all four lanes have halted (bounded).
    poll_max = 6 * frame_cycles + 30000
    poll_gap = max(100, int(bc))
    t_poll0 = chip.cycle
    status = drv.read_global(GLOBAL_LANE_RUN)
    while not all_halted(status) and (chip.cycle - t_poll0) < poll_max:
        chip.step(poll_gap)
        status = drv.read_global(GLOBAL_LANE_RUN)
    c_halt = chip.cycle

    # ---- readback (CS is high after every driver call, so ports are known) ----
    obs = {"status": status}
    obs["irq_ctrl"] = drv.read_global(GLOBAL_IRQ_CTRL)
    c_before = chip.cycle
    obs["time_now"] = drv.read_global(GLOBAL_TIME_NOW)
    obs["c_time_read"] = (c_before, chip.cycle)
    obs["pkt_head"] = drv.read_pkt(0, 3)
    obs["bytes"] = drv.read_pkt(16, n) if n else []
    obs["guard_bytes"] = drv.read_pkt(16 + n, 1)[0]
    obs["log2"] = drv.read_pkt(32, 2 * s) if s else []
    obs["guard2"] = drv.read_pkt(32 + 2 * s, 1)[0]
    obs["log3"] = drv.read_pkt(64, 2 * s) if s else []
    obs["guard3"] = drv.read_pkt(64 + 2 * s, 1)[0]
    obs["csr"] = {}
    for lane in range(4):
        for csr in (CSR_PIN_MAP, CSR_PIN_OUT, CSR_DPLL_CFG,
                    CSR_PHY_CFG, CSR_STUFF_CFG, CSR_PHY_CTRL):
            obs["csr"][(lane, csr)] = drv.read_csr(lane, csr)
    # No output may be unknown while the host reads (CS_N is high here).
    obs["ports"] = (chip.uo_out, chip.uio_out, chip.uio_oe)
    obs["bit_uio_out1"] = chip.bit("uio_out[1]")
    obs["bit_uio_oe1"] = chip.bit("uio_oe[1]")
    obs["bit_irq"] = chip.bit("uo_out[1]")
    obs["uart_data"] = list(u.data)
    obs["edge_cycles"] = edge_cycles
    obs["idle1"] = idle1
    obs["cycles"] = {"c0": c0, "start": c_start, "halt": c_halt, "end": chip.cycle}
    return obs


def _csr_is(obs, lane, csr, want, tag, what):
    got = obs["csr"][(lane, csr)]
    if got != want:
        raise AssertionError(f"{tag} lane{lane} {what}=0x{got:04x}, expected 0x{want:04x}")


def _check_lane0(obs, dpll_cfg, n, s, data, tag):
    _csr_is(obs, 0, CSR_PIN_MAP, 0x0000, tag, "PIN_MAP")
    _csr_is(obs, 0, CSR_DPLL_CFG, dpll_cfg, tag, "DPLL_CFG")
    _csr_is(obs, 0, CSR_PHY_CFG, LANE0_PHY_CFG, tag, "PHY_CFG")
    _csr_is(obs, 0, CSR_STUFF_CFG, STUFF_CFG, tag, "STUFF_CFG")
    if obs["pkt_head"] != [n, s, dpll_cfg]:
        raise AssertionError(f"{tag} PKT[0..2]={obs['pkt_head']}, expected {[n, s, dpll_cfg]}")
    got = [w & 0xFF for w in obs["bytes"]]
    if got != list(data[:n]):
        raise AssertionError(f"{tag} PKT[16..] bytes={got}, expected {list(data[:n])}")
    if obs["guard_bytes"] != GUARD:
        raise AssertionError(f"{tag} guard PKT[{16 + n}]=0x{obs['guard_bytes']:04x}, expected 0x{GUARD:04x}")
    status = obs["status"]
    if (status >> 4) & 1 != 1 or status & 1 != 0:
        raise AssertionError(f"{tag} lane 0 not halted: LANE_RUN=0x{status:04x}")
    phy = obs["csr"][(0, CSR_PHY_CTRL)]
    if phy & 0x3:
        raise AssertionError(f"{tag} lane 0 PHY_CTRL=0x{phy:04x} after halt: TX_EN/RX_EN must be 0")


def _check_lane1(obs, dpll_cfg, n, data, tag):
    _csr_is(obs, 1, CSR_PIN_MAP, 0x0001, tag, "PIN_MAP")
    _csr_is(obs, 1, CSR_PIN_OUT, LANE1_PIN_OUT, tag, "PIN_OUT")
    _csr_is(obs, 1, CSR_DPLL_CFG, dpll_cfg, tag, "DPLL_CFG")
    _csr_is(obs, 1, CSR_PHY_CFG, LANE1_PHY_CFG, tag, "PHY_CFG")
    _csr_is(obs, 1, CSR_STUFF_CFG, STUFF_CFG, tag, "STUFF_CFG")
    status = obs["status"]
    if (status >> 5) & 1 != 1 or status & 0x2 != 0:
        raise AssertionError(f"{tag} lane 1 not halted: LANE_RUN=0x{status:04x}")
    phy = obs["csr"][(1, CSR_PHY_CTRL)]
    if phy & 0x1:
        raise AssertionError(f"{tag} lane 1 PHY_CTRL=0x{phy:04x}: TX_EN still set after halt")
    if phy & 0x4:
        raise AssertionError(f"{tag} lane 1 PHY_CTRL=0x{phy:04x}: TX_BUSY still set after halt")
    if not (phy & 0x10):
        raise AssertionError(f"{tag} lane 1 PHY_CTRL=0x{phy:04x}: TX_EMPTY not set after halt")
    if obs["idle1"] != (1, 1):
        raise AssertionError(f"{tag} uio[1] not idle high+driven before start: {obs['idle1']}")
    if obs["bit_uio_out1"] != 1 or obs["bit_uio_oe1"] != 1:
        raise AssertionError(
            f"{tag} uio[1] not left idle high+driven after halt: "
            f"out={obs['bit_uio_out1']} oe={obs['bit_uio_oe1']}")
    got = list(obs["uart_data"])
    if got != list(data[:n]):
        raise AssertionError(f"{tag} external UART decoded {got}, expected exactly {list(data[:n])}")


def _check_sniffer(obs, lane, s, tag):
    log = obs["log2"] if lane == 2 else obs["log3"]
    bit = lane  # lane 2 sniffs uio[2], lane 3 sniffs uio[3]
    edges = obs["edge_cycles"][bit]
    if len(log) != 2 * s:
        raise AssertionError(f"{tag} log has {len(log)} words, expected {2 * s}")
    if len(edges) < s:
        raise AssertionError(f"{tag} harness drove only {len(edges)} edges, expected {s}")
    for i in range(s):
        lvl = log[2 * i + 1]
        if lvl & 1 != 1:
            raise AssertionError(f"{tag} event {i}: masked P0 level=0x{lvl:04x}, expected bit0=1 at a rising edge")
    # Timestamp deltas must track the driven edge deltas (hardware wake times,
    # not host read times); identical pulse shapes make the wake latency constant.
    for i in range(s - 1):
        d_ts = (log[2 * (i + 1)] - log[2 * i]) & 0xFFFF
        d_e = edges[i + 1] - edges[i]
        if abs(d_ts - d_e) > 8:
            raise AssertionError(
                f"{tag} event {i}->{i + 1}: timestamp delta {d_ts} vs edge delta {d_e} cycles")
    # Absolute sanity: the last timestamp must be a hardware time near the last
    # edge, i.e. well before the host's TIME_NOW read taken later.
    c_before, c_after = obs["c_time_read"]
    t_now = obs["time_now"]
    gap = (t_now - log[2 * (s - 1)]) & 0xFFFF
    lo = (c_before + 100) - edges[s - 1] - 32
    hi = c_after - edges[s - 1] + 32
    if not (0 <= gap < 32768 and lo <= gap <= hi):
        raise AssertionError(
            f"{tag} last timestamp 0x{log[2 * (s - 1)]:04x} vs TIME_NOW 0x{t_now:04x}: "
            f"gap {gap} outside [{lo}, {hi}] cycles after the last edge")


# --------------------------------------------------------------------------- #
# promises
# --------------------------------------------------------------------------- #

def p1_assemble():
    try:
        words = load_image()
        if not isinstance(words, list) or not words:
            raise ValueError(f"empty assembly result: {words!r}")
        for i, w in enumerate(words):
            if not isinstance(w, int) or not (0 <= w <= 0xFFFF):
                raise ValueError(f"word {i} is not a 16-bit int: {w!r}")
        if len(words) > 512:
            raise ValueError(f"image too large: {len(words)} words > 512")
        if len(words) < 385:
            raise ValueError(
                f"image too small for the four entries at .org 0/128/256/384: {len(words)} words")
        if load_image() != words:
            raise ValueError("assemble() is not deterministic")
        if assemble("\n".join(disassemble(words))) != words:
            raise ValueError("disassembly does not round-trip: not only Chronos-16 ISA words")
        print(f"PASS p1 ({len(words)} words, entries 0/128/256/384 fit, ISA round-trip ok)")
    except Exception as e:
        print(f"FAIL p1 {e!r}")


def p2_lane0_rx_bridge():
    try:
        words = load_image()
        cases = [
            (DPLL_1M, 4, [0x00, 0xFF, 0x55, 0xA5], "1M"),
            (DPLL_115200, 2, [0xA5, 0x00], "115200"),
        ]
        for dpll_cfg, n, data, tag in cases:
            s = 2
            obs = run_scenario(words, dpll_cfg, n, s, data, s, s)
            _check_lane0(obs, dpll_cfg, n, s, data, tag)
        print("PASS p2 (lane 0: DPLL_CFG=PKT[2] at both bauds, PHY_CFG=0x40A0, "
              "STUFF_CFG=0x0090, N bytes to PKT[16..], RX off, HALT)")
    except Exception as e:
        print(f"FAIL p2 {e!r}")


def p3_lane1_tx():
    try:
        words = load_image()
        cases = [
            (DPLL_1M, [0x00, 0xFF, 0x55, 0xA5], "1M"),
            (DPLL_115200, [0xA5, 0x55, 0x00, 0xFF], "115200"),
        ]
        for dpll_cfg, data, tag in cases:
            obs = run_scenario(words, dpll_cfg, len(data), 1, data, 1, 1)
            _check_lane1(obs, dpll_cfg, len(data), data, tag)
        # one more than N on the wire: only the first N bytes may be forwarded
        data = [0x00, 0xFF, 0x55, 0xA5]
        obs = run_scenario(words, DPLL_1M, len(data), 1, data + [0x3C], 1, 1)
        _check_lane1(obs, DPLL_1M, len(data), data, "1M-extra-frame")
        print("PASS p3 (lane 1: PHY_CFG=0x0080, external UART decodes exactly N "
              "bytes at 115200 and 1 Mbaud, idle high+driven, HALT)")
    except Exception as e:
        print(f"FAIL p3 {e!r}")


def p4_sniffers():
    try:
        words = load_image()
        s = 3
        obs = run_scenario(words, DPLL_1M, 1, s, [0xA5], s, s,
                           sniff_high=250, sniff_low=250)
        _check_sniffer(obs, 2, s, "lane2/uio[2]")
        _check_sniffer(obs, 3, s, "lane3/uio[3]")
        if obs["guard2"] != GUARD or obs["guard3"] != GUARD:
            raise AssertionError(
                f"sniffer guards overwritten: PKT[{32 + 2 * s}]=0x{obs['guard2']:04x}, "
                f"PKT[{64 + 2 * s}]=0x{obs['guard3']:04x}")
        if not all_halted(obs["status"]):
            raise AssertionError(f"not all lanes halted: LANE_RUN=0x{obs['status']:04x}")
        print("PASS p4 (lanes 2/3 logged S rising-edge wake timestamps + P0 levels "
              "in event order, then HALT)")
    except Exception as e:
        print(f"FAIL p4 {e!r}")


def p5_concurrent_halt_readback():
    try:
        words = load_image()
        rng = random.Random(20260705)
        n, s = 8, 4
        data = [0x00, 0xFF, 0x55, 0xA5] + [rng.randrange(256) for _ in range(4)]
        obs = run_scenario(words, DPLL_1M, n, s, data, s, s, interleave=True)
        status = obs["status"]
        if not all_halted(status):
            raise AssertionError(f"not all four lanes halted: LANE_RUN=0x{status:04x}")
        if obs["pkt_head"] != [n, s, DPLL_1M]:
            raise AssertionError(f"PKT[0..2]={obs['pkt_head']}, expected {[n, s, DPLL_1M]}")
        got = [w & 0xFF for w in obs["bytes"]]
        if got != data:
            raise AssertionError(f"received bytes={got}, expected {data}")
        if len(obs["log2"]) != 2 * s or len(obs["log3"]) != 2 * s:
            raise AssertionError("timestamp logs not readable in full")
        irq_status = (obs["irq_ctrl"] >> 8) & 0xF
        if irq_status != 0xF:
            raise AssertionError(f"IRQ_STATUS[3:0]=0x{irq_status:x}, expected 0xF after four HALTs")
        if obs["bit_irq"] != 1:
            raise AssertionError("HOST_IRQ uo_out[1] != 1 with IRQ_MASK=0xF and all lanes halted")
        # No output unknown while the host reads (CS_N high after each transfer).
        for name, val in zip(("uo_out", "uio_out", "uio_oe"), obs["ports"]):
            if not isinstance(val, int):
                raise AssertionError(f"{name} not known during readback: {val!r}")
        print("PASS p5 (all four lanes concurrent+halted; N, S, bytes, both logs, "
              "halted_inst and IRQ status readable; outputs known)")
    except Exception as e:
        print(f"FAIL p5 {e!r}")


def p6_end_to_end():
    try:
        words = load_image()
        rng = random.Random(20260706)
        n, s = 8, 4
        data = [0x00, 0xFF, 0x55, 0xA5] + [rng.randrange(256) for _ in range(4)]
        obs = run_scenario(words, DPLL_1M, n, s, data, s, s, interleave=True)
        _check_lane0(obs, DPLL_1M, n, s, data, "p6")
        _check_lane1(obs, DPLL_1M, n, data, "p6")
        _check_sniffer(obs, 2, s, "p6 lane2")
        _check_sniffer(obs, 3, s, "p6 lane3")
        if not all_halted(obs["status"]):
            raise AssertionError(f"not all lanes halted: LANE_RUN=0x{obs['status']:04x}")
        if list(obs["uart_data"]) != data:
            raise AssertionError(f"external UART decoded {list(obs['uart_data'])}, expected {data}")
        c = obs["cycles"]
        active = c["halt"] - c["start"]   # start_lanes -> all four lanes halted
        total = c["end"] - c["c0"]
        if active >= 200000:
            raise AssertionError(f"lane-active simulation took {active} cycles >= 200000")
        print(f"PASS p6 (60 MHz, UART+GPIO partners, bytes 00/FF/55/A5 + randoms, all four "
              f"lanes active; active={active} cycles < 200000, total incl. host load={total})")
    except Exception as e:
        print(f"FAIL p6 {e!r}")


def main():
    p1_assemble()
    p2_lane0_rx_bridge()
    p3_lane1_tx()
    p4_sniffers()
    p5_concurrent_halt_readback()
    p6_end_to_end()


if __name__ == "__main__":
    main()
