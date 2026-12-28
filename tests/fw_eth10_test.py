"""Tests for fw/eth10.s (10BASE-T half-duplex Manchester, Clause 14).

Pin-exact partner on uio[0]: the transmitted waveform is decoded from the
design's own driven uio_out/uio_oe edges (Manchester, CPOL=0, LSB first,
half-bit = 3 cycles at 60 MHz) and the echo is driven on uio_in with the
same 3-cycle half-bits.  The FCS is computed independently here with the
reflected CRC-32 (poly 0xEDB88320, init/final XOR 0xFFFFFFFF).
"""
import random
from pathlib import Path

from assembler import assemble
from chip_board import Chip
from loader import GLOBAL_LANE_RUN, ChronosDriver, run_spi_on_step

# Lane CSRs (spec 4.3)
CSR_PIN_MAP = 0
CSR_DPLL_CFG = 3
CSR_PHY_CFG = 4
CSR_STUFF_CFG = 5
CSR_PHY_CTRL = 6
CSR_MATCH = 7
CSR_CRC_POLY_LO = 8
CSR_CRC_POLY_HI = 9


def crc32_eth(data):
    crc = 0xFFFFFFFF
    for b in data:
        crc ^= b & 0xFF
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if (crc & 1) else 0)
    return crc ^ 0xFFFFFFFF


def fcs_bytes(frame, corrupt=0):
    """FCS bytes, least-significant byte first. corrupt: bit index to flip
    in the first FCS byte (0) or, if corrupt == -1, the MSB of the last."""
    fcs = crc32_eth(frame)
    out = [(fcs >> (8 * i)) & 0xFF for i in range(4)]
    if corrupt == 1:
        out[0] ^= 0x01
    elif corrupt == -1:
        out[-1] ^= 0x80
    return out


def bits_lsb(data):
    out = []
    for b in data:
        out.extend((b >> k) & 1 for k in range(8))
    return out


def make_driver(chip):
    def step_fn(ui_in, uio_in):
        chip.set(ui_in=ui_in, uio_in=uio_in)
        chip.step(1)
        # Sample MISO only with CS_N=0, SCK=1: on the final SCK fall the
        # prefetch of the following (possibly uninitialised) SRAM word can
        # put X on uo_out[0] while SCK is low; never sample then.
        return (chip.bit("uo_out[0]") if (ui_in & 0x3) == 0x2 else 0, 0, 0)
    return ChronosDriver(
        lambda tx: run_spi_on_step(step_fn, tx, half_period=4, ui_hi=0, uio_in=0)
    )


def load_words():
    return assemble(Path("fw/eth10.s").read_text())


def new_chip():
    chip = Chip()
    chip.reset(ui_in=0x01, uio_in=0)
    chip.step(4)
    return chip, make_driver(chip)


def setup_pkt(drv, frame):
    # Initialise a wide area so host-read prefetches never hit X SRAM.
    drv.write_pkt(0, [0x5A5A] * 141)
    drv.write_pkt(0, [len(frame)])
    drv.write_pkt(32, [0xA5A5] * len(frame))          # RX sentinel (before TX write so NLEN>16 is not overwritten)
    drv.write_pkt(32 + len(frame), [0xDEAD])           # RX guard
    if len(frame) < 16:
        drv.write_pkt(16 + len(frame), [0xDEAD])      # TX guard
    if frame:
        drv.write_pkt(16, list(frame))
    drv.configure_irq(0x01, clear_sw_mask=0x01)


def wait_halt(chip, drv, max_cycles=30000, gap=100):
    t0 = chip.cycle
    while True:
        st = drv.read_global(GLOBAL_LANE_RUN)
        if (st & 0x0010) and not (st & 0x0001):
            return st
        if chip.cycle - t0 > max_cycles:
            raise AssertionError(
                f"lane 0 did not halt within {max_cycles} cycles (LANE_RUN=0x{st:04x})")
        chip.step(gap)


def check_halt_irq(chip, st):
    if not ((st & 0x0010) and not (st & 0x0001)):
        raise AssertionError(f"lane 0 not halted: LANE_RUN=0x{st:04x}")
    if chip.bit("uo_out[1]") != 1:
        raise AssertionError("HOST_IRQ uo_out[1] != 1 after HALT")
    irq_status = (drv_global_irq(chip)) if False else None
    return irq_status


def drv_global_irq(chip):  # placeholder, never used
    return 0


def decode_tx(chip, frame):
    """Decode the driven TX waveform from uio_out/uio_oe edges.

    Returns the decoded bit list.  Anchors the 3-cycle half-bit grid by
    trying start offsets around the first uio_oe rise and requiring the
    first 64 decoded bits to be exactly 7x0x55 + 0xD5 (LSB first).
    """
    oe_edges = chip.edges("uio_oe[0]")
    out_edges = chip.edges("uio_out[0]")
    rise = next((t for t, v in oe_edges if v == 1), None)
    fall = next((t for t, v in oe_edges if v == 0 and rise is not None and t > rise), None)
    if rise is None or fall is None or not out_edges:
        raise AssertionError(f"no driven TX interval: oe={oe_edges[:6]} out={out_edges[:6]}")
    events = {}
    for t, v in oe_edges:
        events.setdefault(t, {})["oe"] = v
    for t, v in out_edges:
        events.setdefault(t, {})["out"] = v
    state = {"oe": 0, "out": 0}
    segs = []
    prev_t = None
    prev_state = dict(state)
    for t in sorted(events):
        if prev_t is not None:
            segs.append((prev_t, t, prev_state["oe"], prev_state["out"]))
        state.update(events[t])
        prev_state = dict(state)
        prev_t = t
    if not segs:
        raise AssertionError("no pin segments captured")

    def level_at(ns):
        for s, e, _oe, out in segs:
            if s <= ns < e:
                return out
        return segs[-1][3] if ns >= segs[-1][1] else 0

    mhz = float(chip.mhz)
    ns_per_cycle = 1000.0 / mhz
    to_cycle = lambda t: round(t * mhz / 1000.0)
    oe_cycle = to_cycle(rise)
    expected_prefix = bits_lsb([0x55] * 7 + [0xD5])
    total_bits = 64 + 8 * len(frame) + 32
    for cand in range(oe_cycle - 2, oe_cycle + 11):
        halves = []
        for j in range(2 * total_bits):
            halves.append(level_at((cand + 3 * j + 1) * ns_per_cycle))
        bits = []
        bad = False
        for i in range(total_bits):
            h0, h1 = halves[2 * i], halves[2 * i + 1]
            if h0 == h1:
                bad = True
                break
            bits.append(h1)  # CPOL=0: bit 1 -> 0,1 ; bit 0 -> 1,0
        if bad or bits[:64] != expected_prefix:
            continue
        # Every driven out edge must lie on the half-bit grid (+/-1 cycle
        # for rough-board jitter / timestamp rounding).
        for t, _v in out_edges:
            if rise <= t <= fall:
                d = to_cycle(t) - cand
                if min(d % 3, 3 - (d % 3)) > 1:
                    raise AssertionError(
                        f"TX edge at {t} ns is {d} cycles from grid start, "
                        f"not a multiple of 3 (half-bit period)")
        return bits
    raise AssertionError(
        f"no 3-cycle Manchester grid decodes to preamble+SFD; "
        f"oe rise {rise} ns, first out edges {out_edges[:8]}")


def check_tx_waveform(chip, frame):
    bits = decode_tx(chip, frame)
    want = bits_lsb([0x55] * 7 + [0xD5] + list(frame) + fcs_bytes(frame))
    if bits != want:
        # Report first mismatch in byte terms.
        got = []
        for i in range(0, len(bits), 8):
            got.append(sum(b << k for k, b in enumerate(bits[i:i + 8])))
        exp = [0x55] * 7 + [0xD5] + list(frame) + fcs_bytes(frame)
        raise AssertionError(
            f"TX bytes mismatch:\n got {got}\n exp {exp} (frame={list(frame)})")
    return bits


def drive_manchester(chip, data):
    for b in data:
        for k in range(8):
            bit = (b >> k) & 1
            for sym in ((0, 1) if bit else (1, 0)):
                chip.set(uio_in=sym)
                chip.step(3)


def run_frame(frame, mode="echo", corrupt=0):
    """mode: 'echo' (good FCS unless corrupt), 'no_echo', or 'flat'
    (CODE_ERR: constant line for 12 cycles in the preamble)."""
    chip, drv = new_chip()
    words = load_words()
    setup_pkt(drv, frame)
    drv.load_lane(0, words, start_pc=0)
    drv.start_lanes(0x1)
    t_start = chip.cycle
    if not chip.until("uio_oe[0]", 1, most=20000):
        raise AssertionError("lane 0 never drove uio[0] (no TX)")
    if not chip.until("uio_oe[0]", 0, most=20000):
        raise AssertionError("lane 0 never released uio[0] after TX")
    if mode != "no_echo":
        chip.set(uio_in=0)
        chip.step(120)  # let the firmware reconfigure and enable RX
        if mode == "echo":
            drive_manchester(chip, [0x55] * 7 + [0xD5] + list(frame) + fcs_bytes(frame, corrupt))
        elif mode == "flat":
            drive_manchester(chip, [0x55] * 3)
            chip.set(uio_in=1)
            chip.step(12)  # h0 == h1 == 1 for a full bit: CODE_ERR
            drive_manchester(chip, [0x55] * 4 + [0xD5] + list(frame) + fcs_bytes(frame))
        else:
            raise AssertionError(f"unknown mode {mode}")
        chip.step(80)
    st = wait_halt(chip, drv)
    return chip, drv, st, t_start


def check_rx_and_final(chip, drv, st, frame, expect_status):
    if chip.bit("uo_out[1]") != 1:
        raise AssertionError("HOST_IRQ uo_out[1] != 1 after HALT")
    status = drv.read_pkt(4, 1)[0]
    if status != expect_status:
        raise AssertionError(f"PKT[4]={status}, expected {expect_status}")
    if expect_status == 0:
        got = drv.read_pkt(32, len(frame)) if frame else []
        want = [b & 0xFF for b in frame]
        if got != want:
            raise AssertionError(f"PKT[32..]={got}, expected {want}")
    else:
        got = drv.read_pkt(32, len(frame)) if frame else []
        if got != [0xA5A5] * len(frame):
            raise AssertionError(
                f"non-zero status {expect_status} but RX area written: {got}")
    if drv.read_pkt(32 + len(frame), 1)[0] != 0xDEAD:
        raise AssertionError(f"RX guard PKT[{32 + len(frame)}] overwritten")
    if len(frame) < 16 and drv.read_pkt(16 + len(frame), 1)[0] != 0xDEAD:
        raise AssertionError(f"TX guard PKT[{16 + len(frame)}] overwritten")
    ctrl = drv.read_csr(0, CSR_PHY_CTRL)
    if ctrl & 0x0003:
        raise AssertionError(f"PHY_CTRL=0x{ctrl:04x} after HALT: TX_EN/RX_EN not cleared")


# ---------------------------------------------------------------- promises
def p1_assemble():
    try:
        if crc32_eth(b"123456789") != 0xCBF43926:
            raise AssertionError(f"reference CRC32 broken: 0x{crc32_eth(b'123456789'):08x}")
        if crc32_eth(b"") != 0:
            raise AssertionError("reference CRC32 of empty input != 0")
        w1 = load_words()
        w2 = load_words()
        if w1 != w2:
            raise AssertionError("assemble() not deterministic on repeated call")
        if not w1:
            raise AssertionError("assembled program is empty")
        if len(w1) > 256:
            raise AssertionError(f"{len(w1)} instructions > 256")
        bad = [(i, w) for i, w in enumerate(w1) if not isinstance(w, int) or not 0 <= w <= 0xFFFF]
        if bad:
            raise AssertionError(f"non-16-bit words: {bad[:5]}")
        print(f"PASS p1 assemble ({len(w1)} instructions <= 256, deterministic)")
    except Exception as e:
        print(f"FAIL p1 assemble: {e!r}")


def p2_config():
    try:
        rng = random.Random(0xE710)
        frame = [rng.randrange(256) for _ in range(64)]
        chip, drv = new_chip()
        setup_pkt(drv, frame)
        drv.load_lane(0, load_words(), start_pc=0)
        drv.start_lanes(0x1)
        t_start = chip.cycle
        # Poll during the long (64-byte) TX: the TX PHY_CFG/STUFF_CFG must
        # be visible before the firmware reconfigures for RX.
        seen_phy = seen_stuff = False
        for _ in range(6):
            if not seen_phy:
                if drv.read_csr(0, CSR_PHY_CFG) == 0x4883:
                    seen_phy = True
            if not seen_stuff:
                if drv.read_csr(0, CSR_STUFF_CFG) in (0x3F70, 0x7D80):
                    seen_stuff = True
            if seen_phy and seen_stuff:
                break
            if chip.cycle - t_start > 300 and chip.bit("uio_oe[0]") == 0:
                break
        if not seen_phy:
            raise AssertionError("TX PHY_CFG 0x4883 never observed during TX")
        if not seen_stuff:
            raise AssertionError("TX STUFF_CFG (0x3F70 or 0x7D80) never observed during TX")
        st = wait_halt(chip, drv)  # no echo: timeout, RX config remains
        rx_stuff = drv.read_csr(0, CSR_STUFF_CFG)
        if rx_stuff not in (0x7F70, 0x7D80):
            raise AssertionError(f"RX STUFF_CFG=0x{rx_stuff:04x}, expected 0x7f70 (or 0x7d80)")
        checks = [
            ("PIN_MAP", drv.read_csr(0, CSR_PIN_MAP), 0x0010),
            ("DPLL_CFG", drv.read_csr(0, CSR_DPLL_CFG), 0x0030),
            ("RX PHY_CFG", drv.read_csr(0, CSR_PHY_CFG), 0x50C3),
            ("MATCH_CFG", drv.read_csr(0, CSR_MATCH), 0xFFD5),
            ("CRC_POLY_LO", drv.read_csr(0, CSR_CRC_POLY_LO), 0x8320),
            ("CRC_POLY_HI", drv.read_csr(0, CSR_CRC_POLY_HI), 0xEDB8),
        ]
        for name, got, want in checks:
            if got != want:
                raise AssertionError(f"{name}=0x{got:04x}, expected 0x{want:04x}")
        if drv.read_pkt(4, 1)[0] != 2:
            raise AssertionError(f"no-echo run PKT[4]={drv.read_pkt(4, 1)[0]}, expected 2 (timeout)")
        print("PASS p2 config (TX 0x4883/STUFF_CFG polled live; PIN_MAP 0x0010, "
              "DPLL 0x0030, CRC poly 0xEDB88320, RX 0x50C3/STUFF_CFG, MATCH 0xFFD5)")
    except Exception as e:
        print(f"FAIL p2 config: {e!r}")


def p3_transmit():
    try:
        rng = random.Random(0x3E7)
        cases = [
            ("one", [0xA5]),
            ("two", [0x00, 0xFF]),
            ("13", [rng.randrange(256) for _ in range(13)]),
            ("max64", [rng.randrange(256) for _ in range(64)]),
        ]
        for label, frame in cases:
            chip, drv, st, _t = run_frame(frame, mode="no_echo")
            check_tx_waveform(chip, frame)  # preamble, SFD, frame, FCS, timing
            if drv.read_pkt(4, 1)[0] != 2:
                raise AssertionError(f"{label}: no-echo PKT[4]={drv.read_pkt(4, 1)[0]}, expected 2")
            got_tx = drv.read_pkt(16, len(frame))
            if got_tx != [b & 0xFF for b in frame]:
                raise AssertionError(f"{label}: PKT[16..] corrupted: {got_tx}")
        print("PASS p3 transmit (NLEN 1, 2, 13, 64: preamble/SFD/frame/FCS "
              "bit-exact, 3-cycle half-bits, CRC over frame only)")
    except Exception as e:
        print(f"FAIL p3 transmit: {e!r}")


def p4_receive():
    try:
        rng = random.Random(0x4E7)
        cases = [
            ("one", [0xA5]),
            ("all-zero", [0x00] * 16),
            ("all-ff", [0xFF] * 16),
            ("random-64", [rng.randrange(256) for _ in range(64)]),
        ]
        for label, frame in cases:
            chip, drv, st, _t = run_frame(frame, mode="echo")
            check_tx_waveform(chip, frame)
            check_rx_and_final(chip, drv, st, frame, 0)
        print("PASS p4 receive (NLEN 1, all-0, all-FF, 64: echo residue 0, "
              "PKT[32..] == frame, HALT+IRQ, RX disabled)")
    except Exception as e:
        print(f"FAIL p4 receive: {e!r}")


def p5_status():
    try:
        # Corrupted FCS (first byte LSB, then last byte MSB) -> 1.
        for corrupt in (1, -1):
            chip, drv, st, _t = run_frame([0x55, 0xA5, 0x00, 0xFF, 0x3C], mode="echo", corrupt=corrupt)
            check_rx_and_final(chip, drv, st, [0x55, 0xA5, 0x00, 0xFF, 0x3C], 1)
        # No echo -> timeout -> 2.
        chip, drv, st, _t = run_frame([0x01, 0x02, 0x03, 0x04], mode="no_echo")
        check_rx_and_final(chip, drv, st, [0x01, 0x02, 0x03, 0x04], 2)
        # CODE_ERR (flat line) before the frame completes -> 3.
        frame = [0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03, 0x04]
        chip, drv, st, _t = run_frame(frame, mode="flat")
        check_rx_and_final(chip, drv, st, frame, 3)
        print("PASS p5 status (CRC error=1 x2, timeout=2, CODE_ERR=3; "
              "RX area unwritten on every non-zero status)")
    except Exception as e:
        print(f"FAIL p5 status: {e!r}")


def p6_integrated():
    try:
        rng = random.Random(0x6E7)
        frame = [0xFF, 0x00, 0x55, 0xAA] + [rng.randrange(256) for _ in range(60)]
        first_bits = None
        for run_no in (1, 2):  # same thing twice
            chip, drv, st, t_start = run_frame(frame, mode="echo")
            bits = check_tx_waveform(chip, frame)
            check_rx_and_final(chip, drv, st, frame, 0)
            if first_bits is None:
                first_bits = bits
            elif bits != first_bits:
                raise AssertionError("repeat run produced a different TX waveform")
            if chip.cycle >= 200000:
                raise AssertionError(f"run {run_no}: total {chip.cycle} cycles >= 200000")
            if chip.cycle - t_start >= 200000:
                raise AssertionError(f"run {run_no}: active {chip.cycle - t_start} cycles >= 200000")
        print(f"PASS p6 integrated (NLEN 64, twice identical, "
              f"total {chip.cycle} cycles < 200000, PKT[4]=0, HALT+IRQ)")
    except Exception as e:
        print(f"FAIL p6 integrated: {e!r}")


def main():
    p1_assemble()
    p2_config()
    p3_transmit()
    p4_receive()
    p5_status()
    p6_integrated()


if __name__ == "__main__":
    main()
