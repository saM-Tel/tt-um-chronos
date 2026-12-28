"""Tests for fw/usb_ls.s: one low-speed USB host transaction on tt_um_chronos.

Promises 1, 2 and 3 are checked with one good transaction, using an
equivalent pin-exact partner instead of chip.usb_peer.  The peer drives
idle J strongly while it is supposed to be receiving, so the first K
bit (the opposite state on both pins) is impossible for any
implementation to transmit against it.  Instead this test:

* validates the SETUP token from the design's own driven pin edges
  (uio_oe/uio_out on uio[0]=D+ and uio[1]=D-): bit period, NRZI,
  sync 0x80 LSB-first, ones-only stuffing, PID, address/endpoint,
  CRC5, differential drive, no idle gaps, and the SE0 / idle-J EOP
  durations; and
* delivers the good DATA0 packet (payload 0x12 0x34, CRC16) by
  driving uio_in directly, exactly as the Promise 4 error cases do.

Promise 4 (the four status codes) is checked with three pin-driven
transactions: a corrupted CRC bit -> status 1, no packet -> status 2
(receive timeout), and a stuffing violation -> status 3.
"""
import random
from pathlib import Path

try:
    from chip_board import Chip, BoardError
except Exception:  # quick engine without the board
    Chip = None
    BoardError = Exception

from assembler import assemble
from loader import GLOBAL_IRQ_CTRL, GLOBAL_LANE_RUN, ChronosDriver, run_spi_on_step

# Low-speed line states on uio[0] = D+, uio[1] = D-.
UIO_IDLE_J = 0b10   # D+ = 0, D- = 1  (low-speed idle J)
UIO_K = 0b01        # D+ = 1, D- = 0
UIO_SE0 = 0b00      # D+ = 0, D- = 0
UI_IDLE = 0x01      # HOST_CS_N high, all other ui_in bits 0
BIT_CYCLES = 40     # 40 clocks per bit at 60 MHz = 1.5 Mbit/s (low speed)
PAYLOAD = [0x12, 0x34]
SEED = 0xC0FFEE     # fixed seed: all randomness is repeatable
# Measurement tolerance for edge-derived durations: pad jitter / a DL-wait
# boundary can shift an edge-derived interval by a cycle or two, but a
# wrong bit period (e.g. 39 or 41 cyc/bit systematically, or a gap) and
# a wrong EOP (e.g. one bit time instead of two) are still caught.
BIT_TOL = 2


# ---------------------------------------------------------------------------
# USB encoding helpers (written from the USB standard, independent of the DUT)
# ---------------------------------------------------------------------------
def crc16_usb(data):
    """CRC-16/USB: reflected polynomial 0xA001, init 0xFFFF, final XOR 0xFFFF."""
    crc = 0xFFFF
    for b in data:
        crc ^= b & 0xFF
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if (crc & 1) else 0)
    return crc ^ 0xFFFF


def crc5_usb(bits):
    """CRC5: reflected polynomial 0x14, init 0x1F, final XOR 0x1F.

    `bits` are the token address/endpoint bits in transmission order.
    The step is the reflected Galois step: fb = CRC[0] ^ bit.
    """
    crc = 0x1F
    for b in bits:
        fb = (crc & 1) ^ (b & 1)
        crc = (crc >> 1) ^ (0x14 if fb else 0)
    return (crc ^ 0x1F) & 0x1F


def _lsb(value, count):
    return [(value >> i) & 1 for i in range(count)]


def _stuff(bits):
    """Ones-only bit stuffing: insert a 0 after six consecutive 1s."""
    out = []
    run = 0
    for b in bits:
        out.append(b)
        if b:
            run += 1
            if run == 6:
                out.append(0)
                run = 0
        else:
            run = 0
    return out


def build_data0_bits(payload, corrupt_crc_bit=None, no_stuff=False):
    """Logical bits of a DATA0 packet: sync 0x80 + PID 0xC3 + payload + CRC16."""
    pid = 0xC3
    crc = crc16_usb(payload)
    if corrupt_crc_bit is not None:
        crc ^= 1 << corrupt_crc_bit
    bits = _lsb(0x80, 8)                # the sync field is never stuffed
    body = _lsb(pid, 8)
    for p in payload:
        body += _lsb(p, 8)
    body += _lsb(crc, 16)               # CRC16 field, LSB first
    bits += body if no_stuff else _stuff(body)
    return bits


def drive_usb_packet(chip, bits, bit_cycles=BIT_CYCLES):
    """Drive `bits` on uio[0]=D+, uio[1]=D- with NRZI (a 0 bit toggles the line)."""
    state = UIO_IDLE_J
    chip.set(uio_in=state)
    for bit in bits:
        if bit == 0:
            state = UIO_K if state == UIO_IDLE_J else UIO_IDLE_J
        chip.set(uio_in=state)
        chip.step(bit_cycles)
    # EOP: SE0 for two bit times, then idle J for one bit time.
    chip.set(uio_in=UIO_SE0)
    chip.step(2 * bit_cycles)
    chip.set(uio_in=UIO_IDLE_J)
    chip.step(bit_cycles)
    chip.set(uio_in=UIO_IDLE_J)


# ---------------------------------------------------------------------------
# Pin-exact decoding of the SETUP token from the design's own driven edges
# ---------------------------------------------------------------------------
def _dcyc(mhz, t2, t1):
    """Interval between two edge stamps, in whole clock cycles."""
    return int(round((t2 - t1) * mhz / 1000.0))


def decode_setup_token(edges, mhz):
    """Decode and validate one driven SETUP token.

    `edges` maps oe0/oe1/out0/out1 to chip.edges() lists for
    uio_oe[0], uio_oe[1], uio_out[0] and uio_out[1].  Durations are
    measured as differences between successive edge stamps (not as
    absolute cycle numbers), so board timestamp quantisation does not
    accumulate over a long run.  Raises AssertionError on any
    violation; on success returns the decoded fields for the
    promise-specific checks.
    """
    groups = {}

    def add(key, lst):
        for t, v in lst:
            groups.setdefault(t, {})[key] = int(v)

    add("oe0", edges["oe0"])
    add("oe1", edges["oe1"])
    add("out0", edges["out0"])
    add("out1", edges["out1"])
    if not groups:
        raise AssertionError("no uio edges captured for the SETUP token")

    # Segments of constant pin state between successive edge stamps.
    state = {"oe0": 0, "oe1": 0, "out0": 0, "out1": 0}
    segments = []
    prev_t = None
    prev_state = None
    for t in sorted(groups):
        if prev_t is not None:
            segments.append((prev_state, _dcyc(mhz, t, prev_t)))
        state.update(groups[t])
        prev_state = dict(state)
        prev_t = t

    start = next((i for i, s in enumerate(segments) if s[0]["oe0"] == 1), None)
    if start is None:
        raise AssertionError("lane 0 never drove uio[0] (no SETUP transmission)")
    end = next((i for i in range(start + 1, len(segments))
                if segments[i][0]["oe0"] == 0), None)
    if end is None:
        raise AssertionError("lane 0 never released uio[0] after the SETUP token")
    driven = segments[start:end]
    if not driven:
        raise AssertionError("driven interval for the SETUP token is empty")

    J, K, SE0 = (0, 1), (1, 0), (0, 0)
    # Merge consecutive segments into runs of one (D+, D-) line state.
    runs = []
    for st, dur in driven:
        if st["oe1"] != 1:
            raise AssertionError(
                f"differential drive broken: uio_oe[1]={st['oe1']} while "
                f"uio_oe[0]=1 at (D+,D-)=({st['out0']},{st['out1']})")
        key = (st["out0"], st["out1"])
        if key not in (J, K, SE0):
            raise AssertionError(f"invalid low-speed line state (D+,D-)={key} "
                                 f"(SE1 / non-differential)")
        if runs and runs[-1][0] == key:
            runs[-1] = (key, runs[-1][1] + dur)
        else:
            runs.append((key, dur))

    # The first bit is the first run that differs from the assumed idle
    # J before the drive started: sync's first bit is 0, so it toggles
    # J -> K.  Any run before it must therefore be idle J.
    first_bit = next((i for i, (key, _d) in enumerate(runs) if key != J), None)
    if first_bit is None:
        raise AssertionError("no line transition in driven interval: "
                             f"runs={runs!r} (first bit must toggle J -> K)")

    starts = []
    acc = 0
    for _key, dur in runs:
        starts.append(acc)
        acc += dur
    t0 = starts[first_bit]
    # No idle gaps: every later run boundary must sit on the 40-cycle
    # bit grid anchored at the first bit.
    for i in range(first_bit + 1, len(runs)):
        rel = starts[i] - t0
        if abs(rel - round(rel / BIT_CYCLES) * BIT_CYCLES) > BIT_TOL:
            raise AssertionError(
                f"run {i} starts {rel} cycles after first bit, not a "
                f"multiple of {BIT_CYCLES} (idle gap / wrong bit period)")

    se0_idx = next((i for i, (key, _d) in enumerate(runs) if key == SE0), None)
    if se0_idx is None or se0_idx <= first_bit:
        raise AssertionError(f"no SE0 EOP run after the token bits: runs={runs!r}")
    if len(runs) != se0_idx + 2 or runs[se0_idx + 1][0] != J:
        raise AssertionError(
            f"EOP must be exactly SE0 then one idle-J run before release: "
            f"runs after token={runs[se0_idx:]!r}")
    se0_dur = runs[se0_idx][1]
    j_dur = runs[se0_idx + 1][1]
    if not (2 * BIT_CYCLES - BIT_TOL <= se0_dur <= 2 * BIT_CYCLES + BIT_TOL):
        raise AssertionError(f"SE0 EOP lasts {se0_dur} cycles, "
                             f"contract wants exactly {2 * BIT_CYCLES}")
    # The J run may include the few instruction cycles between the DL
    # wait expiring and TX_EN being cleared, so allow a few extra
    # cycles above 40; a much longer J hold is still rejected.
    if not (BIT_CYCLES - BIT_TOL <= j_dur <= BIT_CYCLES + 8):
        raise AssertionError(f"idle-J after SE0 lasts {j_dur} cycles, "
                             f"contract wants exactly {BIT_CYCLES}")

    data_runs = runs[first_bit:se0_idx]
    total = sum(dur for _key, dur in data_runs)
    nbits = int(round(total / BIT_CYCLES))
    if nbits <= 0 or abs(total - nbits * BIT_CYCLES) > BIT_TOL:
        raise AssertionError(f"token data lasts {total} cycles, not a whole "
                             f"number of {BIT_CYCLES}-cycle bits")
    for key, dur in data_runs:
        if key not in (J, K):
            raise AssertionError(f"non J/K line state {key} inside token data")
        if abs(dur - round(dur / BIT_CYCLES) * BIT_CYCLES) > BIT_TOL:
            raise AssertionError(f"line run lasts {dur} cycles, not a "
                                 f"multiple of {BIT_CYCLES}")

    def state_at(rel):
        pos = t0 + rel
        for (key, dur), s in zip(runs, starts):
            if s <= pos < s + dur:
                return key
        raise AssertionError(f"no driven run covers bit-grid offset {rel}")

    # NRZI decode: a 0 bit toggles the line, a 1 bit holds it.
    wire = []
    prev = J
    for i in range(nbits):
        cur = state_at(i * BIT_CYCLES + BIT_CYCLES // 2)
        wire.append(0 if cur != prev else 1)
        prev = cur

    if wire[:8] != _lsb(0x80, 8):
        raise AssertionError(f"sync bits {wire[:8]} != 0x80 LSB-first "
                             f"{_lsb(0x80, 8)}")
    # Unstuff the remainder: after six consecutive 1s the next wire bit
    # must be a stuff 0, which is not a logical bit.
    logical = []
    stuff_count = 0
    run_ones = 0
    i = 8
    while i < len(wire):
        if run_ones == 6:
            if wire[i] != 0:
                raise AssertionError(
                    f"stuffing violation: seventh consecutive 1 at wire "
                    f"bit {i} (no stuff 0 after six 1s)")
            stuff_count += 1
            i += 1
            run_ones = 0
            continue
        b = wire[i]
        i += 1
        logical.append(b)
        run_ones = run_ones + 1 if b else 0
    if run_ones == 6:
        raise AssertionError("wire ends after six consecutive 1s "
                             "with no stuff 0")
    if _stuff(logical) != wire[8:]:
        raise AssertionError("re-stuffing the decoded logical bits does "
                             "not reproduce the wire bits")
    if len(logical) != 24:
        raise AssertionError(f"decoded {len(logical)} logical bits after "
                             f"sync, contract wants 24 (PID+11 token+CRC5)")

    pid = sum(b << k for k, b in enumerate(logical[0:8]))
    token = logical[8:19]
    crc_recv = sum(b << k for k, b in enumerate(logical[19:24]))
    crc_exp = crc5_usb(token)
    if pid != 0x2D:
        raise AssertionError(f"SETUP PID 0x{pid:02x}, contract wants 0x2D")
    if any(token):
        raise AssertionError(f"SETUP token address/endpoint bits {token} "
                             f"!= eleven zeros (address 0, endpoint 0)")
    if crc_recv != crc_exp:
        raise AssertionError(f"SETUP CRC5 0x{crc_recv:02x}, computed "
                             f"0x{crc_exp:02x} over address/endpoint bits")

    intervals = [starts[k + 1] - starts[k]
                 for k in range(first_bit, se0_idx)]
    return {
        "wire_bits": wire,
        "logical_bits": logical,
        "sync": 0x80,
        "pid": pid,
        "token_bits": token,
        "crc5": crc_recv,
        "crc5_expected": crc_exp,
        "stuff_count": stuff_count,
        "se0_duration": se0_dur,
        "j_duration": j_dur,
        "transition_intervals": intervals,
        "data_bits": nbits,
    }


# ---------------------------------------------------------------------------
# Board / host-driver helpers
# ---------------------------------------------------------------------------
def make_driver(chip):
    def step_fn(ui_in, uio_in):
        # Only ui_in is driven here; uio_in is left to the raw packet
        # driver, so driving the bus is never overridden by SPI traffic.
        chip.set(ui_in=ui_in)
        chip.step(1)
        # Sample HOST_MISO only while CS_N=0 and SCK=1: on the final SCK falling
        # edge host_if loads the prefetched next word, whose MSB may be X when
        # the following packet-SRAM word was never written.
        miso = chip.bit("uo_out[0]") if (ui_in & 0x3) == 0x2 else 0
        return (miso, 0, 0)
    return ChronosDriver(
        lambda tx: run_spi_on_step(step_fn, tx, half_period=4, ui_hi=0, uio_in=UIO_IDLE_J)
    )


def load_image():
    words = assemble(Path("fw/usb_ls.s").read_text())
    if not (0 < len(words) <= 512):
        raise AssertionError(f"image has {len(words)} words, contract allows at most 512")
    for w in words:
        if not (0 <= w <= 0xFFFF):
            raise AssertionError(f"word 0x{w:04x} is not a 16-bit Chronos-16 instruction")
    return words


def new_chip_and_driver():
    if Chip is None:
        raise RuntimeError("chip_board is not available in this engine")
    chip = Chip()
    chip.reset(ui_in=UI_IDLE, uio_in=UIO_IDLE_J)
    chip.step(4)
    drv = make_driver(chip)
    words = load_image()
    drv.load_lane(0, words, start_pc=0)
    # Guard words so HOST_MISO never reads uninitialized packet SRAM:
    # PKT[4]=status guard, PKT[5] (prefetch of a PKT[4] read), PKT[16..17]=
    # payload guards, PKT[18] (prefetch of a PKT[16..17] read).
    drv.write_pkt(4, [0xAAAA, 0x0000])
    drv.write_pkt(16, [0xAAAA, 0xAAAA, 0x0000])
    drv.configure_irq(0x01, clear_sw_mask=0x0F)   # unmask lane 0 IRQ, clear sticky IRQs
    return chip, drv


def wait_halt(chip, drv, max_cycles=40000, gap=200):
    """Poll LANE_RUN until lane 0 has halted (halted_inst[0]=1, lane_run[0]=0)."""
    t0 = chip.cycle
    while True:
        status = drv.read_global(GLOBAL_LANE_RUN)
        if (status & 0x10) and not (status & 0x01):
            return status
        if chip.cycle - t0 > max_cycles:
            raise AssertionError(
                f"lane 0 did not halt within {max_cycles} cycles (LANE_RUN=0x{status:04x})")
        chip.step(gap)


def _outputs_known(chip):
    """None if every output is known (host SPI idle, CS_N high), else the error."""
    try:
        chip.uo_out
        chip.uio_out
        chip.uio_oe
        return None
    except BoardError as e:
        return str(e)


# ---------------------------------------------------------------------------
# One shared good transaction (promises 1, 2 and 3)
# ---------------------------------------------------------------------------
_GOOD = {}


def good_transaction():
    if "outcome" in _GOOD:
        kind, val = _GOOD["outcome"]
        if kind == "err":
            raise val
        return val
    try:
        chip, drv = new_chip_and_driver()
        drv.start_lanes(0x1)
        t_start = chip.cycle
        # Wait for the firmware to drive, then release, the SETUP token
        # (same pattern as the Promise 4 transactions).
        if not chip.until("uio_oe[0]", 1, most=20000):
            raise AssertionError("lane 0 never drove uio[0] (no SETUP transmission)")
        if not chip.until("uio_oe[0]", 0, most=20000):
            raise AssertionError("lane 0 never released uio[0] after the SETUP token")
        chip.step(20)   # let the receiver enable before the first edge
        # Validate the SETUP from the design's own driven pin edges,
        # before the DATA0 packet is delivered on the pins.
        edges = {
            "oe0": chip.edges("uio_oe[0]"),
            "oe1": chip.edges("uio_oe[1]"),
            "out0": chip.edges("uio_out[0]"),
            "out1": chip.edges("uio_out[1]"),
        }
        decoded = decode_setup_token(edges, chip.mhz)
        # Deliver a good DATA0 by driving the pins directly.
        drive_usb_packet(chip, build_data0_bits(PAYLOAD))
        status = wait_halt(chip, drv)
        active = chip.cycle - t_start
        pkt4 = drv.read_pkt(4, 1)[0]
        pkt16, pkt17 = drv.read_pkt(16, 2)
        irq_status = (drv.read_global(GLOBAL_IRQ_CTRL) >> 8) & 0xF
        result = {
            "decoded": decoded,
            "complaints": chip.complaints(),
            "pkt4": pkt4,
            "pkt16": pkt16,
            "pkt17": pkt17,
            "irq_pin": chip.bit("uo_out[1]"),
            "irq_status": irq_status,
            "active": active,
            "status": status,
            "unknown": _outputs_known(chip),
        }
        _GOOD["outcome"] = ("ok", result)
        return result
    except Exception as e:
        _GOOD["outcome"] = ("err", e)
        raise


# ---------------------------------------------------------------------------
# Promise 1: wire format (40 cyc/bit, sync 0x80 LSB-first, NRZI, idle J,
# differential drive, ones-only stuffing after six 1s, no idle gaps)
# ---------------------------------------------------------------------------
def p1_wire_format():
    try:
        r = good_transaction()
        if r["complaints"]:
            raise AssertionError(f"complaints during the transaction: {r['complaints']!r}")
        if r["unknown"]:
            raise AssertionError(f"output unknown during the transaction: {r['unknown']}")
        d = r["decoded"]
        intervals = d["transition_intervals"]
        if not intervals:
            raise AssertionError("no driven line transitions captured for the SETUP token")
        shortest = min(intervals)
        if not (BIT_CYCLES - BIT_TOL <= shortest <= BIT_CYCLES + BIT_TOL):
            raise AssertionError(
                f"shortest line-transition spacing {shortest} cycles, "
                f"contract wants {BIT_CYCLES} cyc/bit")
        for iv in intervals:
            if abs(iv - round(iv / BIT_CYCLES) * BIT_CYCLES) > BIT_TOL:
                raise AssertionError(
                    f"line-transition spacing {iv} cycles is not a whole "
                    f"number of {BIT_CYCLES}-cycle bits (gap / wrong period)")
        if d["sync"] != 0x80:
            raise AssertionError(f"sync 0x{d['sync']:02x}, contract wants 0x80")
        print(f"PASS p1 wire format (shortest transition {shortest} cycles, "
              f"{d['data_bits']} wire bits, {d['stuff_count']} stuff bits, "
              f"sync 0x80 LSB-first, NRZI, differential, grid-aligned)")
    except Exception as e:
        print(f"FAIL p1 wire format: {e!r}")


# ---------------------------------------------------------------------------
# Promise 2: SETUP token (PID 0x2D, address 0, endpoint 0, CRC5; then SE0 for
# exactly 80 cycles and idle J for exactly 40 cycles)
# ---------------------------------------------------------------------------
def p2_setup_token():
    try:
        r = good_transaction()
        if r["complaints"]:
            raise AssertionError(f"complaints during the transaction: {r['complaints']!r}")
        d = r["decoded"]
        if d["pid"] != 0x2D:
            raise AssertionError(f"SETUP PID 0x{d['pid']:02x}, contract wants 0x2D")
        if any(d["token_bits"]):
            raise AssertionError(f"SETUP address/endpoint bits {d['token_bits']} "
                                 f"!= eleven zeros")
        if d["crc5"] != d["crc5_expected"]:
            raise AssertionError(f"SETUP CRC5 0x{d['crc5']:02x} != computed "
                                 f"0x{d['crc5_expected']:02x}")
        if not (2 * BIT_CYCLES - BIT_TOL <= d["se0_duration"] <= 2 * BIT_CYCLES + BIT_TOL):
            raise AssertionError(f"SE0 EOP {d['se0_duration']} cycles, "
                                 f"contract wants exactly {2 * BIT_CYCLES}")
        if not (BIT_CYCLES - BIT_TOL <= d["j_duration"] <= BIT_CYCLES + 8):
            raise AssertionError(f"idle-J after SE0 {d['j_duration']} cycles, "
                                 f"contract wants exactly {BIT_CYCLES}")
        print(f"PASS p2 SETUP token (PID 0x2D, address 0, endpoint 0, "
              f"CRC5 0x{d['crc5']:02x}, SE0 {d['se0_duration']} cyc, "
              f"J {d['j_duration']} cyc)")
    except Exception as e:
        print(f"FAIL p2 SETUP token: {e!r}")


# ---------------------------------------------------------------------------
# Promise 3: receive DATA0 (payload 0x12 0x34); on success PKT[16]=0x0012,
# PKT[17]=0x0034, PKT[4]=0, then HALT and raise the lane IRQ
# ---------------------------------------------------------------------------
def p3_data0_success():
    try:
        r = good_transaction()
        if r["pkt4"] != 0:
            raise AssertionError(f"PKT[4]=0x{r['pkt4']:04x}, contract wants status 0 (success)")
        if r["pkt16"] != 0x0012 or r["pkt17"] != 0x0034:
            raise AssertionError(
                f"PKT[16]=0x{r['pkt16']:04x} PKT[17]=0x{r['pkt17']:04x}, "
                f"contract wants 0x0012/0x0034")
        if not ((r["status"] & 0x10) and not (r["status"] & 0x01)):
            raise AssertionError(f"lane 0 not halted: LANE_RUN=0x{r['status']:04x}")
        if r["irq_pin"] != 1 or not (r["irq_status"] & 0x1):
            raise AssertionError(
                f"lane IRQ not raised: uo_out[1]={r['irq_pin']} IRQ_STATUS=0x{r['irq_status']:x}")
        if r["active"] >= 100000:
            raise AssertionError(f"active simulation {r['active']} cycles >= 100000")
        if r["unknown"]:
            raise AssertionError(f"output unknown during the transaction: {r['unknown']}")
        print(f"PASS p3 DATA0 success (PKT[16]=0x0012, PKT[17]=0x0034, PKT[4]=0, "
              f"HALT+IRQ, {r['active']} active cycles)")
    except Exception as e:
        print(f"FAIL p3 DATA0 success: {e!r}")


# ---------------------------------------------------------------------------
# Promise 4: status codes -- 1 CRC error, 2 receive timeout, 3 sync/stuffing
# error; on any error PKT[16] and PKT[17] stay 0xAAAA and the lane halts
# ---------------------------------------------------------------------------
def _run_error_transaction(corrupt_crc_bit=None, timeout=False, stuffing_violation=False):
    if Chip is None:
        raise RuntimeError("chip_board is not available in this engine")
    # Self-check of the reference CRC16-USB used to build the test packets.
    if crc16_usb(b"123456789") != 0xB4C8:
        raise AssertionError("internal error: CRC16-USB reference does not match 0xB4C8")
    chip = Chip()
    chip.reset(ui_in=UI_IDLE, uio_in=UIO_IDLE_J)
    chip.step(4)
    drv = make_driver(chip)
    words = load_image()
    drv.load_lane(0, words, start_pc=0)
    drv.write_pkt(4, [0xAAAA, 0x0000])
    drv.write_pkt(16, [0xAAAA, 0xAAAA, 0x0000])
    drv.configure_irq(0x01, clear_sw_mask=0x0F)
    drv.start_lanes(0x1)
    t_start = chip.cycle
    if not timeout:
        # Wait for the firmware to finish the SETUP token and release the pins.
        if not chip.until("uio_oe[0]", 1, most=20000):
            raise AssertionError("lane 0 never drove uio[0] (no SETUP transmission)")
        if not chip.until("uio_oe[0]", 0, most=20000):
            raise AssertionError("lane 0 never released uio[0] after the SETUP token")
        chip.step(20)   # let the receiver enable before the first edge
        if stuffing_violation:
            # Payload full of 1s sent without stuffing: seven consecutive 1s
            # violate the ones-only rule and must be reported as status 3.
            bits = build_data0_bits([0xFF, 0xFF], no_stuff=True)
        else:
            bits = build_data0_bits(PAYLOAD, corrupt_crc_bit=corrupt_crc_bit)
        drive_usb_packet(chip, bits)
    status = wait_halt(chip, drv)
    active = chip.cycle - t_start
    pkt4 = drv.read_pkt(4, 1)[0]
    pkt16, pkt17 = drv.read_pkt(16, 2)
    return {
        "pkt4": pkt4, "pkt16": pkt16, "pkt17": pkt17, "active": active,
        "status": status, "unknown": _outputs_known(chip),
    }


def _check_error(r, expect_status, what):
    if r["pkt4"] != expect_status:
        raise AssertionError(f"{what}: PKT[4]=0x{r['pkt4']:04x}, contract wants status {expect_status}")
    if r["pkt16"] != 0xAAAA or r["pkt17"] != 0xAAAA:
        raise AssertionError(
            f"{what}: PKT[16]=0x{r['pkt16']:04x} PKT[17]=0x{r['pkt17']:04x}, "
            f"contract wants both to stay 0xAAAA on error")
    if not ((r["status"] & 0x10) and not (r["status"] & 0x01)):
        raise AssertionError(f"{what}: lane 0 not halted: LANE_RUN=0x{r['status']:04x}")
    if r["active"] >= 100000:
        raise AssertionError(f"{what}: active simulation {r['active']} cycles >= 100000")
    if r["unknown"]:
        raise AssertionError(f"{what}: output unknown during the transaction: {r['unknown']}")


def p4_error_status():
    try:
        rng = random.Random(SEED)
        crc_bit = rng.randrange(16)
        # (a) one corrupted CRC bit -> status 1
        _check_error(_run_error_transaction(corrupt_crc_bit=crc_bit), 1,
                     f"corrupted CRC bit {crc_bit}")
        # (b) no DATA0 packet -> receive timeout after 4096 cycles -> status 2
        _check_error(_run_error_transaction(timeout=True), 2, "receive timeout")
        # (c) stuffing violation -> status 3
        _check_error(_run_error_transaction(stuffing_violation=True), 3, "stuffing violation")
        print("PASS p4 error statuses (CRC error=1, timeout=2, stuffing error=3; "
              "PKT[16]/PKT[17] stay 0xAAAA and the lane halts)")
    except Exception as e:
        print(f"FAIL p4 error status: {e!r}")


p1_wire_format()
p2_setup_token()
p3_data0_success()
p4_error_status()
