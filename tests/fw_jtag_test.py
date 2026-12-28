"""Tests for fw/jtag.s -- Chronos-16 JTAG TAP controller (tt_um_chronos Lane 0).

Each promise gets its own function.  Every function is run from __main__
with exceptions turned into one FAIL line, and also usable as a plain
pytest test (no arguments).  The JTAG target is the board's own
chip.jtag_target part; the host side uses sw/loader.ChronosDriver over
run_spi_on_step, exactly as the contract describes.
"""
import random
from pathlib import Path

from assembler import assemble
from chip_board import Chip
from loader import (
    GLOBAL_IRQ_CTRL,
    GLOBAL_LANE_RUN,
    ChronosDriver,
    run_spi_on_step,
)


# ---------------------------------------------------------------- helpers

def _driver(chip):
    """ChronosDriver over the board.  MISO is only sampled while
    cs_n=0 and sck=1, so the trailing host_if prefetch of an
    unwritten PKT word (X) can never be mistaken for data."""

    def step_fn(ui_in, uio_in=0):
        chip.set(ui_in=ui_in)  # leave uio_in alone: target / stuck TDO persists
        chip.step(1)
        uo = chip.bit("uo_out[0]") if (ui_in & 0x3) == 0x2 else 0
        return (uo, 0, 0)

    return ChronosDriver(lambda tx: run_spi_on_step(step_fn, tx, half_period=4))


def _as_list(v):
    if isinstance(v, (list, tuple)):
        return [int(x) & 0xFFFF for x in v]
    return [int(v) & 0xFFFF]


def _word(v):
    return _as_list(v)[0]


def _dcyc(chip, t2, t1):
    return round((t2 - t1) * chip.mhz / 1000.0)


def _level_at(edges, t, init=0, inclusive=False):
    lvl = init
    for te, v in edges:
        if te < t or (inclusive and te <= t):
            lvl = v
        else:
            break
    return lvl


# ------------------------------------------------------------ TAP decode
# Reconstruct the TAP state machine purely from the controller pins the
# firmware drives (TCK/TMS/TDI, sampled on rising TCK).  This checks the
# sequence the contract promises; the target itself supplies TDO.

_TRANS = {
    "TEST_RESET": {1: "TEST_RESET", 0: "RUN_IDLE"},
    "RUN_IDLE": {1: "SELECT_DR", 0: "RUN_IDLE"},
    "SELECT_DR": {1: "SELECT_IR", 0: "CAPTURE_DR"},
    "CAPTURE_DR": {1: "EXIT1_DR", 0: "SHIFT_DR"},
    "SHIFT_DR": {1: "EXIT1_DR", 0: "SHIFT_DR"},
    "EXIT1_DR": {1: "UPDATE_DR", 0: "PAUSE_DR"},
    "PAUSE_DR": {1: "EXIT2_DR", 0: "PAUSE_DR"},
    "EXIT2_DR": {1: "UPDATE_DR", 0: "SHIFT_DR"},
    "UPDATE_DR": {1: "SELECT_DR", 0: "RUN_IDLE"},
    "SELECT_IR": {1: "SELECT_IR", 0: "CAPTURE_IR"},
    "CAPTURE_IR": {1: "EXIT1_IR", 0: "SHIFT_IR"},
    "SHIFT_IR": {1: "EXIT1_IR", 0: "SHIFT_IR"},
    "EXIT1_IR": {1: "UPDATE_IR", 0: "PAUSE_IR"},
    "PAUSE_IR": {1: "EXIT2_IR", 0: "PAUSE_IR"},
    "EXIT2_IR": {1: "UPDATE_IR", 0: "SHIFT_IR"},
    "UPDATE_IR": {1: "SELECT_DR", 0: "RUN_IDLE"},
}


def _tap(chip):
    rises = [t for t, v in chip.edges("uio_out[0]") if v == 1]
    falls = [t for t, v in chip.edges("uio_out[0]") if v == 0]
    tms_e = chip.edges("uio_out[1]")
    tdi_e = chip.edges("uio_out[2]")
    state = "TEST_RESET"
    first_high = 0
    for t in rises:
        if _level_at(tms_e, t) == 1:
            first_high += 1
        else:
            break
    ir_values, dr_shifts = [], []
    cur = []
    for t in rises:
        tms = _level_at(tms_e, t)
        if state in ("SHIFT_IR", "SHIFT_DR"):
            cur.append(_level_at(tdi_e, t))
        nxt = _TRANS[state][tms]
        if state in ("SHIFT_IR", "SHIFT_DR") and nxt != state:
            if state == "SHIFT_IR":
                ir_values.append(sum(b << i for i, b in enumerate(cur)))
            else:
                dr_shifts.append(list(cur))
            cur = []
        state = nxt
    return {
        "rises": rises, "falls": falls, "first_high": first_high,
        "ir": ir_values, "dr": dr_shifts, "final_state": state,
    }


def _check_tck_period(chip):
    rises = [t for t, v in chip.edges("uio_out[0]") if v == 1]
    falls = [t for t, v in chip.edges("uio_out[0]") if v == 0]
    assert rises, "no TCK rising edges seen"
    # Promise 2 only requires firmware to drive TCK low first.  From the
    # harness's initial pin state that drive may appear as a falling
    # edge, so the first recorded edge must not be required to be
    # rising; what matters is that TCK is low before the first rise.
    assert _level_at(chip.edges("uio_out[0]"), rises[0]) == 0, \
        "TCK not low before first rising edge"
    for a, b in zip(rises, rises[1:]):
        p = _dcyc(chip, b, a)
        assert 57 <= p <= 63, f"TCK period {p} cycles, contract wants 60 (1 MHz)"
    for a in rises:
        nxt = [f for f in falls if f > a]
        if nxt:
            h = _dcyc(chip, nxt[0], a)
            assert 27 <= h <= 33, f"TCK high half-period {h} cycles, want 30"
    for a in falls:
        if a < rises[0]:
            # Initial drive-low before the first rise: Promise 2 sets
            # no duration for it, so it is not a TCK half-period.
            continue
        nxt = [r_ for r_ in rises if r_ > a]
        if nxt:
            h = _dcyc(chip, nxt[0], a)
            assert 27 <= h <= 33, f"TCK low half-period {h} cycles, want 30"


def _check_change_timing(chip):
    """TMS/TDI change only while TCK is low, >=15 cycles before the
    next rising edge (1 cycle of slack for rough-board pad jitter)."""
    rises = [t for t, v in chip.edges("uio_out[0]") if v == 1]
    tck_e = chip.edges("uio_out[0]")
    for pin, name in (("uio_out[1]", "TMS"), ("uio_out[2]", "TDI")):
        for t, _v in chip.edges(pin):
            lvl = _level_at(tck_e, t, inclusive=True)
            assert lvl == 0, f"{name} changed at {t} ns while TCK is high"
            nxt = [r for r in rises if r > t]
            assert nxt, f"{name} changed at {t} ns with no following TCK rising edge"
            d = _dcyc(chip, nxt[0], t)
            assert d >= 14, \
                f"{name} changed {d} cycles before next TCK rising edge, want >=15"


def _rx_ok(data, bits, rx):
    """BYPASS_RX must be the shifted-in data, LSB first, first received
    bit at bit 0.  Accept the three sampling alignments that differ only
    in whether the first falling-edge sample is the pre-shift bypass
    value, the just-shifted bit, or the previous bit; the shifted data
    itself must match exactly for all but the unknown first bit."""
    if bits == 1:
        return rx in (0, 1)
    mask = (1 << bits) - 1
    if rx & ~mask:
        return False
    if (rx & mask) == (data & mask):
        return True
    if ((rx >> 1) & ((1 << (bits - 1)) - 1)) == (data & ((1 << (bits - 1)) - 1)):
        return True
    if (rx & mask) == ((data >> 1) & mask):
        return True
    return False


# ------------------------------------------------------------------ run

_CACHE = {}


def _run(lo, hi, bits, reserved=0, attach=True, tdo_input=None, fresh=False):
    key = (lo & 0xFFFF, hi & 0xFFFF, bits, reserved & 0xFFFF, attach, tdo_input)
    if fresh:
        _CACHE.pop(key, None)
    if key in _CACHE:
        return _CACHE[key]
    words = assemble(Path("fw/jtag.s").read_text())
    chip = Chip(mhz=60)
    target = chip.jtag_target(
        tck="uio[0]", tms="uio[1]", tdi="uio[2]", tdo="uio[3]") if attach else None
    drv = _driver(chip)
    drv.configure_irq(0x01, 0x01)  # enable lane-0 IRQ, clear sticky first
    # PKT[0..3] inputs, PKT[4..15] zero, PKT[16..20] sentinel, PKT[21] guard
    drv.write_pkt(0, [key[0], key[1], bits, key[3]] + [0] * 12 +
                  [0xA5A5] * 5 + [0])
    drv.load_lane(0, words, start_pc=0)
    if tdo_input is not None:
        chip.set(uio_in=tdo_input)
    drv.start_lanes(0x1)
    for _ in range(120):
        if not (drv.read_global(GLOBAL_LANE_RUN) & 1):
            break
        chip.step(2000)
    lane_run = drv.read_global(GLOBAL_LANE_RUN)
    irq_ctrl = drv.read_global(GLOBAL_IRQ_CTRL)
    out = _as_list(drv.read_pkt(16, 5))
    res = {
        "chip": chip, "drv": drv, "target": target, "words": words,
        "halted": not (lane_run & 1),
        "halted_bit": bool(lane_run & 0x10),
        "irq_status": (irq_ctrl >> 8) & 0xFF,
        "status": out[0], "idcode": out[2] << 16 | out[1],
        "id_lo": out[1], "id_hi": out[2],
        "rx": out[4] << 16 | out[3],
        "rx_lo": out[3], "rx_hi": out[4],
        "out": out, "pkt_in": _as_list(drv.read_pkt(0, 4)),
        "csr0": drv.read_csr(0, 0), "csr1": drv.read_csr(0, 1),
        "csr6": drv.read_csr(0, 6),
        "lo": key[0], "hi": key[1], "bits": bits, "reserved": key[3],
    }
    try:
        res["items"] = target.items if target is not None else None
    except Exception:
        res["items"] = None
    _CACHE[key] = res
    return res


def _check_halted(r, what=""):
    assert r["halted"], f"{what}lane 0 still running after timeout"
    assert r["halted_bit"], f"{what}halted_inst bit not set in LANE_RUN"
    assert r["irq_status"] & 1, \
        f"{what}lane-0 IRQ not raised (IRQ_STATUS={r['irq_status']:#x})"


def _check_inputs(r):
    assert r["pkt_in"] == [r["lo"], r["hi"], r["bits"], r["reserved"]], \
        f"PKT[0..3] changed by firmware: {r['pkt_in']} != " \
        f"[{r['lo']:#x},{r['hi']:#x},{r['bits']},{r['reserved']:#x}]"


def _check_late(r):
    assert not (r["csr6"] & (1 << 12)), \
        f"LATE flag set (CSR6={r['csr6']:#06x}) -- deadline missed"


# ---------------------------------------------------------------- promise 1

def test_p1_assemble_and_complete():
    """Promise 1: assembles to <=512 words; load Lane 0 at PC=0, start
    lanes 0x1, firmware writes PKT[16..20], raises IRQ and HALTs."""
    words = assemble(Path("fw/jtag.s").read_text())
    assert 0 < len(words) <= 512, f"fw/jtag.s assembled to {len(words)} words"
    r = _run(0xBEEF, 0xDEAD, 32)
    _check_halted(r, "p1: ")
    assert all(v != 0xA5A5 for v in r["out"]), \
        f"PKT[16..20] left at sentinel {r['out']}"
    assert r["status"] == 0, f"expected STATUS=0 with a device, got {r['status']}"
    assert r["idcode"] not in (0, 0xFFFFFFFF), f"bad IDCODE {r['idcode']:#010x}"
    assert chip_irq_high(r), "uo_out[1] (HOST_IRQ) not high after HALT with IRQ mask set"
    _check_inputs(r)


def chip_irq_high(r):
    return r["chip"].bit("uo_out[1]") == 1


# ---------------------------------------------------------------- promise 2

def test_p2_startup_ir_dr():
    """Promise 2: TCK low, >=5 TMS-high cycles then one TMS-low into
    RTI; IR 0x01 LSB-first, 32-bit DR capture, then IR 0xFF."""
    r = _run(0xBEEF, 0xDEAD, 32)
    _check_halted(r, "p2: ")
    _check_tck_period(r["chip"])
    tap = _tap(r["chip"])
    assert tap["first_high"] >= 5, \
        f"only {tap['first_high']} initial TMS-high TCK cycles, want >=5"
    assert tap["ir"] == [0x01, 0xFF], \
        f"IR shifts (LSB-first) {tap['ir']}, want [0x01, 0xFF]"
    assert len(tap["dr"]) >= 1 and len(tap["dr"][0]) == 32, \
        f"first DR shift is {len(tap['dr'][0]) if tap['dr'] else 0} bits, want 32"
    assert len(tap["dr"]) >= 2, f"only {len(tap['dr'])} DR shifts seen, want >=2"
    _check_late(r)
    assert r["status"] == 0, f"STATUS={r['status']} with a real target"


# ---------------------------------------------------------------- promise 3

def test_p3_bypass_shift():
    """Promise 3: BYPASS shifts PKT[0..1] LSB-first for PKT[2] bits,
    TDO sampled into PKT[19..20] (first received = bit 0), then >=1
    TMS-high cycle into Update-DR and back to Run-Test/Idle."""
    cases = [
        (0xBEEF, 0xDEAD, 32),   # full word, highest value
        (0x0001, 0x0000, 1),    # one bit, lowest value
        (0xA5C3, 0x1234, 16),   # one word: HI must not be shifted
        (0xACE1, 0x0001, 17),   # one more than a word: bit 16 from HI
    ]
    for lo, hi, bits in cases:
        r = _run(lo, hi, bits)
        _check_halted(r, f"p3 bits={bits}: ")
        assert r["status"] == 0, f"bits={bits}: STATUS={r['status']}"
        data = (hi << 16) | lo
        expect = [(data >> i) & 1 for i in range(bits)]
        tap = _tap(r["chip"])
        assert len(tap["dr"]) == 2, \
            f"bits={bits}: {len(tap['dr'])} DR shifts, want exactly 2"
        assert tap["dr"][1] == expect, \
            f"bits={bits}: BYPASS TDI {tap['dr'][1]}, want LSB-first {expect}"
        assert _rx_ok(data, bits, r["rx"]), \
            f"bits={bits}: BYPASS_RX={r['rx']:#010x}, data={data:#010x}"
        if bits < 32:
            assert r["rx"] < (1 << bits), \
                f"bits={bits}: RX has bits above {bits-1}: {r['rx']:#x}"
        assert tap["final_state"] == "RUN_IDLE", \
            f"bits={bits}: TAP ends in {tap['final_state']}, want RUN_IDLE"
        _check_inputs(r)
        _check_late(r)


# ---------------------------------------------------------------- promise 4

def test_p4_status_and_pin_safety():
    """Promise 4: STATUS=0 only for a real IDCODE; 0x00000000 and
    0xFFFFFFFF give STATUS=1 but are still reported.  Never drives P3,
    never changes TMS/TDI while TCK is high, never writes PKT[0..3]."""
    # Valid device, reserved input deliberately garbage (ignored).
    r = _run(0x55AA, 0x33CC, 32, reserved=0xFFFF)
    _check_halted(r, "p4 valid: ")
    assert r["status"] == 0 and r["idcode"] not in (0, 0xFFFFFFFF), \
        f"valid run: STATUS={r['status']} IDCODE={r['idcode']:#010x}"
    _check_inputs(r)
    # No device: TDO held low, no jtag_target at all.
    z = _run(0x0000, 0x0000, 32, attach=False, tdo_input=0)
    _check_halted(z, "p4 no-device: ")
    assert (z["idcode"], z["status"]) == (0x00000000, 1), \
        f"no-device: IDCODE={z['idcode']:#010x} STATUS={z['status']}, want 0 / 1"
    assert z["rx"] == 0, f"no-device: BYPASS_RX={z['rx']:#010x}, want 0"
    # Stuck bus: TDO held high (uio[3]).
    s = _run(0x0000, 0x0000, 32, attach=False, tdo_input=0x8)
    _check_halted(s, "p4 stuck-high: ")
    assert (s["idcode"], s["status"]) == (0xFFFFFFFF, 1), \
        f"stuck-high: IDCODE={s['idcode']:#010x} STATUS={s['status']}, want FFFFFFFF / 1"
    assert s["rx"] == 0xFFFFFFFF, \
        f"stuck-high: BYPASS_RX={s['rx']:#010x}, want FFFFFFFF"
    # Pin safety on the valid run.
    chip = r["chip"]
    assert chip.bit("uio_oe[3]") == 0, "P3 (TDO, uio[3]) is driven"
    assert all(v == 0 for _t, v in chip.edges("uio_oe[3]")), \
        "uio_oe[3] went high at some point -- P3 driven"
    assert (r["csr1"] >> 4) & 0xF == 0x7, \
        f"CSR1 OE nibble {((r['csr1'] >> 4) & 0xF):#x}, want P0..P2 driven, P3 not"
    assert r["csr0"] == 0x3210, f"PIN_MAP CSR0={r['csr0']:#06x}, want 0x3210"
    _check_change_timing(chip)
    _check_late(r)
    # Same thing twice: a second identical run must give the same result.
    again = _run(0x55AA, 0x33CC, 32, reserved=0xFFFF, fresh=True)
    assert again["idcode"] == r["idcode"] and again["rx"] == r["rx"], \
        f"repeat run differs: IDCODE {again['idcode']:#x} vs {r['idcode']:#x}, " \
        f"RX {again['rx']:#x} vs {r['rx']:#x}"


# ------------------------------------------------------------- random runs

def test_p5_random_runs():
    """Random (fixed seed) BYPASS data/lengths, checked against a
    simple LSB-first calculation of the expected TDI and RX values."""
    rng = random.Random(0xC405)
    cases = []
    for _ in range(4):
        cases.append((rng.randrange(0x10000), rng.randrange(0x10000),
                      rng.choice([1, 2, 3, 8, 16, 17, 31, 32]),
                      rng.randrange(0x10000)))
    cases.append((0xFFFF, 0xFFFF, 32, 0))  # all ones
    cases.append((0x0000, 0x0000, 32, 0))  # all zeros
    for lo, hi, bits, reserved in cases:
        r = _run(lo, hi, bits, reserved=reserved)
        _check_halted(r, f"random bits={bits}: ")
        assert r["status"] == 0 and r["idcode"] not in (0, 0xFFFFFFFF), \
            f"bits={bits} data={lo:#06x}/{hi:#06x}: STATUS={r['status']} " \
            f"IDCODE={r['idcode']:#010x}"
        data = (hi << 16) | lo
        tap = _tap(r["chip"])
        assert tap["ir"] == [0x01, 0xFF], f"bits={bits}: IR {tap['ir']}"
        assert len(tap["dr"]) == 2 and len(tap["dr"][0]) == 32, \
            f"bits={bits}: DR shifts {[len(d) for d in tap['dr']]}"
        assert tap["dr"][1] == [(data >> i) & 1 for i in range(bits)], \
            f"bits={bits}: BYPASS TDI mismatch for data {data:#010x}"
        assert _rx_ok(data, bits, r["rx"]), \
            f"bits={bits}: BYPASS_RX={r['rx']:#010x} for data {data:#010x}"
        assert tap["final_state"] == "RUN_IDLE", \
            f"bits={bits}: ends in {tap['final_state']}"
        _check_inputs(r)
        _check_late(r)


if __name__ == "__main__":
    for _fn in (test_p1_assemble_and_complete, test_p2_startup_ir_dr,
                test_p3_bypass_shift, test_p4_status_and_pin_safety,
                test_p5_random_runs):
        try:
            _fn()
            print(f"PASS {_fn.__name__}")
        except Exception as _exc:
            print(f"FAIL {_fn.__name__}: {_exc!r}")
