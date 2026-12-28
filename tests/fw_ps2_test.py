"""Tests for fw/ps2.s (PS/2 keyboard host receiver, Lane 0).

Promises are numbered as in contracts/fw_ps2.md:
  1 assemble <=512 words, load at PC=0, start, completion writes + IRQ + HALT
  2 11-bit frames, falling-edge sampling, LSB-first, odd parity, start/stop
     validation, any clock rate up to 60 kHz, edge-driven (stretch tolerant)
  3 valid -> store + GOT++; parity -> STATUS 1; bad start/stop -> STATUS 2,
     halting without storing the bad byte
  4 no falling edge for 600,000 cycles (idle or mid-frame) -> STATUS 3
  5 never drives uio[0]/uio[1]; never writes PKT[0] or any address other
     than PKT[16..15+COUNT-1], PKT[32], PKT[33], PKT[34]
  6 half=500 (60 kHz) for every frame-driven test except one 12.5 kHz
     smoke case; the three Promise 4 tests keep the 600,000-cycle wait
     and return as soon as the lane halts.

Every sub-test is independent: it runs on a fresh Chip, loads only what
it needs (PKT[0], the data-region guard sentinels, PKT[32..34] plus the
PKT[35] prefetch guard), and asserts only its own promise.  The full-PKT
sentinel scan is used in exactly one dedicated sub-test.
"""
import random
from pathlib import Path

from assembler import assemble
from chip_board import Chip
from loader import ChronosDriver, GLOBAL_IRQ_CTRL, GLOBAL_LANE_RUN, run_spi_on_step

SENT = 0xA000  # PKT[i] guard sentinel: SENT|i, so stray writes are visible
HALF = 500     # 60 MHz / (2 * 60 kHz): every frame-driven test except one

_WORDS = None


def _get_words():
    global _WORDS
    if _WORDS is None:
        _WORDS = assemble(Path('fw/ps2.s').read_text())
    return _WORDS


# ---------------------------------------------------------------- helpers

def _driver(chip):
    def step_fn(ui_in, uio_in):
        # Only ui_in (the host SPI port) is driven here; uio_in is left
        # alone so manual stimulus keeps control of uio[0]/uio[1] while
        # SPI polls are in flight.  MISO is sampled only while SCK is
        # high, so a trailing prefetch of an unwritten word cannot
        # surface as an X on the sampled value.
        chip.set(ui_in=ui_in)
        chip.step(1)
        return (chip.uo_out if (ui_in & 2) else 0, chip.uio_out, chip.uio_oe)
    return ChronosDriver(lambda tx: run_spi_on_step(step_fn, tx, half_period=4))


def _as_list(v):
    if isinstance(v, (list, tuple, bytes, bytearray)):
        return list(v)
    return [v]


def _setup(chip, count, full=False):
    """Minimal setup: PKT[0]=count, data-region guard sentinels (one extra
    word past the region, as a read-prefetch guard), and PKT[32..35]
    (the last two are the status words plus a prefetch guard).  Only the
    dedicated stray-write sub-test asks for `full`, which additionally
    fills all 512 PKT words with sentinels."""
    words = _get_words()
    assert 0 < len(words) <= 512, f'fw/ps2.s assembled to {len(words)} words, want 1..512'
    chip.set(uio_in=3)  # PS/2 idle: CLK=1, DATA=1
    drv = _driver(chip)
    if full:
        vals = [SENT | i for i in range(512)]
        vals[0] = count
        for base in range(0, 512, 64):
            drv.write_pkt(base, vals[base:base + 64])
    else:
        drv.write_pkt(0, [count])
        # count+1 words: the data region plus one guard past it.
        drv.write_pkt(16, [SENT | i for i in range(16, 17 + count)])
        drv.write_pkt(32, [SENT | i for i in range(32, 36)])
    drv.load_lane(0, words, start_pc=0)
    drv.write_csr(0, 0, 0x0010)  # PIN_MAP: P0=uio[0], P1=uio[1]
    drv.configure_irq(1)
    drv.start_lanes(1)
    chip.set(uio_in=3)
    return drv


def _wait_halt(chip, drv, max_cycles=2_000_000, chunk=5000):
    elapsed = 0
    while elapsed < max_cycles:
        if not (drv.read_global(GLOBAL_LANE_RUN) & 1):
            return True
        chip.step(chunk)
        elapsed += chunk
    return not (drv.read_global(GLOBAL_LANE_RUN) & 1)


def _wait_timeout(chip, drv):
    """Promise 4 wait: poll in small chunks so the test returns as soon
    as the lane halts (the 600,000-cycle contract timeout), with headroom
    for the firmware's final writes."""
    return _wait_halt(chip, drv, max_cycles=1_200_000, chunk=1000)


def _status(drv):
    st, ef, g = _as_list(drv.read_pkt(32, 3))
    return st, ef, g


def _expect_status(drv, status, error_frame, got):
    actual = _status(drv)
    assert actual == (status, error_frame, got), \
        f'STATUS/ERROR_FRAME/GOT = {actual}, want {(status, error_frame, got)}'


def _check_results(drv, count, data, status, error_frame, got):
    if count:
        got_data = _as_list(drv.read_pkt(16, count))
        assert got_data == [b & 0xFF for b in data], \
            f'data PKT[16..] = {got_data}, want {[b & 0xFF for b in data]}'
    _expect_status(drv, status, error_frame, got)


def _check_irq(chip, drv):
    reg = drv.read_global(GLOBAL_IRQ_CTRL)
    assert (reg >> 8) & 1, f'IRQ_STATUS lane 0 not set after completion, IRQ_CTRL={reg:#06x}'
    assert chip.bit('uo_out[1]') == 1, 'HOST_IRQ uo_out[1] is not 1 after completion'


def _check_no_drive(chip):
    for pin in ('uio_oe[0]', 'uio_oe[1]'):
        bad = [(t, v) for t, v in chip.edges(pin) if v != 0]
        assert not bad, f'firmware drove {pin}: edges {bad[:4]}'
    assert chip.bit('uio_oe[0]') == 0, 'uio_oe[0] is 1 after halt'
    assert chip.bit('uio_oe[1]') == 0, 'uio_oe[1] is 1 after halt'


def _read_all_pkt(drv):
    # Only for the dedicated stray-write sub-test.
    out = []
    for base in range(0, 512, 64):
        out.extend(_as_list(drv.read_pkt(base, 64)))
    return out


def _check_stray(drv, count):
    all_pkt = _read_all_pkt(drv)
    assert len(all_pkt) == 512, f'read_pkt returned {len(all_pkt)} words, want 512'
    allowed = {0, 32, 33, 34} | set(range(16, 16 + count))
    for i, v in enumerate(all_pkt):
        if i in allowed:
            continue
        assert v == (SENT | i), f'stray write to PKT[{i}]: {v:#06x}, want sentinel {SENT | i:#06x}'


def _manual_bits(chip, byte, parity_flip=False, start=None, stop=None,
                 stretch_bit=-1, half=HALF, stretch_half=4000):
    """Drive one 11-bit PS/2 frame: DATA is set while CLK is high, then
    CLK falls (the sampling edge), then CLK rises again.  `stretch_bit`
    gets a much longer setup / CLK-low phase, proving the receiver is
    edge-driven rather than time-counting."""
    xor = 0
    for i in range(8):
        xor ^= (byte >> i) & 1
    parity = 1 ^ xor  # odd parity: parity bit = NOT XOR(data bits)
    if parity_flip:
        parity ^= 1
    bits = [0 if start is None else start]
    bits += [(byte >> i) & 1 for i in range(8)]
    bits.append(parity)
    bits.append(1 if stop is None else stop)
    for idx, bit in enumerate(bits):
        h = stretch_half if idx == stretch_bit else half
        chip.set(uio_in=1 | (bit << 1))  # CLK=1, DATA=bit
        chip.step(h)
        chip.set(uio_in=bit << 1)        # CLK=0 (falling edge -> sample)
        chip.step(h)
        chip.set(uio_in=1 | (bit << 1))  # CLK=1
        chip.step(h)
    chip.set(uio_in=3)
    chip.step(20)


def _send_frames(chip, drv, frames, half=HALF):
    """Send (byte, kwargs) frame specs by manual falling-edge stimulus."""
    for byte, kwargs in frames:
        _manual_bits(chip, byte, half=half, **kwargs)
    assert _wait_halt(chip, drv), f'lane did not HALT after frames {frames}'
    return drv


def _run_frames(chip, count, frames, half=HALF):
    """Fresh setup + frames + halt wait.  Returns the driver."""
    drv = _setup(chip, count)
    return _send_frames(chip, drv, frames, half=half)


def _frames(data, half=HALF):
    return [(b, {}) for b in data]


# ---------------------------------------------------------------- Promise 1

def test_p1_assemble_only(chip=None):
    """Promise 1: fw/ps2.s assembles cleanly to 1..512 words."""
    words = _get_words()
    assert 0 < len(words) <= 512, f'fw/ps2.s assembled to {len(words)} words, want 1..512'


def test_p1_single_frame(chip):
    """Promise 1: one frame at 60 kHz is stored and the lane halts."""
    drv = _run_frames(chip, 1, _frames([0x1C]))
    _check_results(drv, 1, [0x1C], status=0, error_frame=0, got=1)
    assert not (drv.read_global(GLOBAL_LANE_RUN) & 1), 'lane still running after HALT'


def test_p1_irq_on_completion(chip):
    """Promise 1: completion raises the lane IRQ and HALT output."""
    drv = _run_frames(chip, 1, _frames([0x1C]))
    _check_irq(chip, drv)


# ---------------------------------------------------------------- Promise 2

def test_p2_multibyte_scan_codes_12k5(chip):
    """Promise 2 (the one 12.5 kHz smoke case): multi-byte scan-code
    sequence, LSB-first, odd parity."""
    data = [0x1C, 0x11, 0x1C, 0xF0, 0x1C, 0x00, 0xFF, 0x80, 0x01, 0xA5]
    drv = _run_frames(chip, len(data), _frames(data), half=2400)
    _check_results(drv, len(data), data, status=0, error_frame=0, got=len(data))


def test_p2_rate_60khz(chip):
    """Promise 2: decoding at 60 kHz, including 0x00 and 0xFF."""
    data = [0x65, 0x14, 0x72, 0x00, 0xFF]
    drv = _run_frames(chip, len(data), _frames(data), half=HALF)
    _check_results(drv, len(data), data, status=0, error_frame=0, got=len(data))


def test_p2_clock_stretch(chip):
    """Promise 2: stretched bits at 60 kHz do not corrupt the count."""
    drv = _setup(chip, 2)
    _manual_bits(chip, 0xA5, stretch_bit=4, half=HALF, stretch_half=4000)
    _manual_bits(chip, 0x3C, stretch_bit=2, half=HALF, stretch_half=3000)
    assert _wait_halt(chip, drv), 'lane did not HALT after stretched frames'
    _check_results(drv, 2, [0xA5, 0x3C], status=0, error_frame=0, got=2)


def test_p2_random_16(chip):
    """Promises 2 + highest COUNT: 16 fixed-seed random bytes at 60 kHz,
    checked against the independently generated expected list."""
    rng = random.Random(20240613)
    data = [0x00, 0xFF, 0x80, 0x55, 0xAA] + [rng.randrange(256) for _ in range(11)]
    assert len(data) == 16
    drv = _run_frames(chip, 16, _frames(data), half=HALF)
    _check_results(drv, 16, data, status=0, error_frame=0, got=16)


def test_p2_single_bytes_edges(chip):
    """Promise 2 edges: 0x00, 0xFF, 0x80 and 0x01 in one run."""
    data = [0x00, 0xFF, 0x80, 0x01]
    drv = _run_frames(chip, len(data), _frames(data), half=HALF)
    _check_results(drv, len(data), data, status=0, error_frame=0, got=len(data))


# ---------------------------------------------------------------- Promise 3

def test_p3_parity_error(chip):
    """Promise 3: flipped parity on frame 2 -> STATUS 1, ERROR_FRAME 2,
    earlier bytes kept, bad byte not stored."""
    drv = _run_frames(chip, 3, [
        (0x1C, {}), (0x11, {}), (0x1C, {'parity_flip': True}),
    ], half=HALF)
    assert _as_list(drv.read_pkt(16, 2)) == [0x1C, 0x11], \
        f'bytes before error = {_as_list(drv.read_pkt(16, 2))}, want [28, 17]'
    _expect_status(drv, 1, 2, 2)
    assert _as_list(drv.read_pkt(18, 1))[0] == (SENT | 18), \
        'bad-parity byte was stored at PKT[18]'


def test_p3_parity_error_first(chip):
    """Promise 3 edge: parity error on the very first frame -> GOT 0."""
    drv = _run_frames(chip, 1, [(0x1C, {'parity_flip': True})], half=HALF)
    _expect_status(drv, 1, 0, 0)
    assert _as_list(drv.read_pkt(16, 1))[0] == (SENT | 16), \
        'bad-parity byte was stored at PKT[16]'


def test_p3_bad_start(chip):
    """Promise 3: start bit = 1 -> STATUS 2, ERROR_FRAME, HALT."""
    drv = _run_frames(chip, 2, [(0x1C, {}), (0x11, {'start': 1})], half=HALF)
    assert _as_list(drv.read_pkt(16, 1)) == [0x1C], 'first (good) byte was not kept'
    _expect_status(drv, 2, 1, 1)
    assert _as_list(drv.read_pkt(17, 1))[0] == (SENT | 17), \
        'frame with bad start was stored at PKT[17]'


def test_p3_bad_start_first(chip):
    """Promise 3 edge: bad start on the first frame -> GOT 0."""
    drv = _run_frames(chip, 1, [(0x1C, {'start': 1})], half=HALF)
    _expect_status(drv, 2, 0, 0)
    assert _as_list(drv.read_pkt(16, 1))[0] == (SENT | 16), \
        'frame with bad start was stored at PKT[16]'


def test_p3_bad_stop(chip):
    """Promise 3: stop bit = 0 -> STATUS 2, ERROR_FRAME, HALT."""
    drv = _run_frames(chip, 2, [(0x1C, {}), (0x11, {'stop': 0})], half=HALF)
    _expect_status(drv, 2, 1, 1)
    assert _as_list(drv.read_pkt(17, 1))[0] == (SENT | 17), \
        'frame with bad stop was stored at PKT[17]'


def test_p3_bad_stop_first(chip):
    """Promise 3 edge: bad stop on the first frame -> GOT 0."""
    drv = _run_frames(chip, 1, [(0xFF, {'stop': 0})], half=HALF)
    _expect_status(drv, 2, 0, 0)
    assert _as_list(drv.read_pkt(16, 1))[0] == (SENT | 16), \
        'frame with bad stop was stored at PKT[16]'


# ---------------------------------------------------------------- Promise 4

def test_p4_timeout_no_edge(chip):
    """Promise 4: no CLK falling edge -> STATUS 3, GOT 0; still running
    at 300,000 cycles (no premature timeout)."""
    drv = _setup(chip, 1)
    chip.set(uio_in=3)
    chip.step(300_000)
    assert drv.read_global(GLOBAL_LANE_RUN) & 1, \
        'lane halted before 600,000 cycles with no edge (premature timeout)'
    assert _wait_timeout(chip, drv), 'lane did not time out with no edge'
    _expect_status(drv, 3, 0, 0)
    assert _as_list(drv.read_pkt(16, 1))[0] == (SENT | 16), \
        'a byte was stored on timeout'


def test_p4_timeout_mid_frame(chip):
    """Promise 4: one falling edge (start bit), then no edge -> STATUS 3."""
    drv = _setup(chip, 1)
    chip.set(uio_in=1)  # CLK=1, DATA=0
    chip.step(150)
    chip.set(uio_in=0)  # CLK falls -> start bit sampled
    chip.step(150)
    chip.set(uio_in=1)  # CLK rises, DATA stays 0; no further edges
    chip.step(150)
    assert _wait_timeout(chip, drv), 'lane did not time out mid-frame'
    _expect_status(drv, 3, 0, 0)


def test_p4_timeout_after_good_frame(chip):
    """Promise 4: one good frame, then no edge -> STATUS 3, GOT 1."""
    drv = _setup(chip, 3)
    _manual_bits(chip, 0x1C, half=HALF)
    chip.set(uio_in=3)
    assert _wait_timeout(chip, drv), 'lane did not time out after one good frame'
    assert _as_list(drv.read_pkt(16, 1)) == [0x1C], 'good byte was lost on timeout'
    _expect_status(drv, 3, 0, 1)


# ---------------------------------------------------------------- Promise 5

def test_p5_no_drive(chip):
    """Promise 5: uio_oe[0:1] stay 0 throughout a received run."""
    drv = _run_frames(chip, 2, _frames([0x1C, 0x11]), half=HALF)
    _check_results(drv, 2, [0x1C, 0x11], status=0, error_frame=0, got=2)
    _check_no_drive(chip)


def test_p5_no_stray_writes_full_scan(chip):
    """Promise 5 (the one full-PKT scan): every address outside the
    allowed set keeps its sentinel, and PKT[0] is unchanged."""
    drv = _setup(chip, 4, full=True)
    _send_frames(chip, drv, _frames([0x1C, 0x11, 0xF0, 0x1C]), half=HALF)
    _check_results(drv, 4, [0x1C, 0x11, 0xF0, 0x1C], status=0, error_frame=0, got=4)
    _check_stray(drv, 4)
    assert _as_list(drv.read_pkt(0, 1)) == [4], \
        f'PKT[0]={_as_list(drv.read_pkt(0, 1))}, want [4]'


def test_p5_pin_map(chip):
    """Promise 5 setup: PIN_MAP CSR 0 is 0x0010 (P0=uio[0], P1=uio[1])."""
    drv = _run_frames(chip, 1, _frames([0x1C]), half=HALF)
    assert drv.read_csr(0, 0) == 0x0010, \
        f'PIN_MAP CSR0 = {drv.read_csr(0, 0):#06x}, want 0x0010'


def test_p5_count_zero(chip):
    """Edge: COUNT=0 stores nothing and halts (no frame is waited for)."""
    drv = _setup(chip, 0)
    chip.set(uio_in=3)
    assert _wait_halt(chip, drv, max_cycles=1_200_000), \
        'lane did not halt with COUNT=0'
    assert _as_list(drv.read_pkt(34, 1)) == [0], \
        f'GOT={_as_list(drv.read_pkt(34, 1))}, want [0] for COUNT=0'
    assert not (drv.read_global(GLOBAL_LANE_RUN) & 1), 'lane still running'
    assert _as_list(drv.read_pkt(0, 1)) == [0], 'PKT[0] was modified for COUNT=0'


def test_p5_count_17_does_not_hang(chip):
    """Edge: one more than the maximum COUNT (17) still halts and leaves
    PKT[0] untouched (the contract only promises 1..16, so no status
    value is asserted here)."""
    drv = _run_frames(chip, 17, _frames([0x1C] * 17), half=HALF)
    assert _as_list(drv.read_pkt(0, 1)) == [17], \
        f'PKT[0]={_as_list(drv.read_pkt(0, 1))}, want [17] (host count preserved)'
    _check_no_drive(chip)


def test_p5_same_thing_twice(chip=None):
    """Edge: the identical run on two fresh Chips gives identical results.
    The Chip passed by the runner is not reused; each repetition loads
    its own fresh Chip."""
    data = [0x65, 0x14, 0x72]
    for _run in (1, 2):
        fresh = Chip(mhz=60)
        drv = _run_frames(fresh, len(data), _frames(data), half=HALF)
        _check_results(drv, len(data), data, status=0, error_frame=0, got=len(data))
        _check_irq(fresh, drv)
        _check_no_drive(fresh)


# ---------------------------------------------------------------- runner

_TESTS = [
    ('promise 1 assemble only', test_p1_assemble_only),
    ('promise 1 single frame', test_p1_single_frame),
    ('promise 1 irq on completion', test_p1_irq_on_completion),
    ('promise 2 multibyte scan codes 12.5kHz', test_p2_multibyte_scan_codes_12k5),
    ('promise 2 rate 60kHz', test_p2_rate_60khz),
    ('promise 2 clock stretch', test_p2_clock_stretch),
    ('promise 2 random COUNT=16', test_p2_random_16),
    ('promise 2 single-byte edges', test_p2_single_bytes_edges),
    ('promise 3 parity error', test_p3_parity_error),
    ('promise 3 parity error first', test_p3_parity_error_first),
    ('promise 3 bad start', test_p3_bad_start),
    ('promise 3 bad start first', test_p3_bad_start_first),
    ('promise 3 bad stop', test_p3_bad_stop),
    ('promise 3 bad stop first', test_p3_bad_stop_first),
    ('promise 4 timeout no edge', test_p4_timeout_no_edge),
    ('promise 4 timeout mid-frame', test_p4_timeout_mid_frame),
    ('promise 4 timeout after good frame', test_p4_timeout_after_good_frame),
    ('promise 5 no drive', test_p5_no_drive),
    ('promise 5 no stray writes full scan', test_p5_no_stray_writes_full_scan),
    ('promise 5 pin map', test_p5_pin_map),
    ('promise 5 COUNT=0', test_p5_count_zero),
    ('promise 5 COUNT=17 does not hang', test_p5_count_17_does_not_hang),
    ('promise 5 same thing twice', test_p5_same_thing_twice),
]


if __name__ == '__main__':
    for _name, _fn in _TESTS:
        try:
            _fn(Chip(mhz=60))
            print(f'PASS {_name}')
        except Exception as _exc:
            print(f'FAIL {_name}: {_exc!r}')
