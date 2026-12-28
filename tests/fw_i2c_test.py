"""Probe the I2C contract on the board.

Timing is checked against the contract's own model only: QUARTER_CYCLES (PKT[0]),
exact +Q framing steps (Promise 3) and exact bit timing (Promise 4). The board's
`i2c_memory(hz=...)` option is deliberately NOT used: it makes the target check
"the times that the standard asks for" (e.g. fast-mode t_LOW >= 1300 ns), which
the fw_i2c contract never asks for -- under the contract's own timing the SCL low
phase is 2Q = 76 cycles = 1266.7 ns at Q=38.
"""
from pathlib import Path
from assembler import assemble, disassemble
from chip_board import Chip
from loader import ChronosDriver, GLOBAL_LANE_RUN, run_spi_on_step


def _driver(chip):
    def step_fn(ui_in, uio_in):
        chip.set(ui_in=ui_in)
        chip.step(1)
        return (chip.uo_out if (ui_in & 2) else 0, chip.uio_out, chip.uio_oe)
    return ChronosDriver(lambda tx: run_spi_on_step(step_fn, tx, half_period=4))


def _word(v):
    return v[0] if isinstance(v, (list, tuple, bytes, bytearray)) else v


def _run(chip, q, addr, wr_len, rd_len, wr_data):
    """Load fw/i2c.s into Lane 0 and run one transaction. Returns (drv, mem)."""
    words = assemble(Path('fw/i2c.s').read_text())
    mem = chip.i2c_memory(scl='uio[1]', sda='uio[0]', address=0x50, size=256)
    drv = _driver(chip)
    drv.write_pkt(0, [q, addr, wr_len, rd_len, 0xBEEF, 0])  # PKT[5]: guard word
    drv.write_pkt(16, wr_data)
    drv.write_pkt(32, [0] * (rd_len + 1))                   # PKT[32+rd_len]: guard word
    drv.load_lane(0, words, start_pc=0)
    drv.start_lanes(1)
    for i in range(100):
        if not (drv.read_global(GLOBAL_LANE_RUN) & 1):
            break
        chip.step(2000)
    return drv, mem


def _check_run(chip, drv, q, expect_status, expect_rs):
    """Check one finished run against Promises 2, 3 and 4 (contract timing only)."""
    halted = not (drv.read_global(GLOBAL_LANE_RUN) & 1)
    status = _word(drv.read_pkt(4, 1))
    print('halt', halted, 'cycle', chip.cycle, 'status', status)
    assert halted, 'lane did not HALT (Promise 3)'
    assert status == expect_status, f'PKT[4]={status}, contract wants {expect_status}'

    oe0 = chip.edges('uio_oe[0]')   # SDA: 1 = driven low, 0 = released (Z)
    oe1 = chip.edges('uio_oe[1]')   # SCL: 1 = driven low, 0 = released (Z)
    out0 = chip.edges('uio_out[0]')
    out1 = chip.edges('uio_out[1]')
    print('oe0', oe0)
    print('oe1', oe1)
    print('out0', out0)
    print('out1', out1)

    # Promise 2: strictly open-drain -- never uio_oe=1 and uio_out=1 together.
    for oe_edges, out_edges, pin in ((oe0, out0, 'SDA uio[0]'), (oe1, out1, 'SCL uio[1]')):
        events = sorted([(t, 0, v) for t, v in oe_edges] + [(t, 1, v) for t, v in out_edges])
        oe = out = 0
        for t, what, v in events:
            if what == 0:
                oe = v
            else:
                out = v
            assert not (oe and out), f'Promise 2 open-drain violated on {pin} at {t} ns'

    # Promise 4 ("exact bit timing") + PKT[0] ("152 cycles/bit"): check the
    # controller's SCL schedule on unstretched bits.  Promise 3 explicitly lets
    # a target stretch delay the raw SCL release and re-anchor the high phase,
    # so a stretched raw-line period must not be required to remain exactly 4*Q.
    mhz = chip.mhz

    # Measure intervals, not absolute timestamps: the board stamps each
    # cycle at 16.666 ns, not exactly 1000/60 ns, so converting absolute
    # times with the ideal period accumulates ~0.00004 cycle per cycle
    # and round() slips by one over a ~60k-cycle run (a true 600-cycle
    # period reads as 599).  For an interval of at most 4*Q <= 600
    # cycles the residual is <= 0.024 cycle, so rounding the interval
    # still distinguishes 599 from 600 exactly, as the contract (in
    # cycles) requires.
    def dcyc(t2, t1):
        return round((t2 - t1) * mhz / 1000.0)

    def _at(edges, t0, offset, value):
        return any(v == value and dcyc(t, t0) == offset for t, v in edges)

    lows = sorted(t for t, v in oe1 if v == 1)
    assert len(lows) >= 2, 'no SCL clock edges seen'
    line_edges = chip.edges('uio_in[1]')

    # A resolved SCL rise later than the corresponding controller release is a
    # target stretch.  Exempt only the bit interval containing that stretch;
    # all other intervals still have the exact 4*Q timing check.
    rises = sorted(t for t, v in line_edges if v == 1)
    stretched_releases = set()
    for r in sorted(t for t, v in oe1 if v == 0):
        later = [u for u in rises if u >= r]
        if later and dcyc(later[0], r) != 0:
            stretched_releases.add(r)
    checked = 0
    for a, b in zip(lows, lows[1:]):
        if any(a < r < b for r in stretched_releases):
            continue
        period = dcyc(b, a)
        assert period == 4 * q, f'SCL bit period {period} cycles, contract wants 4*Q={4 * q}'
        checked += 1
    assert checked >= 2, 'no unstretched SCL intervals available for timing check'

    # Promise 3 framing, every step exactly +Q:
    #   START:  bus idle (SDA=Z, SCL=Z) -> `SDA=0, +Q, SCL=0`
    assert _at(oe0, lows[0], -q, 1), 'START: SDA=0 is not +Q before the first SCL=0'
    #   STOP:   `SDA=0, +Q, SCL=Z, +Q, SDA=Z`
    stop = any(v == 1 and _at(oe1, t, q, 0) and _at(oe0, t, 2 * q, 0) for t, v in oe0)
    assert stop, 'no STOP with the exact +Q steps of Promise 3'
    if expect_rs:
        #   Repeated-START: `SDA=Z, +Q, SCL=Z, +Q, SDA=0, +Q, SCL=0`
        rs = any(
            v == 0 and _at(oe1, t, q, 0)
            and _at(oe0, t, 2 * q, 1) and _at(oe1, t, 3 * q, 1)
            for t, v in oe0
        )
        assert rs, 'no Repeated-START with the exact +Q steps of Promise 3'


def test_assemble():
    """Promise 1: assembles cleanly, <= 256 instructions. Promise 2: uses the
    open-drain (PINOD) and hardware-deadline (SYNCDL/ADDDL/WAITDL) instructions."""
    src = Path('fw/i2c.s').read_text()
    words = assemble(src)
    assert len(words) <= 256, f'{len(words)} instructions > 256 (Promise 1)'
    low = src.lower()
    assert 'pinod' in low, 'Promise 2: firmware does not use PINOD open-drain signaling'
    assert any(m in low for m in ('syncdl', 'adddl', 'waitdl')), \
        'Promise 2: firmware does not use hardware deadline scheduling'
    print('PASS assemble:', len(words), 'words (<= 256)')


def test_probe():
    """Promise 4, 400 kHz (Q=38): multi-byte write + repeated-START read,
    exact bit timing, PKT[4]==0."""
    chip = Chip()
    drv, mem = _run(chip, q=38, addr=0x50, wr_len=4, rd_len=3, wr_data=[0, 0xA5, 0x3C, 0x7E])
    print('rx', drv.read_pkt(32, 4))
    print('items', mem.items)
    _check_run(chip, drv, q=38, expect_status=0, expect_rs=True)
    print('PASS 400 kHz: SCL period 4Q=152 cycles, START/RS/STOP +Q steps, PKT[4]==0')


def test_100khz():
    """Promise 4, 100 kHz (Q=150): write + read, exact 100 kHz period
    (600 cycles/bit at 60 MHz)."""
    chip = Chip()
    drv, mem = _run(chip, q=150, addr=0x50, wr_len=2, rd_len=2, wr_data=[0x5A, 0xC3])
    _check_run(chip, drv, q=150, expect_status=0, expect_rs=True)
    print('PASS 100 kHz: SCL period 4Q=600 cycles = 100 kHz at 60 MHz')


def test_nack():
    """Promise 3/4: addressing a non-existent target yields STOP, PKT[4]==1, HALT."""
    chip = Chip()
    drv, mem = _run(chip, q=38, addr=0x51, wr_len=1, rd_len=0, wr_data=[0x00])
    _check_run(chip, drv, q=38, expect_status=1, expect_rs=False)
    print('PASS NACK: STOP issued, PKT[4]==1, HALT')


if __name__ == '__main__':
    test_assemble()
    test_probe()
    test_100khz()
    test_nack()
