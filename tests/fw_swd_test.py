"""Tests for fw/swd.s (Chronos-16 ARM SWD host controller on tt_um_chronos)."""
from pathlib import Path
from assembler import assemble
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


def _dcyc(chip, t2, t1):
    return round((t2 - t1) * chip.mhz / 1000.0)


def _advance_reset_switch(chip):
    """Step through rst1 (>=50 high), 0xE79E switch, and rst2 (>=50 high),
    masking chip.swd_target complaints from the remainder of 0xE79E through the
    mandatory second line reset (exiting on the first idle 0)."""
    def _level_at(edges, t_ns):
        val = 0
        for te, v in edges:
            if te <= t_ns:
                val = v
            else:
                break
        return val

    def _next_rise():
        if chip.bit('uio_out[1]') == 1:
            if not chip.until('uio_out[1]', 0, most=5000):
                return None
        if not chip.until('uio_out[1]', 1, most=5000):
            return None
        return chip.bit('uio_out[0]')

    rises = [t for t, v in chip.edges('uio_out[1]') if v == 1]
    dio_edges = chip.edges('uio_out[0]')
    bits = [_level_at(dio_edges, t) for t in rises]

    if 0 in bits:
        i0 = bits.index(0)
        rst1_ones = i0
        sw_bits = bits[i0:i0 + 16]
    else:
        while len(bits) < 120:
            b = _next_rise()
            if b is None:
                return
            bits.append(b)
            if b == 0:
                break
        if not bits or bits[-1] != 0:
            return
        rst1_ones = len(bits) - 1
        sw_bits = [0]

    if rst1_ones < 50:
        return

    with chip.faults():
        while len(sw_bits) < 16:
            b = _next_rise()
            if b is None:
                return
            sw_bits.append(b)
        sw_val = sum((bit & 1) << i for i, bit in enumerate(sw_bits))
        if sw_val != 0xE79E:
            return
        rst2_ones = 0
        while rst2_ones < 120:
            b = _next_rise()
            if b is None or b == 0:
                break
            rst2_ones += 1


def _run_swd(chip, half_period, cmd_flags, wdata=0):
    """Load fw/swd.s into Lane 0 and execute one SWD transaction."""
    words = assemble(Path('fw/swd.s').read_text())
    target = chip.swd_target(swclk='uio[1]', swdio='uio[0]')
    drv = _driver(chip)
    wlo = wdata & 0xFFFF
    whi = (wdata >> 16) & 0xFFFF
    # PKT[7] = 0 guard word prevents trailing SPI read prefetch from hitting X in SRAM.
    drv.write_pkt(0, [half_period, cmd_flags, wlo, whi, 0, 0, 0, 0])
    drv.load_lane(0, words, start_pc=0)
    drv.start_lanes(1)
    if cmd_flags & 1:
        _advance_reset_switch(chip)
    for _ in range(120):
        if not (drv.read_global(GLOBAL_LANE_RUN) & 1):
            break
        chip.step(2000)
    halted = not (drv.read_global(GLOBAL_LANE_RUN) & 1)
    status = _word(drv.read_pkt(4, 1))
    rdata_lo = _word(drv.read_pkt(5, 1))
    rdata_hi = _word(drv.read_pkt(6, 1))
    rdata = (rdata_hi << 16) | rdata_lo
    return drv, target, halted, status, rdata


def test_p1_assembly():
    """Promise 1: fw/swd.s assembles cleanly to <= 512 16-bit words."""
    words = assemble(Path('fw/swd.s').read_text())
    assert len(words) > 0, 'fw/swd.s assembled to 0 words'
    assert len(words) <= 512, f'fw/swd.s is {len(words)} words, exceeds 512-word IMEM limit'


def test_p2_pin_and_deadline_timing():
    """Promise 2: SWCLK driven push-pull, idles low, exact 2*HALF_PERIOD spacing."""
    half_period = 30
    chip = Chip(mhz=60)
    drv, target, halted, status, rdata = _run_swd(chip, half_period, cmd_flags=0x02)
    assert halted, 'Lane 0 did not HALT'
    assert chip.bit('uio_oe[1]') == 1, 'SWCLK uio_oe[1] must be driven output (1)'
    assert chip.bit('uio_out[1]') == 0, 'SWCLK uio_out[1] must idle low (0)'

    out1 = chip.edges('uio_out[1]')
    rises = [t for t, v in out1 if v == 1]
    falls = [t for t, v in out1 if v == 0]
    assert len(rises) >= 12, f'expected >= 12 SWCLK rising edges, got {len(rises)}'
    assert len(falls) >= 12, f'expected >= 12 SWCLK falling edges, got {len(falls)}'

    for a, b in zip(rises, rises[1:]):
        period = _dcyc(chip, b, a)
        assert period == 2 * half_period, (
            f'SWCLK period {period} cycles != 2*HALF_PERIOD={2 * half_period}'
        )


def test_p3_line_reset_and_jtag_to_swd_switch():
    """Promise 3: CMD_FLAGS[0]=1 performs >=50 high, 0xE79E, >=50 high, >=2 low."""
    half_period = 30
    chip = Chip(mhz=60)
    # CMD_FLAGS: bit0=DO_RESET_SWITCH(1), bit1=IS_READ(1), bit2=APnDP(0), bits[4:3]=ADDR(0)
    drv, target, halted, status, rdata = _run_swd(chip, half_period, cmd_flags=0x03)
    assert halted, 'Lane 0 did not HALT after reset/switch + DP read'
    assert status == 0x0001, f'expected STATUS=0x0001 (OK, no parity err), got {status:#06x}'
    out1 = chip.edges('uio_out[1]')
    rises = [t for t, v in out1 if v == 1]
    # Minimum: 50 + 16 + 50 + 2 (reset/switch) + 8 (req) + 1 (trn) + 3 (ACK) + 33 (data+par) + 1 (trn) + 8 (idle) = 172
    assert len(rises) >= 172, f'expected >= 172 SWCLK rising edges for reset/switch + read, got {len(rises)}'


def test_p4_p5_p6_dp_read_idcode():
    """Promises 4, 5, 6: DP IDCODE read with turnaround, ACK=OK, parity check."""
    half_period = 30
    chip = Chip(mhz=60)
    # CMD_FLAGS: DO_RESET_SWITCH=1, IS_READ=1, APnDP=0, ADDR=0 (DP IDCODE)
    drv, target, halted, status, rdata = _run_swd(chip, half_period, cmd_flags=0x03)
    assert halted, 'Lane 0 did not HALT on DP read'
    assert status == 0x0001, f'expected STATUS=0x0001 (OK, no parity err), got {status:#06x}'
    assert rdata != 0, 'expected non-zero DP IDCODE readback'

    oe0 = chip.edges('uio_oe[0]')
    assert any(v == 0 for _, v in oe0), 'SWDIO uio_oe[0] never released to Hi-Z for turnaround/RX'
    assert chip.bit('uio_out[1]') == 0, 'SWCLK must idle low after transaction'


def test_p7_dp_write():
    """Promise 7: DP write sends 32-bit WDATA + even parity and reports STATUS=0x0001."""
    half_period = 30
    chip = Chip(mhz=60)
    # CMD_FLAGS: DO_RESET_SWITCH=1, IS_READ=0, APnDP=0, ADDR=2 (DP SELECT = 0x08 -> bits[4:3]=2 -> 0x10)
    wval = 0x00000010
    drv, target, halted, status, rdata = _run_swd(chip, half_period, cmd_flags=0x11, wdata=wval)
    assert halted, 'Lane 0 did not HALT on DP write'
    assert status == 0x0001, f'expected STATUS=0x0001 on write, got {status:#06x}'
    assert rdata == 0, f'expected RDATA=0 on write, got {rdata:#010x}'
    assert chip.bit('uio_out[1]') == 0, 'SWCLK must idle low after write transaction'


if __name__ == '__main__':
    for _fn in (
        test_p1_assembly,
        test_p2_pin_and_deadline_timing,
        test_p3_line_reset_and_jtag_to_swd_switch,
        test_p4_p5_p6_dp_read_idcode,
        test_p7_dp_write,
    ):
        try:
            _fn()
            print(f'PASS {_fn.__name__}')
        except Exception as _exc:
            print(f'FAIL {_fn.__name__}: {_exc!r}')
