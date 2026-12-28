"""Tests for fw_ws2812 (Chronos-16 WS2812B 800 kHz PWM-3slot driver on Lane 0)."""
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


def _run_ws2812(chip, grb_bytes, max_chunks=40):
    assert len(grb_bytes) % 3 == 0
    n_pixels = len(grb_bytes) // 3
    words = assemble(Path('fw/ws2812.s').read_text())
    drv = _driver(chip)
    # Write PKT[0..3*N_PIXELS] plus trailing guard word PKT[3*N_PIXELS+1] = 0
    pkt_data = [n_pixels] + list(grb_bytes) + [0]
    drv.write_pkt(0, pkt_data)
    # Guard word PKT[501] = 0 and clear PKT[500]
    drv.write_pkt(500, [0xFFFF, 0])
    drv.load_lane(0, words, start_pc=0)
    drv.start_lanes(1)
    start_cycle = chip.cycle
    for _ in range(max_chunks):
        if not (drv.read_global(GLOBAL_LANE_RUN) & 1):
            break
        chip.step(1000)
    halted = not (drv.read_global(GLOBAL_LANE_RUN) & 1)
    status = _word(drv.read_pkt(500, 1))
    return drv, halted, status, start_cycle


def _decode_and_check_waveform(chip, grb_bytes, start_cycle):
    """Verify exact gapless 800 kHz PWM-3slot WS2812B waveform on uio[0]."""
    out0 = chip.edges('uio_out[0]')
    rises = [t for t, v in out0 if v == 1]
    falls = [t for t, v in out0 if v == 0]
    expected_bits = []
    for b in grb_bytes:
        for i in range(7, -1, -1):
            expected_bits.append((b >> i) & 1)

    assert len(rises) == len(expected_bits), (
        f'Expected {len(expected_bits)} pulses on uio_out[0], got {len(rises)}'
    )
    assert len(falls) >= len(expected_bits), (
        f'Expected {len(expected_bits)} falling edges on uio_out[0], got {len(falls)}'
    )

    # Filter falls that follow the first rise
    first_rise = rises[0]
    bit_falls = [t for t in falls if t > first_rise]
    assert len(bit_falls) == len(expected_bits), (
        f'Expected {len(expected_bits)} falling edges after first rise, got {len(bit_falls)}'
    )

    for idx, bit in enumerate(expected_bits):
        t_rise = rises[idx]
        t_fall = bit_falls[idx]
        high_cyc = _dcyc(chip, t_fall, t_rise)
        if bit == 0:
            allowed_high = (25, 26) if idx == 0 else (25,)
            assert high_cyc in allowed_high, (
                f'bit[{idx}]=0 high={high_cyc} cycles, expected {allowed_high}'
            )
        else:
            allowed_high = (50, 51) if idx == 0 else (50,)
            assert high_cyc in allowed_high, (
                f'bit[{idx}]=1 high={high_cyc} cycles, expected {allowed_high}'
            )

        if idx + 1 < len(expected_bits):
            t_next_rise = rises[idx + 1]
            low_cyc = _dcyc(chip, t_next_rise, t_fall)
            period_cyc = _dcyc(chip, t_next_rise, t_rise)
            exp_low = 50 if bit == 0 else 25
            allowed_period = (75, 76) if idx == 0 else (75,)
            assert low_cyc == exp_low, (
                f'bit[{idx}]={bit} low={low_cyc} cycles, expected {exp_low} (gapless)'
            )
            assert period_cyc in allowed_period, (
                f'bit[{idx}]={bit} period={period_cyc} cycles, expected {allowed_period}'
            )

    # Check reset latch: line stays low >= 3000 cycles after last falling edge
    end_ns = chip.cycle * 1000.0 / chip.mhz
    last_fall = bit_falls[-1]
    latch_cyc = _dcyc(chip, end_ns, last_fall)
    assert latch_cyc >= 3000, (
        f'Reset latch held low for only {latch_cyc} cycles after last bit, need >= 3000'
    )


def _check_csrs(drv):
    assert _word(drv.read_csr(0, 0)) == 0x3210, 'CSR 0 (PIN_MAP) must be 0x3210'
    assert _word(drv.read_csr(0, 3)) == 0x0190, 'CSR 3 (DPLL_CFG) must be 0x0190'
    assert _word(drv.read_csr(0, 4)) == 0x0005, 'CSR 4 (PHY_CFG) must be 0x0005'
    assert _word(drv.read_csr(0, 5)) == 0x0070, 'CSR 5 (STUFF_CFG) must be 0x0070'
    csr6 = _word(drv.read_csr(0, 6))
    assert (csr6 & 1) == 0, f'TX_EN should be disabled after HALT, got CSR6=0x{csr6:04x}'


def test_p1_assemble():
    words = assemble(Path('fw/ws2812.s').read_text())
    assert 1 <= len(words) <= 512, f'Assembled length {len(words)} out of range 1..512'


def test_p2_p3_p4_single_pixel():
    chip = Chip(mhz=60)
    grb = [0xAA, 0x55, 0xFF]
    drv, halted, status, start_cycle = _run_ws2812(chip, grb)
    assert halted, 'Lane 0 did not HALT for N_PIXELS=1'
    assert status == 1, f'PKT[500]={status}, expected 1'
    _check_csrs(drv)
    _decode_and_check_waveform(chip, grb, start_cycle)


def test_p3_p4_multi_pixel_gapless():
    chip = Chip(mhz=60)
    grb = [
        0x00, 0xFF, 0x00,  # Pixel 0: Red
        0xFF, 0x00, 0x00,  # Pixel 1: Green
        0x00, 0x00, 0xFF,  # Pixel 2: Blue
        0x12, 0x34, 0x56,  # Pixel 3: Mixed
    ]
    drv, halted, status, start_cycle = _run_ws2812(chip, grb, max_chunks=60)
    assert halted, 'Lane 0 did not HALT for N_PIXELS=4'
    assert status == 4, f'PKT[500]={status}, expected 4'
    _check_csrs(drv)
    _decode_and_check_waveform(chip, grb, start_cycle)


def test_p4_zero_pixels():
    chip = Chip(mhz=60)
    drv, halted, status, start_cycle = _run_ws2812(chip, [], max_chunks=20)
    assert halted, 'Lane 0 did not HALT for N_PIXELS=0'
    assert status == 0, f'PKT[500]={status}, expected 0'
    _check_csrs(drv)
    rises = [t for t, v in chip.edges('uio_out[0]') if v == 1]
    assert len(rises) == 0, f'Expected no pulses for N_PIXELS=0, got {len(rises)}'
    elapsed = chip.cycle - start_cycle
    assert elapsed >= 3000, f'N_PIXELS=0 finished in {elapsed} cycles, expected >= 3000 latch'


if __name__ == '__main__':
    for _fn in (
        test_p1_assemble,
        test_p2_p3_p4_single_pixel,
        test_p3_p4_multi_pixel_gapless,
        test_p4_zero_pixels,
    ):
        try:
            _fn()
            print(f'PASS {_fn.__name__}')
        except Exception as _exc:
            print(f'FAIL {_fn.__name__}: {_exc!r}')
