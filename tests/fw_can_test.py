"""Tests for fw/can.s (CAN 2.0A 1 Mbps controller on tt_um_chronos Lane 0)."""
from pathlib import Path
from assembler import assemble
from chip_board import Chip
from loader import ChronosDriver, GLOBAL_LANE_RUN, run_spi_on_step


def _driver(chip):
    def step_fn(ui_in, uio_in):
        chip.set(ui_in=ui_in, uio_in=uio_in)
        chip.step(1)
        return (chip.uo_out if (ui_in & 2) else 0, chip.uio_out, chip.uio_oe)
    return ChronosDriver(lambda tx: run_spi_on_step(step_fn, tx, half_period=4, uio_in=1))


def _word(v):
    return v[0] if isinstance(v, (list, tuple, bytes, bytearray)) else v


def _words(v):
    if isinstance(v, (list, tuple)):
        return list(v)
    return [v]


def _check_open_drain(chip):
    """Promise 2: never drive push-pull high on uio[0] (uio_oe==1 && uio_out==1)."""
    oe0 = chip.edges('uio_oe[0]')
    out0 = chip.edges('uio_out[0]')
    events = sorted([(t, 0, v) for t, v in oe0] + [(t, 1, v) for t, v in out0])
    oe = out = 0
    for t, what, v in events:
        if what == 0:
            oe = v
        else:
            out = v
        assert not (oe and out), f'Promise 2 open-drain violated on uio[0] at {t} ns'


def _wait_halt(chip, drv, max_chunks=200, chunk=2000):
    for _ in range(max_chunks):
        if not (drv.read_global(GLOBAL_LANE_RUN) & 1):
            return True
        chip.step(chunk)
    return False


def _load_and_start(chip, drv, pkt_inputs):
    words = assemble(Path('fw/can.s').read_text())
    assert len(words) <= 512, f'fw/can.s assembled to {len(words)} words (>512)'
    drv.write_pkt(0, pkt_inputs)
    drv.write_pkt(16, [0] * 12)  # PKT[16..26] cleared + PKT[27] guard word
    drv.load_lane(0, words, start_pc=0)
    drv.start_lanes(1)


def _check_bit_timing(chip, expected_cycles=60):
    """Promise 2: check that TX bit edges are multiples of 60 cycles (1 Mbps at 60 MHz)."""
    oe0 = chip.edges('uio_oe[0]')
    assert len(oe0) >= 2, 'no CAN TX edges seen on uio_oe[0]'
    # Anchor on the first rising (dominant) edge: the SOF. Earlier edges
    # are reset/spurious and are not part of the frame.
    first_rise = next((i for i, (_t, v) in enumerate(oe0) if v == 1), None)
    assert first_rise is not None, 'no dominant SOF edge seen on uio_oe[0]'
    oe0 = oe0[first_rise:]
    mhz = chip.mhz
    t0 = oe0[0][0]
    for t, _ in oe0[1:]:
        dcyc = round((t - t0) * mhz / 1000.0)
        rem = dcyc % expected_cycles
        assert rem == 0, f'TX edge at +{dcyc} cycles is not a multiple of {expected_cycles}'
        t0 = t


def test_p1_assemble(chip):
    """Promise 1: fw/can.s assembles cleanly to <= 512 words."""
    words = assemble(Path('fw/can.s').read_text())
    assert 0 < len(words) <= 512, f'expected 1..512 words, got {len(words)}'


def test_p2_p3_tx_nack_and_timing(chip):
    """Promises 2 & 3: TX standard frame with no ACK -> STATUS=1, valid CRC/stuffing/timing."""
    drv = _driver(chip)
    tx_id = 0x123
    tx_data = [0xDE, 0xAD, 0xBE, 0xEF]
    pkt = [0, tx_id, len(tx_data)] + tx_data + [0] * (8 - len(tx_data))
    _load_and_start(chip, drv, pkt)
    chip.set(uio_in=1)  # recessive pull-up: no peer ACKs this frame
    assert _wait_halt(chip, drv), 'lane did not HALT after TX'
    status = _word(drv.read_pkt(16, 1))
    assert status == 1, f'expected STATUS=1 (NACK), got {status}'
    _check_open_drain(chip)
    _check_bit_timing(chip, expected_cycles=60)


def _p3_crc15(bits):
    """CRC-15 as stepped by the hardware engine (spec 6.5): MSB-first,
    CRC_WIDTH=14, poly 0x4599, init 0."""
    state = 0
    for b in bits:
        fb = ((state >> 14) & 1) ^ b
        state = ((state << 1) & 0x7FFF) ^ (0x4599 if fb else 0)
    return state


def _p3_wire_count(bits, stuff_counts):
    """Wire-bit count after 5-bit same-bit stuffing. `stuff_counts` selects
    whether an inserted stuff bit itself counts toward the next run."""
    run = 0
    last = None
    count = len(bits)
    for b in bits:
        if last is None or b != last:
            run = 1
            last = b
        else:
            run += 1
        if run >= 5:
            count += 1
            if stuff_counts:
                last = 1 - b
                run = 1
            else:
                run = 0
    return count


def _p3_choose_frame():
    """Pick a frame whose ACK position is the same under either reading of
    'including stuff bits', and that exercises at least one stuff bit.
    Returns (tx_id, tx_data, ack_bit_index) with ack_bit_index counting
    wire bits before the ACK_SLOT (CRC_DELIM included)."""
    tx_id = 0x5A5
    candidates = [
        [0x00, 0x00, 0x00, 0x00],
        [0xFF, 0xFF, 0xFF, 0xFF],
        [0xDE, 0xAD, 0xBE, 0xEF],
        [0x00, 0x00, 0xFF, 0xFF],
        [0xFF, 0xFF, 0x00, 0x00],
        [0x01, 0xFE, 0x03, 0xFC],
        [0x55, 0xAA, 0x55, 0xAA],
        [0x00, 0xFF, 0xFF, 0x00],
        [0x00],
        [0xFF],
        [0x55],
        [],
    ]
    for tx_data in candidates:
        bits = [0]  # SOF
        bits += [(tx_id >> i) & 1 for i in range(10, -1, -1)]  # ID[10:0]
        bits += [0, 0, 0]  # RTR, IDE, r0
        bits += [(len(tx_data) >> i) & 1 for i in range(3, -1, -1)]  # DLC
        for byte in tx_data:
            bits += [(byte >> i) & 1 for i in range(7, -1, -1)]
        crc = _p3_crc15(bits)
        bits += [(crc >> i) & 1 for i in range(14, -1, -1)]  # CRC[14:0]
        counted = _p3_wire_count(bits, True)
        uncounted = _p3_wire_count(bits, False)
        if counted == uncounted and counted > len(bits):
            return tx_id, tx_data, counted + 1  # +1 for CRC_DELIM
    raise AssertionError('no candidate frame with a unique ACK position')


def _p3_run(chip):
    """Promise 3 ACK, driven by hand on uio_in: the bus is held recessive
    through SOF..CRC_DELIM (in particular through the ID/RTR arbitration
    window, Promise 4), and is pulled dominant only inside the ACK_SLOT,
    so a correct firmware must write STATUS=0 -- not 2. A shared-line
    can_node that drives dominant from SOF would force STATUS=2 instead."""
    drv = _driver(chip)
    tx_id, tx_data, ack_bit_index = _p3_choose_frame()
    pkt = [0, tx_id, len(tx_data)] + tx_data + [0] * (8 - len(tx_data))
    _load_and_start(chip, drv, pkt)
    chip.set(uio_in=1)  # recessive pull-up; no peer drive before ACK_SLOT
    # Anchor on the SOF edge: first dominant (oe) edge after start.
    t0 = None
    for _ in range(4000):
        chip.step(1)
        if chip.uio_oe & 1:
            t0 = next((t for t, v in chip.edges('uio_oe[0]') if v == 1), None)
            break
    assert t0 is not None, 'no dominant SOF edge seen on uio_oe[0]'
    # chip.ns is not simulation time; time the ACK window from the
    # SOF cycle with chip.cycle arithmetic (60 cycles per bit).
    chip.step(ack_bit_index * 60 - 15)  # cycle 15 of the ACK slot
    chip.set(uio_in=0)  # dominant, well before the 75% sample point
    chip.step(60)  # one full bit time dominant
    chip.set(uio_in=1)  # release recessive for ACK_DELIM / EOF
    assert _wait_halt(chip, drv), 'lane did not HALT after TX'
    return drv, _word(drv.read_pkt(16, 1))


def test_p3_tx_ack_with_node(chip):
    """Promise 3: TX standard frame ACKed only in the ACK_SLOT -> STATUS=0."""
    drv, status = _p3_run(chip)
    assert status == 0, f'expected STATUS=0 (ACK), got {status}'
    _check_open_drain(chip)


def test_p4_tx_arb_loss(chip):
    """Promise 4: dominant 0 during recessive ID bit aborts TX with STATUS=2."""
    drv = _driver(chip)
    # ID = 0x7FF (all recessive 1s) so forcing dominant 0 on bus loses arbitration.
    tx_id = 0x7FF
    pkt = [0, tx_id, 0] + [0] * 8
    _load_and_start(chip, drv, pkt)
    # Wait for SOF falling edge, then pull bus dominant during ID[10] (second bit).
    chip.step(100)
    chip.set(uio_in=0)
    chip.step(120)
    chip.set(uio_in=1)
    assert _wait_halt(chip, drv), 'lane did not HALT after arbitration loss'
    status = _word(drv.read_pkt(16, 1))
    assert status == 2, f'expected STATUS=2 (arb loss), got {status}'
    assert not (chip.uio_oe & 1), 'uio_oe[0] must be released (recessive) after arb loss'
    _check_open_drain(chip)


def test_p5_rx_ok(chip):
    """Promise 5: valid CAN 2.0A RX frame -> STATUS=0 and mailbox matches.

    Drives the frame manually via chip.set(uio_in=...) at 60 cycles/bit
    instead of chip.can_node/node.send(): the contract only promises
    firmware behaviour -- waiting for the SOF falling edge (P0 == 0 via
    WAIT_EV), anchoring DL to the SOF edge, and sampling at +45 cycles
    with 60-cycle spacing -- and node.send() crashes in chip_board
    Part.tell before driving any frame.
    """
    drv = _driver(chip)

    def _stuff(bits, stuff_counts):
        wire, run, last = [], 0, None
        for b in bits:
            wire.append(b)
            if last is None or b != last:
                run, last = 1, b
            else:
                run += 1
            if run >= 5:
                wire.append(1 - b)
                if stuff_counts:
                    run, last = 1, 1 - b
                else:
                    run, last = 0, None
        return wire

    def _logical_bits(rx_id, rx_data):
        bits = [0]  # SOF
        bits += [(rx_id >> i) & 1 for i in range(10, -1, -1)]
        bits += [0, 0, 0]  # RTR, IDE, r0
        bits += [(len(rx_data) >> i) & 1 for i in range(3, -1, -1)]
        for byte in rx_data:
            bits += [(byte >> i) & 1 for i in range(7, -1, -1)]
        bits += [( _p3_crc15(bits) >> i) & 1 for i in range(14, -1, -1)]
        return bits

    # Prefer a frame whose stuffed wire sequence is identical whether or
    # not an inserted stuff bit counts toward the next run, and that
    # exercises at least one stuff bit; fall back to the standard
    # (stuff bit resets the run) encoding of the original frame.
    rx_id, rx_data = 0x246, [0x11, 0x22, 0x33, 0x44]
    wire_bits = None
    for cand_id, cand_data in [
        (0x246, [0x11, 0x22, 0x33, 0x44]),
        (0x5A5, [0x00, 0x00, 0x00, 0x00]),
        (0x5A5, [0xFF, 0xFF, 0xFF, 0xFF]),
        (0x5A5, [0xDE, 0xAD, 0xBE, 0xEF]),
        (0x123, [0xDE, 0xAD, 0xBE, 0xEF]),
        (0x123, [0x55, 0xAA, 0x55, 0xAA]),
        (0x7FF, [0x00]),
        (0x000, [0xFF]),
        (0x55A, [0x01, 0xFE, 0x03, 0xFC]),
    ]:
        cand = _logical_bits(cand_id, cand_data)
        counted, uncounted = _stuff(cand, True), _stuff(cand, False)
        if counted == uncounted and len(counted) > len(cand):
            rx_id, rx_data, wire_bits = cand_id, cand_data, counted
            break
    if wire_bits is None:
        wire_bits = _stuff(_logical_bits(rx_id, rx_data), False)

    pkt = [1] + [0] * 10
    _load_and_start(chip, drv, pkt)
    chip.set(uio_in=1)  # recessive idle (pull-up) while FW waits for SOF
    chip.step(500)
    # SOF..CRC[14:0], stuffed, MSB-first, one 60-cycle bit per uio_in level.
    for bit in wire_bits:
        chip.set(uio_in=bit)
        chip.step(60)
    # Unstuffed tail: CRC_DELIM, ACK_SLOT, ACK_DELIM, EOF (7 recessive).
    chip.set(uio_in=1)  # CRC_DELIM
    chip.step(60)
    chip.set(uio_in=1)  # ACK_SLOT: FW must drive dominant itself
    chip.step(30)
    ack_driven = bool(chip.uio_oe & 1)
    chip.step(30)
    assert ack_driven, 'Promise 5: FW did not drive dominant (uio_oe[0]=1) during ACK_SLOT'
    chip.set(uio_in=1)  # ACK_DELIM
    chip.step(60)
    for _ in range(7):  # EOF
        chip.set(uio_in=1)
        chip.step(60)
    assert _wait_halt(chip, drv), 'lane did not HALT after RX'
    status = _word(drv.read_pkt(16, 1))
    got_id = _word(drv.read_pkt(17, 1))
    got_dlc = _word(drv.read_pkt(18, 1))
    got_data = _words(drv.read_pkt(19, len(rx_data)))
    assert status == 0, f'expected STATUS=0 (RX OK), got {status}'
    assert got_id == rx_id, f'expected RX_ID={rx_id:#x}, got {got_id:#x}'
    assert got_dlc == len(rx_data), f'expected RX_DLC={len(rx_data)}, got {got_dlc}'
    assert got_data == rx_data, f'expected RX_DATA={rx_data}, got {got_data}'
    _check_open_drain(chip)


if __name__ == '__main__':
    for _fn, _needs_chip in (
        (test_p1_assemble, False),
        (test_p2_p3_tx_nack_and_timing, True),
        (test_p3_tx_ack_with_node, True),
        (test_p4_tx_arb_loss, True),
        (test_p5_rx_ok, True),
    ):
        try:
            _fn(Chip(mhz=60) if _needs_chip else None)
            print(f'PASS {_fn.__name__}')
        except Exception as _exc:
            print(f'FAIL {_fn.__name__}: {_exc!r}')
