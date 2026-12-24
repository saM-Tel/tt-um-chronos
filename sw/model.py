"""Cycle-accurate behavioral model of tt_um_chronos from docs/spec.md alone."""

from __future__ import annotations

import random

CYCLES = 1500


def _mask(v: int, bits: int) -> int:
    return v & ((1 << bits) - 1)


def _bit_rev16(v: int) -> int:
    out = 0
    for i in range(16):
        if (v >> i) & 1:
            out |= 1 << (15 - i)
    return out


class _Fifo:
    """4-entry 16-bit FIFO."""

    def __init__(self) -> None:
        self.buf: list[int] = [0, 0, 0, 0]
        self.rd: int = 0
        self.wr: int = 0
        self.cnt: int = 0

    def reset(self) -> None:
        self.buf = [0, 0, 0, 0]
        self.rd = 0
        self.wr = 0
        self.cnt = 0

    @property
    def empty(self) -> bool:
        return self.cnt == 0

    @property
    def full(self) -> bool:
        return self.cnt == 4

    def peek(self) -> int:
        return self.buf[self.rd] if self.cnt > 0 else 0

    def push(self, val: int) -> bool:
        if self.cnt >= 4:
            return False
        self.buf[self.wr] = val & 0xFFFF
        self.wr = (self.wr + 1) & 3
        self.cnt += 1
        return True

    def pop(self) -> int:
        if self.cnt == 0:
            return 0
        val = self.buf[self.rd]
        self.rd = (self.rd + 1) & 3
        self.cnt -= 1
        return val


class _Lane:
    def __init__(self, idx: int) -> None:
        self.idx = idx
        self.imem: list[int] = [0] * 512
        self.tx_fifo = _Fifo()
        self.rx_fifo = _Fifo()
        self.reset_state()

    def reset_state(self) -> None:
        # Core architectural state
        self.pc = 0
        self.r = [0, 0, 0, 0]
        self.dl = 0
        self.stamp = 0
        self.flag_z = 0
        self.flag_c = 0
        self.flag_n = 0
        self.flag_late = 0
        self.sp = 0
        self.stack = [0, 0, 0, 0]
        self.trig_flag = 0
        self.halted_inst = 0

        # Pipeline state
        self.prefetch = False
        self.inst_reg = 0
        self.stalling = False
        self.first_stall_cycle = False
        self.pkt_wait_read = False

        # CSRs
        self.pin_map = 0
        self.pin_out_val = 0  # [3:0]
        self.pin_out_oe = 0   # [3:0]
        self.rise_sticky = 0  # [3:0]
        self.fall_sticky = 0  # [3:0]
        self.pin_prev = 0     # [3:0]
        self.dpll_cfg = 0x0010
        self.phy_cfg = 0
        self.stuff_cfg = 0
        self.tx_en = 0
        self.rx_en = 0
        self.pipe_tx_en = 0
        self.pipe_rx_en = 0
        self.sync_hit = 0
        self.stuff_err = 0
        self.code_err = 0
        self.se0_det = 0
        self.rx_ovf = 0
        self.match_cfg = 0
        self.crc_poly = 0
        self.crc_state = 0

        # FIFOs
        self.tx_fifo.reset()
        self.rx_fifo.reset()

        # PHY state
        self._reset_phy()

    def _reset_phy(self) -> None:
        eff_period = (self.dpll_cfg >> 4) & 0xFFF
        if eff_period == 0:
            eff_period = 1
        base_limit = eff_period - 1

        self.tx_cnt = 0
        self.tx_frac = 0
        self.tx_limit = base_limit
        self.tx_phase = 0
        self.tx_active = False
        self.tx_sr = 0
        self.tx_bits_rem = 0
        self.tx_run_cnt = 0
        self.tx_last_bit = 0
        self.tx_line_state = self.pin_out_val & 1
        self.tx_sym0 = self.pin_out_val & 1
        self.tx_sym1 = self.pin_out_val & 1
        self.tx_sym2 = self.pin_out_val & 1
        self.tx_cur_bit = self.pin_out_val & 1

        self.rx_cnt = 0
        self.rx_frac = 0
        self.rx_limit = base_limit
        self.rx_phase = 0
        self.rx_prev = 0
        self.rx_prev_sym = 0
        self.rx_run_cnt = 0
        self.rx_last_bit = 0
        self.rx_bit_cnt = 0
        self.rx_sr = 0
        self.match_win = 0
        self.dpll_locked = False
        self.rx_h0 = 0

    def _crc_step(self, din: int) -> None:
        din &= 1
        crc_dir = (self.stuff_cfg >> 8) & 1
        crc_width = (self.stuff_cfg >> 9) & 0x1F
        if crc_dir == 1:
            fb = (self.crc_state ^ din) & 1
            nxt = (self.crc_state >> 1) & 0x7FFFFFFF
            if fb:
                nxt ^= self.crc_poly
            self.crc_state = nxt & 0xFFFFFFFF
        else:
            fb = ((self.crc_state >> crc_width) ^ din) & 1
            wmask = 0xFFFFFFFF >> (31 - crc_width)
            nxt = (self.crc_state << 1) & 0xFFFFFFFF
            if fb:
                nxt ^= self.crc_poly
            self.crc_state = nxt & wmask

    @property
    def tx_busy(self) -> int:
        return 1 if (self.tx_active or not self.tx_fifo.empty) else 0

    def pin_idx(self, j: int) -> int:
        return (self.pin_map >> (j * 4)) & 0xF

    def _get_phy_drive(self) -> tuple[int, int, int, int]:
        """Return (oe_mask, val_mask) override info for P0..P3."""
        pin_drive = (self.phy_cfg >> 3) & 3
        force_se0 = (self.phy_cfg >> 15) & 1
        cpol = (self.phy_cfg >> 8) & 1
        cpha = (self.phy_cfg >> 9) & 1
        line_mode = self.phy_cfg & 7
        if line_mode >= 6:
            line_mode = 0

        ov_oe = 0
        ov_val = 0
        ov_mask = 0

        if self.tx_en or (pin_drive == 2 and force_se0):
            ov_mask |= 1  # P0
            if pin_drive == 2 or pin_drive == 3:
                ov_mask |= 2  # P1

            if pin_drive == 2 and force_se0:
                ov_oe |= 3
                ov_val |= 0
            elif not self.tx_active:
                idle = self.pin_out_val & 1
                if pin_drive == 1:  # Open-drain
                    ov_oe |= (0 if idle else 1)
                else:
                    ov_oe |= 1
                    ov_val |= idle
                if pin_drive == 2:
                    ov_oe |= 2
                    ov_val |= (0 if idle else 2)
                elif pin_drive == 3:
                    ov_oe |= 2
                    ov_val |= (cpol << 1)
            else:
                if line_mode == 5:
                    sym = self.tx_sym0 if self.tx_phase == 0 else (self.tx_sym1 if self.tx_phase == 1 else self.tx_sym2)
                else:
                    sym = self.tx_sym0 if self.tx_phase == 0 else self.tx_sym1

                if pin_drive == 0:
                    ov_oe |= 1
                    ov_val |= sym & 1
                elif pin_drive == 1:
                    if (sym & 1) == 0:
                        ov_oe |= 1
                elif pin_drive == 2:
                    ov_oe |= 3
                    ov_val |= (sym & 1) | (((sym ^ 1) & 1) << 1)
                elif pin_drive == 3:
                    ov_oe |= 3
                    ov_val |= (self.tx_cur_bit & 1)
                    if cpha == 0:
                        sclk = cpol if self.tx_phase == 0 else (cpol ^ 1)
                    else:
                        sclk = (cpol ^ 1) if self.tx_phase == 0 else cpol
                    ov_val |= (sclk << 1)

        return ov_mask, ov_oe, ov_val

    def outputs(self) -> list[tuple[int, int, int]]:
        """Return list of (phys_pin, oe, val) for P0..P3."""
        ov_mask, ov_oe, ov_val = self._get_phy_drive()
        res = []
        for j in range(4):
            phys = self.pin_idx(j)
            if (ov_mask >> j) & 1:
                oe = (ov_oe >> j) & 1
                val = (ov_val >> j) & 1
            else:
                oe = (self.pin_out_oe >> j) & 1
                val = (self.pin_out_val >> j) & 1
            res.append((phys, oe, val))
        return res

    def read_csr(self, addr: int) -> int:
        a = addr & 0xF
        if a == 0:
            return self.pin_map
        if a == 1:
            return ((self.pin_out_oe & 0xF) << 4) | (self.pin_out_val & 0xF)
        if a == 2:
            # Caller supplies pin_level separately via read_csr_with_pins
            return ((self.fall_sticky & 0xF) << 8) | ((self.rise_sticky & 0xF) << 4)
        if a == 3:
            return self.dpll_cfg
        if a == 4:
            return self.phy_cfg
        if a == 5:
            return self.stuff_cfg & 0x7FFF
        if a == 6:
            return (
                ((self.rx_fifo.cnt & 7) << 13)
                | (self.flag_late << 12)
                | (self.rx_ovf << 11)
                | (self.se0_det << 10)
                | (self.code_err << 9)
                | (self.stuff_err << 8)
                | (self.sync_hit << 7)
                | ((1 if self.rx_fifo.full else 0) << 6)
                | ((1 if self.rx_fifo.empty else 0) << 5)
                | ((1 if self.tx_fifo.empty else 0) << 4)
                | ((1 if self.tx_fifo.full else 0) << 3)
                | (self.tx_busy << 2)
                | (self.rx_en << 1)
                | self.tx_en
            )
        if a == 7:
            return self.match_cfg
        if a == 8:
            return self.crc_poly & 0xFFFF
        if a == 9:
            return (self.crc_poly >> 16) & 0xFFFF
        if a == 10:
            return self.crc_state & 0xFFFF
        if a == 11:
            return (self.crc_state >> 16) & 0xFFFF
        if a == 12:
            return self.tx_fifo.cnt & 7
        if a == 13:
            return self.rx_fifo.pop()
        if a == 14:
            return self.dl & 0xFFFF
        if a == 15:
            return self.stamp & 0xFFFF
        return 0

    def read_csr_with_pins(self, addr: int, pin_level: int, pop_rx: bool = True) -> int:
        a = addr & 0xF
        if a == 2:
            return ((self.fall_sticky & 0xF) << 8) | ((self.rise_sticky & 0xF) << 4) | (pin_level & 0xF)
        if a == 13:
            return self.rx_fifo.pop() if pop_rx else self.rx_fifo.peek()
        return self.read_csr(a)

    def write_csr(self, addr: int, val: int) -> None:
        a = addr & 0xF
        v = val & 0xFFFF
        if a == 0:
            self.pin_map = v
        elif a == 1:
            self.pin_out_val = v & 0xF
            self.pin_out_oe = (v >> 4) & 0xF
        elif a == 2:
            self.rise_sticky &= ~((v >> 4) & 0xF)
            self.fall_sticky &= ~((v >> 8) & 0xF)
        elif a == 3:
            self.dpll_cfg = v
        elif a == 4:
            self.phy_cfg = v
        elif a == 5:
            self.stuff_cfg = v & 0x7FFF
        elif a == 6:
            self.tx_en = v & 1
            self.rx_en = (v >> 1) & 1
            self.pipe_tx_en = (v >> 6) & 1
            self.pipe_rx_en = (v >> 7) & 1
            if (v >> 2) & 1:
                self._reset_phy()
            if (v >> 3) & 1:
                self.tx_fifo.reset()
            if (v >> 4) & 1:
                self.rx_fifo.reset()
            if (v >> 5) & 1:
                self.sync_hit = 0
                self.stuff_err = 0
                self.code_err = 0
                self.se0_det = 0
                self.rx_ovf = 0
                self.flag_late = 0
        elif a == 7:
            self.match_cfg = v
        elif a == 8:
            self.crc_poly = (self.crc_poly & 0xFFFF0000) | v
        elif a == 9:
            self.crc_poly = (self.crc_poly & 0x0000FFFF) | (v << 16)
        elif a == 10:
            self.crc_state = (self.crc_state & 0xFFFF0000) | v
        elif a == 11:
            self.crc_state = (self.crc_state & 0x0000FFFF) | (v << 16)
        elif a == 12:
            self.tx_fifo.push(v)
        elif a == 13:
            self.rx_fifo.push(v)
        elif a == 14:
            self.dl = v


class Model:
    """Behavioral model of tt_um_chronos."""

    def __init__(self) -> None:
        self.lanes = [_Lane(i) for i in range(4)]
        self.pkt_sram = [0] * 512
        self.reset()

    def reset(self) -> None:
        # Synchronizers: ui_in[0] resets to 1, others to 0
        self.ui_s1 = 0x01
        self.ui_s2 = 0x01
        self.uio_s1 = 0x00
        self.uio_s2 = 0x00

        # Readback registers
        self.loopback_val = 0xFF
        self.uo_rb = 0  # 3 bits for uo_out[4:2]

        # Global registers
        self.time_cnt = 0
        self.lane_run = 0
        self.pipe_cfg = 0
        self.irq_mask = 0
        self.irq_sticky = 0  # [3:0]

        # SPI state
        self.cs_n_prev = 1
        self.sck_prev = 0
        self.bit_cnt = 0
        self.word_idx = 0
        self.rx_shift = 0
        self.tx_shift = 0
        self.next_tx_word = 0
        self.cmd_is_write = 0
        self.cmd_region = 0
        self.cur_addr = 0
        self.miso = 0

        # Stream router state
        self.rr_ptr = 0
        self.pkt_rd_pending = False
        self.pkt_rd_lane = 0
        self.pkt_rd_data = 0

        for ln in self.lanes:
            ln.reset_state()

    def _pin_in(self) -> int:
        lb_en = (self.pipe_cfg >> 8) & 0xFF
        low = 0
        for k in range(8):
            if (lb_en >> k) & 1:
                bit = (self.loopback_val >> k) & 1
            else:
                bit = (self.uio_s2 >> k) & 1
            low |= bit << k
        mid = ((self.ui_s2 >> 3) & 0x1F) << 8
        high = (self.uo_rb & 0x7) << 13
        return low | mid | high

    def _lane_pin_level(self, ln: _Lane, pin_in: int) -> int:
        lvl = 0
        for j in range(4):
            idx = ln.pin_idx(j)
            lvl |= ((pin_in >> idx) & 1) << j
        return lvl

    def _compute_outputs(self) -> tuple[int, int, int]:
        # Resolve uio_out, uio_oe, uo_out[7:2]
        oe_any = [0] * 14
        low_any = [0] * 14
        high_any = [0] * 14
        for ln in self.lanes:
            for phys, oe, val in ln.outputs():
                if phys < 14 and oe:
                    oe_any[phys] = 1
                    if val == 0:
                        low_any[phys] = 1
                    else:
                        high_any[phys] = 1

        uio_oe = 0
        uio_out = 0
        for k in range(8):
            if oe_any[k]:
                uio_oe |= 1 << k
                if not low_any[k] and high_any[k]:
                    uio_out |= 1 << k

        uo_hi = 0
        for k in range(8, 14):
            if not low_any[k] and high_any[k]:
                uo_hi |= 1 << (k - 6)

        rx_ne = 0
        for i in range(4):
            if not self.lanes[i].rx_fifo.empty:
                rx_ne |= 1 << i
        irq_status = (rx_ne << 4) | (self.irq_sticky & 0xF)
        irq = 1 if (irq_status & self.irq_mask) != 0 else 0

        uo_out = uo_hi | (irq << 1) | (self.miso & 1)
        return uo_out & 0xFF, uio_out & 0xFF, uio_oe & 0xFF

    def _host_read(self, region: int, addr: int, pin_in: int) -> int:
        if region == 0:
            a = addr & 0xF
            if a == 0:
                rx_ne = 0
                tx_b = 0
                h = 0
                for i in range(4):
                    if not self.lanes[i].rx_fifo.empty:
                        rx_ne |= 1 << i
                    if self.lanes[i].tx_busy:
                        tx_b |= 1 << i
                    if self.lanes[i].halted_inst:
                        h |= 1 << i
                return (rx_ne << 12) | (tx_b << 8) | (h << 4) | (self.lane_run & 0xF)
            if a == 1:
                return 0
            if a == 2:
                return self.pipe_cfg
            if a == 3:
                rx_ne = 0
                for i in range(4):
                    if not self.lanes[i].rx_fifo.empty:
                        rx_ne |= 1 << i
                irq_status = (rx_ne << 4) | (self.irq_sticky & 0xF)
                return (irq_status << 8) | (self.irq_mask & 0xFF)
            if 4 <= a <= 7:
                return self.lanes[a - 4].pc & 0x1FF
            if a == 8:
                return self.time_cnt & 0xFFFF
            if a == 9:
                return pin_in & 0xFFFF
            if a == 10:
                return 0xC405
            if a == 11:
                return 0
            return 0
        if region == 1:
            ln = self.lanes[(addr >> 10) & 3]
            pl = self._lane_pin_level(ln, pin_in)
            return ln.read_csr_with_pins(addr & 0xF, pl, pop_rx=True)
        if region == 2:
            return self.pkt_sram[addr & 0x1FF] & 0xFFFF
        if region == 3:
            return 0
        # 4..7: IMEM
        l_idx = region - 4
        if (self.lane_run >> l_idx) & 1:
            return 0
        return self.lanes[l_idx].imem[addr & 0x1FF] & 0xFFFF

    def _inc_addr(self, region: int, addr: int) -> int:
        if region == 0:
            return (addr + 1) & 0xF
        if region == 1:
            csr = addr & 0xF
            if csr in (12, 13):
                return addr
            return (addr & 0xFF0) | ((csr + 1) & 0xF)
        if region == 2 or region >= 4:
            return (addr & 0xE00) | ((addr + 1) & 0x1FF)
        return addr

    def _host_write(
        self,
        region: int,
        addr: int,
        data: int,
        host_csr_writes: dict[tuple[int, int], int],
        time_write: list[int],
    ) -> None:
        v = data & 0xFFFF
        if region == 0:
            a = addr & 0xF
            if a == 0:
                new_run = v & 0xF
                for i in range(4):
                    was = (self.lane_run >> i) & 1
                    now = (new_run >> i) & 1
                    if not was and now:
                        self.lanes[i].halted_inst = 0
                        self.lanes[i].prefetch = True
                        self.lanes[i].stalling = False
                        self.lanes[i].pkt_wait_read = False
                self.lane_run = new_run
            elif a == 1:
                for i in range(4):
                    if (v >> i) & 1:
                        self.lanes[i].reset_state()
                        self.lane_run &= ~(1 << i)
            elif a == 2:
                self.pipe_cfg = v
            elif a == 3:
                self.irq_mask = v & 0xFF
                self.irq_sticky &= ~((v >> 8) & 0xF)
            elif 4 <= a <= 7:
                l_idx = a - 4
                if not ((self.lane_run >> l_idx) & 1):
                    self.lanes[l_idx].pc = v & 0x1FF
            elif a == 8:
                time_write.append(v)
            elif a == 11:
                for i in range(4):
                    if (v >> i) & 1:
                        self.lanes[i].trig_flag = 1
        elif region == 1:
            l_idx = (addr >> 10) & 3
            csr = addr & 0xF
            host_csr_writes[(l_idx, csr)] = v
        elif region == 2:
            self.pkt_sram[addr & 0x1FF] = v
        elif region >= 4:
            l_idx = region - 4
            if not ((self.lane_run >> l_idx) & 1):
                self.lanes[l_idx].imem[addr & 0x1FF] = v

    def _step_phy(self, ln: _Lane, pin_level: int, rise: int, fall: int) -> None:
        eff_period = (ln.dpll_cfg >> 4) & 0xFFF
        if eff_period == 0:
            eff_period = 1
        base_limit = eff_period - 1
        frac = ln.dpll_cfg & 0xF
        line_mode = ln.phy_cfg & 7
        if line_mode >= 6:
            line_mode = 0
        pin_drive = (ln.phy_cfg >> 3) & 3
        sync_mode = (ln.phy_cfg >> 5) & 3
        lsb_first = (ln.phy_cfg >> 7) & 1
        cpol = (ln.phy_cfg >> 8) & 1
        cpha = (ln.phy_cfg >> 9) & 1
        duplex = (ln.phy_cfg >> 10) & 1
        auto_crc_tx = (ln.phy_cfg >> 11) & 1
        auto_crc_rx = (ln.phy_cfg >> 12) & 1
        diff_rx = (ln.phy_cfg >> 13) & 1
        rx_on_p0 = (ln.phy_cfg >> 14) & 1
        stuff_len = ln.stuff_cfg & 7
        stuff_mode = (ln.stuff_cfg >> 3) & 1
        word_bits = (ln.stuff_cfg >> 4) & 0xF
        match_en = (ln.stuff_cfg >> 14) & 1
        n_phases = 3 if line_mode == 5 else 2

        rx_in = (pin_level & 1) if (diff_rx or rx_on_p0) else ((pin_level >> 2) & 1)
        if duplex and (pin_drive == 3 or sync_mode == 3):
            rx_in = (pin_level >> 2) & 1

        def tx_load_word(prepare: bool = True) -> bool:
            if not ln.tx_en or ln.tx_active or ln.tx_fifo.empty:
                return False
            ln.tx_sr = ln.tx_fifo.pop()
            ln.tx_bits_rem = word_bits + 1
            ln.tx_active = True
            ln.tx_phase = 0
            ln.tx_line_state = ln.pin_out_val & 1
            if prepare:
                tx_prepare_bit()
            return True

        def tx_prepare_bit() -> None:
            if stuff_len != 0 and ln.tx_run_cnt == stuff_len:
                e = (ln.tx_last_bit ^ 1) if stuff_mode == 1 else 0
                ln.tx_run_cnt = 1 if stuff_mode == 1 else 0
                ln.tx_last_bit ^= 1
            else:
                if lsb_first:
                    b = ln.tx_sr & 1
                    ln.tx_sr = ln.tx_sr >> 1
                else:
                    b = (ln.tx_sr >> word_bits) & 1
                    ln.tx_sr = (ln.tx_sr << 1) & 0xFFFF
                ln.tx_bits_rem -= 1
                e = b
                if auto_crc_tx:
                    ln._crc_step(b)
                if stuff_len != 0:
                    if stuff_mode == 0:
                        ln.tx_run_cnt = (ln.tx_run_cnt + 1) if b == 1 else 0
                    else:
                        if b == ln.tx_last_bit:
                            ln.tx_run_cnt += 1
                        else:
                            ln.tx_run_cnt = 1
                        ln.tx_last_bit = b
            ln.tx_cur_bit = e
            if line_mode == 0:
                s = e if (pin_drive == 3 or sync_mode == 3) else (e ^ cpol)
                ln.tx_sym0 = s
                ln.tx_sym1 = s
                ln.tx_sym2 = s
            elif line_mode == 1:
                if e == 0:
                    ln.tx_line_state ^= 1
                ln.tx_sym0 = ln.tx_line_state
                ln.tx_sym1 = ln.tx_line_state
            elif line_mode == 2:
                if e == 1:
                    ln.tx_line_state ^= 1
                ln.tx_sym0 = ln.tx_line_state
                ln.tx_sym1 = ln.tx_line_state
            elif line_mode == 3:
                ln.tx_sym0 = (e ^ 1) ^ cpol
                ln.tx_sym1 = e ^ cpol
            elif line_mode == 4:
                s0 = ln.tx_line_state ^ 1
                s1 = ln.tx_line_state if e == 0 else s0
                ln.tx_sym0 = s0
                ln.tx_sym1 = s1
                ln.tx_line_state = s1
            elif line_mode == 5:
                ln.tx_sym0 = 1 ^ cpol
                ln.tx_sym1 = e ^ cpol
                ln.tx_sym2 = 0 ^ cpol

        def tx_advance_bit() -> None:
            if ln.tx_bits_rem <= 0:
                ln.tx_active = False
                if ln.tx_en and not ln.tx_fifo.empty:
                    tx_load_word()
            else:
                tx_prepare_bit()

        def rx_emit_bit(e: int) -> None:
            if diff_rx and ln.rx_en and (pin_level & 3) == 0:
                ln.se0_det = 1
                return
            if match_en:
                if lsb_first:
                    mw = ((e & 1) << 7) | (ln.match_win >> 1)
                else:
                    mw = ((ln.match_win << 1) | (e & 1)) & 0xFF
                mm = (ln.match_cfg >> 8) & 0xFF
                mv = ln.match_cfg & 0xFF
                ln.match_win = mw
                if (mw & mm) == (mv & mm):
                    ln.sync_hit = 1
                    ln.stuff_cfg &= ~(1 << 14)
                    ln.rx_bit_cnt = 0
                    ln.rx_run_cnt = 0
                return
            if stuff_len != 0 and ln.rx_run_cnt == stuff_len:
                exp = 0 if stuff_mode == 0 else (ln.rx_last_bit ^ 1)
                if e != exp:
                    ln.stuff_err = 1
                ln.rx_run_cnt = 1 if stuff_mode == 1 else 0
                ln.rx_last_bit = e
                return
            if auto_crc_rx:
                ln._crc_step(e)
            if stuff_len != 0:
                if stuff_mode == 0:
                    ln.rx_run_cnt = (ln.rx_run_cnt + 1) if e == 1 else 0
                else:
                    if e == ln.rx_last_bit:
                        ln.rx_run_cnt += 1
                    else:
                        ln.rx_run_cnt = 1
                    ln.rx_last_bit = e
            if lsb_first:
                sr_next = ((e & 1) << 15) | (ln.rx_sr >> 1)
            else:
                sr_next = ((ln.rx_sr << 1) | (e & 1)) & 0xFFFF
            ln.rx_sr = sr_next
            if ln.rx_bit_cnt == word_bits:
                if lsb_first:
                    word = sr_next >> (15 - word_bits)
                else:
                    word = sr_next & ((1 << (word_bits + 1)) - 1)
                if not ln.rx_fifo.push(word):
                    ln.rx_ovf = 1
                ln.rx_bit_cnt = 0
            else:
                ln.rx_bit_cnt = (ln.rx_bit_cnt + 1) & 0xF

        def rx_decode_sample(sample: int) -> None:
            if line_mode == 0:
                e = sample if (pin_drive == 3 or sync_mode == 3) else (sample ^ cpol)
                rx_emit_bit(e)
            elif line_mode == 1:
                e = 1 if sample == ln.rx_prev_sym else 0
                ln.rx_prev_sym = sample
                rx_emit_bit(e)
            elif line_mode == 2:
                e = 1 if sample != ln.rx_prev_sym else 0
                ln.rx_prev_sym = sample
                rx_emit_bit(e)
            elif line_mode == 5:
                rx_emit_bit(sample ^ cpol)

        # SE0 detection
        if diff_rx and ln.rx_en and (pin_level & 3) == 0:
            ln.se0_det = 1

        if sync_mode == 3:
            # External clock on P1
            leading = ((fall >> 1) & 1) if cpol else ((rise >> 1) & 1)
            trailing = ((rise >> 1) & 1) if cpol else ((fall >> 1) & 1)
            if ln.tx_en and not ln.tx_active:
                tx_load_word(prepare=(cpha == 0))
            if cpha == 0:
                if ln.rx_en and leading:
                    rx_decode_sample(rx_in)
                if ln.tx_en and ln.tx_active and trailing:
                    tx_advance_bit()
            else:
                if ln.tx_en and ln.tx_active and leading:
                    if ln.tx_bits_rem == word_bits + 1:
                        tx_prepare_bit()
                    else:
                        tx_advance_bit()
                if ln.rx_en and trailing:
                    rx_decode_sample(rx_in)
            ln.rx_prev = rx_in
            return

        # TX DPLL
        if ln.tx_en:
            if not ln.tx_active:
                tx_load_word()
            else:
                tx_end = ln.tx_cnt == ln.tx_limit
                if tx_end:
                    total = ln.tx_frac + frac
                    ln.tx_frac = total & 0xF
                    ln.tx_limit = base_limit + (total >> 4)
                    ln.tx_cnt = 0
                    if duplex and pin_drive == 3 and ln.rx_en and ln.tx_phase == 0:
                        rx_decode_sample((pin_level >> 2) & 1)
                    ln.tx_phase += 1
                    if ln.tx_phase >= n_phases:
                        ln.tx_phase = 0
                        tx_advance_bit()
                else:
                    ln.tx_cnt += 1

        # RX DPLL
        if not ln.rx_en:
            ln.dpll_locked = False
            ln.rx_prev = rx_in
            return

        if duplex and pin_drive == 3:
            ln.rx_prev = rx_in
            return

        edge = rx_in != ln.rx_prev
        snapped = False
        suppress_mid = False
        if sync_mode == 1 and edge:
            ln.rx_phase = 0
            ln.rx_limit = base_limit
            ln.rx_frac = 0
            ln.rx_cnt = 1 if base_limit > 0 else 0
            snapped = True
        elif sync_mode == 2:
            if not ln.dpll_locked and edge:
                ln.rx_phase = 1
                ln.rx_limit = base_limit
                ln.rx_frac = 0
                ln.rx_cnt = 1 if base_limit > 0 else 0
                ln.dpll_locked = True
                suppress_mid = True
                snapped = True
            elif ln.dpll_locked and edge:
                half = ln.rx_limit >> 1
                if (ln.rx_phase == 0 and ln.rx_cnt > half) or (ln.rx_phase == 1 and ln.rx_cnt <= half):
                    ln.rx_phase = 1
                    ln.rx_limit = base_limit
                    ln.rx_frac = 0
                    ln.rx_cnt = 1 if base_limit > 0 else 0
                    suppress_mid = True
                    snapped = True

        rx_end = (ln.rx_cnt == ln.rx_limit) and not snapped
        rx_mid = (ln.rx_cnt == (ln.rx_limit >> 1)) and not suppress_mid

        if line_mode == 3 or line_mode == 4:
            if rx_mid:
                if ln.rx_phase == 0:
                    ln.rx_h0 = rx_in
                elif ln.rx_phase == 1:
                    h0, h1 = ln.rx_h0, rx_in
                    if line_mode == 3:
                        if h0 == h1:
                            ln.code_err = 1
                        else:
                            rx_emit_bit(h1 ^ cpol)
                    else:
                        rx_emit_bit(1 if h0 == h1 else 0)
        elif line_mode == 5:
            if rx_mid and ln.rx_phase == 1:
                rx_decode_sample(rx_in)
        else:
            if sync_mode == 1:
                if rx_end and ln.rx_phase == 0:
                    rx_decode_sample(rx_in)
            else:
                if rx_mid and ln.rx_phase == 0:
                    rx_decode_sample(rx_in)

        if not snapped:
            if rx_end:
                total = ln.rx_frac + frac
                ln.rx_frac = total & 0xF
                ln.rx_limit = base_limit + (total >> 4)
                ln.rx_cnt = 0
                ln.rx_phase += 1
                if ln.rx_phase >= n_phases:
                    ln.rx_phase = 0
            else:
                ln.rx_cnt += 1
        ln.rx_prev = rx_in

    def step(self, given: dict[str, int]) -> dict[str, int | None]:
        ui_in = int(given["ui_in"]) & 0xFF
        uio_in = int(given["uio_in"]) & 0xFF

        # 1. Outputs visible before rising clock edge
        uo_out, uio_out, uio_oe = self._compute_outputs()

        # 2. Sample current synchronized inputs
        pin_in = self._pin_in()
        cs_n_s = self.ui_s2 & 1
        sck_s = (self.ui_s2 >> 1) & 1
        mosi_s = (self.ui_s2 >> 2) & 1

        cs_fall = (cs_n_s == 0) and (self.cs_n_prev == 1)
        sck_rise = (cs_n_s == 0) and (sck_s == 1) and (self.sck_prev == 0)
        sck_fall = (cs_n_s == 0) and (sck_s == 0) and (self.sck_prev == 1)

        # Track updates for this rising edge
        rd_pending_at_start = self.pkt_rd_pending
        host_csr_writes: dict[tuple[int, int], int] = {}
        lane_csr_writes: dict[tuple[int, int], int] = {}
        time_write: list[int] = []
        send_reqs: list[tuple[int, int, int]] = []  # (lane, tgt, val)
        pkt_reqs: list[tuple[int, int, int, int, int]] = []  # (lane, is_wr, addr, rd, auto_inc)
        trig_sets: list[int] = []

        # 3. Host SPI interface
        if cs_n_s == 1:
            self.bit_cnt = 0
            self.word_idx = 0
            self.miso = 0
        else:
            if cs_fall:
                h_bits = 0
                for i in range(4):
                    if self.lanes[i].halted_inst:
                        h_bits |= 1 << i
                status = (h_bits << 4) | (self.lane_run & 0xF)
                self.tx_shift = (0xC1 << 8) | status
                self.miso = 1
            if sck_rise:
                rx_word = ((self.rx_shift << 1) | mosi_s) & 0xFFFF
                self.rx_shift = rx_word
                bc = self.bit_cnt
                self.bit_cnt = (bc + 1) & 0xF
                if bc == 7 and self.word_idx == 2 and self.cmd_is_write == 0:
                    if not (self.cmd_region == 1 and (self.cur_addr & 0xF) == 13):
                        self.cur_addr = self._inc_addr(self.cmd_region, self.cur_addr)
                        self.next_tx_word = self._host_read(self.cmd_region, self.cur_addr, pin_in)
                elif bc == 15:
                    widx = self.word_idx
                    self.word_idx = 2 if widx == 2 else (widx + 1)
                    if widx == 0:
                        self.cmd_is_write = (rx_word >> 15) & 1
                        self.cmd_region = (rx_word >> 12) & 7
                        self.cur_addr = rx_word & 0xFFF
                        if self.cmd_is_write == 0:
                            self.next_tx_word = self._host_read(self.cmd_region, self.cur_addr, pin_in)
                    elif widx >= 1 and self.cmd_is_write == 1:
                        self._host_write(self.cmd_region, self.cur_addr, rx_word, host_csr_writes, time_write)
                        self.cur_addr = self._inc_addr(self.cmd_region, self.cur_addr)
            if sck_fall:
                if self.bit_cnt == 0:
                    load_w = self.next_tx_word if (self.word_idx == 2 and self.cmd_is_write == 0) else 0
                    self.tx_shift = load_w & 0xFFFF
                    self.miso = (load_w >> 15) & 1
                else:
                    self.miso = (self.tx_shift >> 14) & 1
                    self.tx_shift = (self.tx_shift << 1) & 0xFFFF

        # 4. Update lane pin edge detectors & run lane execution + PHY
        for i in range(4):
            ln = self.lanes[i]
            pl = self._lane_pin_level(ln, pin_in)
            rise = pl & (~ln.pin_prev & 0xF)
            fall = (~pl & 0xF) & ln.pin_prev
            ln.rise_sticky |= rise
            ln.fall_sticky |= fall
            ln.pin_prev = pl

            self._step_phy(ln, pl, rise, fall)

            if not ((self.lane_run >> i) & 1):
                continue

            if ln.prefetch:
                ln.inst_reg = ln.imem[ln.pc & 0x1FF] & 0xFFFF
                ln.prefetch = False
                continue

            inst = ln.inst_reg
            op = (inst >> 12) & 0xF
            diff = (self.time_cnt - ln.dl) & 0xFFFF
            dl_reached = ((diff >> 15) & 1) == 0
            dl_past = dl_reached and (diff != 0)
            advance = True

            if op == 0x0:  # ALU
                rd = (inst >> 10) & 3
                rs = (inst >> 8) & 3
                fn = (inst >> 4) & 0xF
                imm4 = inst & 0xF
                a = ln.r[rd]
                b = ln.r[rs]
                if fn == 0:
                    res = b
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 1:
                    s = a + b
                    res = s & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 2:
                    s = a + ((~b) & 0xFFFF) + 1
                    res = s & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 3:
                    res = a & b
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 4:
                    res = a | b
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 5:
                    res = a ^ b
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 6:
                    res = (~b) & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 7:
                    s = a + ((~b) & 0xFFFF) + 1
                    res = s & 0xFFFF
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 8:
                    sh = (b & 0xF) if imm4 == 0 else imm4
                    if sh > 0:
                        ln.flag_c = (a >> (16 - sh)) & 1
                        res = (a << sh) & 0xFFFF
                        ln.r[rd] = res
                    else:
                        res = a
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 9:
                    sh = (b & 0xF) if imm4 == 0 else imm4
                    if sh > 0:
                        ln.flag_c = (a >> (sh - 1)) & 1
                        res = (a >> sh) & 0xFFFF
                        ln.r[rd] = res
                    else:
                        res = a
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xA:
                    s = a + imm4
                    res = s & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xB:
                    s = a + ((~imm4) & 0xFFFF) + 1
                    res = s & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xC:
                    res = a & imm4
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xD:
                    res = a | imm4
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xE:
                    ln._crc_step(b & 1)
                elif fn == 0xF:
                    res = _bit_rev16(b) if (imm4 & 1) else (((b & 0xFF) << 8) | ((b >> 8) & 0xFF))
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1

            elif op == 0x1:  # LDI
                rd = (inst >> 10) & 3
                hi = (inst >> 8) & 3
                imm8 = inst & 0xFF
                if hi == 0:
                    res = imm8
                elif hi == 1:
                    res = (imm8 << 8) | (ln.r[rd] & 0xFF)
                elif hi == 2:
                    res = 0xFF00 | imm8
                else:
                    s = ln.r[rd] + imm8
                    ln.flag_c = (s >> 16) & 1
                    res = s & 0xFFFF
                ln.r[rd] = res
                ln.flag_z = 1 if res == 0 else 0
                ln.flag_n = (res >> 15) & 1

            elif op == 0x2:  # TIME / DL
                rd = (inst >> 10) & 3
                mode = (inst >> 8) & 3
                imm8 = inst & 0xFF
                if mode == 0:
                    ln.r[rd] = self.time_cnt & 0xFFFF
                elif mode == 1:
                    ln.dl = ln.r[rd] if imm8 == 0 else ((self.time_cnt + imm8) & 0xFFFF)
                elif mode == 2:
                    ln.dl = (ln.dl + (ln.r[rd] if imm8 == 0 else imm8)) & 0xFFFF
                else:
                    if rd == 0:  # WAITDL
                        if not ln.stalling and dl_past:
                            ln.flag_late = 1
                        if not dl_reached:
                            ln.stalling = True
                            advance = False
                        else:
                            ln.stalling = False
                    elif rd == 1:
                        ln.dl = self.time_cnt & 0xFFFF
                    elif rd == 2:
                        res = (self.time_cnt - ln.dl) & 0xFFFF
                        ln.r[0] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = (res >> 15) & 1
                    elif rd == 3:
                        res = ln.stamp & 0xFFFF
                        ln.r[0] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = (res >> 15) & 1

            elif op == 0x3:  # PIN / PIN.AT
                at_dl = (inst >> 11) & 1
                is_oe = (inst >> 10) & 1
                pmode = (inst >> 8) & 3
                msk = (inst >> 4) & 0xF
                val = inst & 0xF
                if at_dl:
                    if not ln.stalling and dl_past:
                        ln.flag_late = 1
                    if not dl_reached:
                        ln.stalling = True
                        advance = False
                    else:
                        ln.stalling = False
                if advance:
                    if pmode == 0:
                        if is_oe == 0:
                            ln.pin_out_oe |= msk
                            ln.pin_out_val = (ln.pin_out_val & ~msk) | (val & msk)
                        else:
                            for j in range(4):
                                if (msk >> j) & 1:
                                    if (val >> j) & 1:
                                        ln.pin_out_oe &= ~(1 << j)
                                    else:
                                        ln.pin_out_oe |= 1 << j
                                        ln.pin_out_val &= ~(1 << j)
                    elif pmode == 1:
                        ln.pin_out_oe = (ln.pin_out_oe & ~msk) | (val & msk)
                    elif pmode == 2:
                        ridx = val & 3
                        bit0 = ln.r[ridx] & 1
                        if is_oe == 0:
                            ln.pin_out_oe |= 1
                            ln.pin_out_val = (ln.pin_out_val & ~1) | bit0
                        else:
                            ln.pin_out_oe = (ln.pin_out_oe & ~1) | (bit0 ^ 1)
                            ln.pin_out_val &= ~1
                        if msk & 1:
                            ln.r[ridx] = (ln.r[ridx] >> 1) & 0xFFFF
                    elif pmode == 3:
                        ridx = val & 3
                        res = pl & msk
                        ln.r[ridx] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = 0

            elif op == 0x4:  # WAIT_EV
                to_en = (inst >> 11) & 1
                pol = (inst >> 9) & 3
                src = (inst >> 5) & 0xF
                opt = inst & 0x1F
                ev = False
                if src <= 3:
                    if opt & 1:
                        ev = bool(((rise >> src) | (fall >> src)) & 1)
                    elif pol == 0:
                        ev = ((pl >> src) & 1) == 0
                    elif pol == 1:
                        ev = ((pl >> src) & 1) == 1
                    elif pol == 2:
                        ev = ((rise >> src) & 1) == 1
                    else:
                        ev = ((fall >> src) & 1) == 1
                elif src == 4:
                    ev = (pl & 3) == 0
                elif src == 5:
                    ev = not ln.rx_fifo.empty
                elif src == 6:
                    ev = not ln.tx_fifo.full
                elif src == 7:
                    ev = ln.tx_busy == 0
                elif src == 8:
                    ev = bool(ln.sync_hit)
                elif src == 9:
                    ev = bool(ln.code_err)
                elif src == 10:
                    ev = bool(ln.stuff_err)
                elif src == 11:
                    ev = bool(ln.trig_flag)
                elif src == 12:
                    ev = (not ln.rx_fifo.empty) or bool(ln.code_err) or bool(ln.se0_det) or bool(ln.stuff_err)
                else:
                    ev = True

                to_hit = bool(to_en) and dl_reached
                if ev or to_hit:
                    ln.stamp = self.time_cnt & 0xFFFF
                    if opt & 2:
                        ln.dl = self.time_cnt & 0xFFFF
                    ln.flag_z = 1 if (not ev and to_hit) else 0
                    if src == 11 and ev:
                        ln.trig_flag = 0
                    ln.stalling = False
                else:
                    ln.stalling = True
                    advance = False

            elif op == 0x5:  # CSR_R
                rd = (inst >> 10) & 3
                csr = (inst >> 4) & 0xF
                res = ln.read_csr_with_pins(csr, pl, pop_rx=True)
                ln.r[rd] = res
                ln.flag_z = 1 if res == 0 else 0
                ln.flag_n = (res >> 15) & 1

            elif op == 0x6:  # CSR_W
                rs = (inst >> 10) & 3
                imm_en = (inst >> 9) & 1
                csr = (inst >> 4) & 0xF
                imm4 = inst & 0xF
                lane_csr_writes[(i, csr)] = imm4 if imm_en else ln.r[rs]

            elif op == 0x7:  # PKT_MEM
                is_wr = (inst >> 11) & 1
                auto_inc = (inst >> 10) & 1
                rd = (inst >> 8) & 3
                addr_r = (inst >> 6) & 3
                if ln.pkt_wait_read:
                    if self.pkt_rd_pending and self.pkt_rd_lane == i:
                        res = self.pkt_rd_data & 0xFFFF
                        ln.r[rd] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = (res >> 15) & 1
                        if auto_inc and addr_r != rd:
                            ln.r[addr_r] = (ln.r[addr_r] + 1) & 0xFFFF
                        ln.pkt_wait_read = False
                        self.pkt_rd_pending = False
                    else:
                        advance = False
                else:
                    pkt_reqs.append((i, is_wr, ln.r[addr_r] & 0x1FF, rd, auto_inc))
                    advance = False

            elif op == 0x8:  # FIFO / PIPE / TRIG
                fn = (inst >> 10) & 3
                rd = (inst >> 8) & 3
                tgt = (inst >> 6) & 3
                imm6 = inst & 0x3F
                if fn == 0:  # PUSH
                    if (imm6 & 1) and ln.tx_fifo.full:
                        advance = False
                    else:
                        ln.tx_fifo.push(ln.r[rd])
                elif fn == 1:  # POP
                    if (imm6 & 1) and ln.rx_fifo.empty:
                        advance = False
                    else:
                        res = ln.rx_fifo.pop()
                        ln.r[rd] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = (res >> 15) & 1
                elif fn == 2:  # TRIG
                    if (imm6 & 2) == 0:
                        trig_sets.append(tgt)
                    if imm6 & 1:
                        self.irq_sticky |= 1 << i
                elif fn == 3:  # SEND
                    send_reqs.append((i, tgt, ln.r[rd]))
                    if imm6 & 1:
                        advance = False  # resolved in router below

            elif op == 0x9:  # JMP
                ln.pc = inst & 0x1FF
                ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                advance = False

            elif op == 0xA:  # CALL
                ln.stack[ln.sp] = (ln.pc + 1) & 0x1FF
                ln.sp = (ln.sp + 1) & 3
                ln.pc = inst & 0x1FF
                ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                advance = False

            elif op == 0xB:  # SYS
                fn = (inst >> 10) & 3
                if fn == 0:  # RET
                    ln.sp = (ln.sp - 1) & 3
                    ln.pc = ln.stack[ln.sp] & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False
                elif fn == 1:  # HALT
                    ln.pc = (ln.pc + 1) & 0x1FF
                    ln.halted_inst = 1
                    self.lane_run &= ~(1 << i)
                    self.irq_sticky |= 1 << i
                    advance = False
                elif fn == 3:  # IRQ
                    self.irq_sticky |= 1 << i

            elif op == 0xC:  # Bcc
                cond = (inst >> 9) & 7
                off9 = inst & 0x1FF
                take = (
                    (cond == 0 and ln.flag_z == 1)
                    or (cond == 1 and ln.flag_z == 0)
                    or (cond == 2 and ln.flag_c == 1)
                    or (cond == 3 and ln.flag_c == 0)
                    or (cond == 4 and ln.flag_n == 1)
                    or (cond == 5 and ln.flag_n == 0)
                    or (cond == 6 and not ln.rx_fifo.empty)
                    or (cond == 7 and not ln.tx_fifo.full)
                )
                if take:
                    ln.pc = (ln.pc + off9) & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False

            elif op == 0xD:  # DJNZ
                rd = (inst >> 10) & 3
                addr = inst & 0x1FF
                nxt = (ln.r[rd] - 1) & 0xFFFF
                ln.r[rd] = nxt
                ln.flag_z = 1 if nxt == 0 else 0
                ln.flag_n = (nxt >> 15) & 1
                if nxt != 0:
                    ln.pc = addr
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False

            elif op == 0xE:  # BPIN
                p = (inst >> 10) & 3
                pol = (inst >> 9) & 1
                if ((pl >> p) & 1) == pol:
                    ln.pc = inst & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False

            elif op == 0xF:  # BSTAT
                f = (inst >> 9) & 7
                take = (
                    (f == 0 and ln.flag_late == 1)
                    or (f == 1 and ln.sync_hit == 1)
                    or (f == 2 and ln.code_err == 1)
                    or (f == 3 and ln.stuff_err == 1)
                    or (f == 4 and ln.se0_det == 1)
                    or (f == 5 and ln.tx_busy == 1)
                    or (f == 6 and dl_reached)
                    or (f == 7 and ln.trig_flag == 1)
                )
                if take:
                    if f == 7:
                        ln.trig_flag = 0
                    ln.pc = inst & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False

            if advance:
                ln.pc = (ln.pc + 1) & 0x1FF
                ln.inst_reg = ln.imem[ln.pc] & 0xFFFF

        # 5. Stream router: Packet SRAM Port B arbiter
        if not rd_pending_at_start and pkt_reqs:
            req_map = {r[0]: r for r in pkt_reqs}
            for off in range(4):
                w = (self.rr_ptr + off) & 3
                if w in req_map:
                    _, is_wr, addr, rd, auto_inc = req_map[w]
                    ln = self.lanes[w]
                    self.rr_ptr = (w + 1) & 3
                    if is_wr:
                        self.pkt_sram[addr] = ln.r[rd] & 0xFFFF
                        if auto_inc:
                            inst = ln.inst_reg
                            addr_r = (inst >> 6) & 3
                            ln.r[addr_r] = (ln.r[addr_r] + 1) & 0xFFFF
                        ln.pc = (ln.pc + 1) & 0x1FF
                        ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    else:
                        self.pkt_rd_pending = True
                        self.pkt_rd_lane = w
                        self.pkt_rd_data = self.pkt_sram[addr] & 0xFFFF
                        ln.pkt_wait_read = True
                    break

        # 6. Stream router: SEND and background pipes (using pre-edge CSR state)
        targeted = [False] * 4
        for l_idx, tgt, val in sorted(send_reqs, key=lambda x: x[0]):
            if not targeted[tgt] and not self.lanes[tgt].tx_fifo.full:
                self.lanes[tgt].tx_fifo.push(val)
                targeted[tgt] = True
                ln = self.lanes[l_idx]
                inst = ln.inst_reg
                if inst & 1:  # blocking SEND acked
                    ln.pc = (ln.pc + 1) & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF

        for src in range(4):
            s_ln = self.lanes[src]
            if not s_ln.pipe_rx_en or s_ln.rx_fifo.empty:
                continue
            dst = (self.pipe_cfg >> (src * 2)) & 3
            d_ln = self.lanes[dst]
            if not d_ln.pipe_tx_en or d_ln.tx_fifo.full or targeted[dst]:
                continue
            d_ln.tx_fifo.push(s_ln.rx_fifo.pop())
            targeted[dst] = True

        # 7. Apply CSR writes (lane takes priority over host)
        for (l_idx, csr), val in host_csr_writes.items():
            if (l_idx, csr) not in lane_csr_writes:
                self.lanes[l_idx].write_csr(csr, val)
        for (l_idx, csr), val in lane_csr_writes.items():
            self.lanes[l_idx].write_csr(csr, val)

        # 8. Inter-lane trigger pulses
        for tgt in trig_sets:
            self.lanes[tgt].trig_flag = 1

        # 9. Global time counter
        if time_write:
            self.time_cnt = time_write[-1] & 0xFFFF
        else:
            self.time_cnt = (self.time_cnt + 1) & 0xFFFF

        # 10. Loopback and uo_out[4:2] readback
        lb = 0
        for k in range(8):
            bit = 0 if ((uio_oe >> k) & 1) and (((uio_out >> k) & 1) == 0) else 1
            lb |= bit << k
        self.loopback_val = lb
        self.uo_rb = (uo_out >> 2) & 0x7

        # 11. Advance synchronizers and edge detectors
        self.cs_n_prev = cs_n_s
        self.sck_prev = sck_s
        self.ui_s2 = self.ui_s1
        self.ui_s1 = ui_in
        self.uio_s2 = self.uio_s1
        self.uio_s1 = uio_in

        return {"uo_out": uo_out, "uio_out": uio_out, "uio_oe": uio_oe}


def _spi_txn(is_write: int, region: int, addr: int, words: list[int], half_period: int, ui_hi: int, uio_val: int) -> list[dict[str, int]]:
    """Generate SPI Mode 0 transaction vectors (safe for 2-stage sync and clk/4)."""
    cmd = ((is_write & 1) << 15) | ((region & 7) << 12) | (addr & 0xFFF)
    seq: list[dict[str, int]] = []
    # Assert CS_N low for a few cycles before first SCK edge
    for _ in range(4):
        seq.append({"ui_in": (ui_hi << 3) | 0, "uio_in": uio_val, "ena": 1})
    all_words = [cmd] + words
    for w in all_words:
        for b in range(15, -1, -1):
            mosi = (w >> b) & 1
            base = (ui_hi << 3) | (mosi << 2)
            for _ in range(half_period):
                seq.append({"ui_in": base, "uio_in": uio_val, "ena": 1})
            for _ in range(half_period):
                seq.append({"ui_in": base | 2, "uio_in": uio_val, "ena": 1})
    # Deassert CS_N high
    for _ in range(4):
        seq.append({"ui_in": (ui_hi << 3) | 1, "uio_in": uio_val, "ena": 1})
    return seq


def _rand_inst(rng: random.Random) -> int:
    """Generate a mostly sensible Chronos-16 instruction."""
    op = rng.choice([0x0, 0x1, 0x2, 0x3, 0x5, 0x6, 0x8, 0x9, 0xB, 0xC, 0xD, 0xE, 0xF])
    if op == 0x0:
        rd = rng.randrange(4)
        rs = rng.randrange(4)
        fn = rng.randrange(16)
        imm4 = rng.randrange(16)
        return (rd << 10) | (rs << 8) | (fn << 4) | imm4
    if op == 0x1:
        rd = rng.randrange(4)
        hi = rng.randrange(4)
        imm8 = rng.randrange(256)
        return (0x1 << 12) | (rd << 10) | (hi << 8) | imm8
    if op == 0x2:
        rd = rng.randrange(4)
        mode = rng.randrange(3)
        imm8 = rng.randrange(16)
        return (0x2 << 12) | (rd << 10) | (mode << 8) | imm8
    if op == 0x3:
        is_oe = rng.randrange(2)
        pmode = rng.choice([0, 1, 2, 3])
        mask = rng.randrange(16)
        val = rng.randrange(16)
        return (0x3 << 12) | (is_oe << 10) | (pmode << 8) | (mask << 4) | val
    if op == 0x5:
        rd = rng.randrange(4)
        csr = rng.randrange(16)
        return (0x5 << 12) | (rd << 10) | (csr << 4)
    if op == 0x6:
        rs = rng.randrange(4)
        imm_en = rng.randrange(2)
        csr = rng.choice([0, 1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 14])
        imm4 = rng.randrange(16)
        return (0x6 << 12) | (rs << 10) | (imm_en << 9) | (csr << 4) | imm4
    if op == 0x8:
        fn = rng.choice([0, 1, 2])
        rd = rng.randrange(4)
        tgt = rng.randrange(4)
        return (0x8 << 12) | (fn << 10) | (rd << 8) | (tgt << 6)
    if op == 0xB:
        return (0xB << 12) | (rng.choice([2, 3]) << 10)
    if op in (0x9, 0xC, 0xD, 0xE, 0xF):
        return (op << 12) | (rng.randrange(8) << 9) | rng.randrange(12)
    return 0xB800  # NOP


def inputs(seed: int, cycles: int):
    rng = random.Random(seed)
    buf: list[dict[str, int]] = []
    half_p = 2  # SCK = clk/4 (max allowed)

    # Idle reset release
    for _ in range(4):
        buf.append({"ui_in": 0x01, "uio_in": 0x00, "ena": 1})

    # Write global PIPE_CFG and IRQ_CTRL
    buf.extend(_spi_txn(1, 0, 0x2, [rng.randrange(0x10000)], half_p, rng.randrange(32), rng.randrange(256)))
    buf.extend(_spi_txn(1, 0, 0x3, [rng.randrange(0x100)], half_p, rng.randrange(32), rng.randrange(256)))
    # Read CHIP_ID
    buf.extend(_spi_txn(0, 0, 0xA, [0x0000, 0x0000], half_p, rng.randrange(32), rng.randrange(256)))

    # Program a lane with random Chronos-16 instructions
    lane = rng.randrange(4)
    prog_len = rng.randint(4, 8)
    prog = [_rand_inst(rng) for _ in range(prog_len)] + [0xB400]  # HALT at end
    buf.extend(_spi_txn(1, 4 + lane, 0x000, prog, half_p, rng.randrange(32), rng.randrange(256)))

    # Configure lane PIN_MAP, DPLL_CFG, PHY_CFG
    pin_map = rng.randrange(0x10000)
    dpll_cfg = (rng.randint(1, 4) << 4) | rng.randrange(16)
    buf.extend(_spi_txn(1, 1, (lane << 10) | 0, [pin_map, rng.randrange(256)], half_p, rng.randrange(32), rng.randrange(256)))
    buf.extend(_spi_txn(1, 1, (lane << 10) | 3, [dpll_cfg, rng.randrange(0x10000)], half_p, rng.randrange(32), rng.randrange(256)))

    # Start the lane
    buf.extend(_spi_txn(1, 0, 0x0, [1 << lane], half_p, rng.randrange(32), rng.randrange(256)))

    # Let it run while toggling external inputs and periodically issuing SPI reads/writes
    while len(buf) < cycles:
        choice = rng.randrange(5)
        if choice == 0:
            buf.extend(_spi_txn(0, 0, rng.choice([0, 2, 3, 4, 8, 9, 10]), [0, 0], half_p, rng.randrange(32), rng.randrange(256)))
        elif choice == 1:
            addr = rng.randrange(16)
            buf.extend(_spi_txn(1, 2, addr, [rng.randrange(0x10000)], half_p, rng.randrange(32), rng.randrange(256)))
        elif choice == 2:
            buf.extend(_spi_txn(1, 0, 0xB, [rng.randrange(16)], half_p, rng.randrange(32), rng.randrange(256)))
        else:
            ui_hi = rng.randrange(32)
            uio_v = rng.randrange(256)
            for _ in range(rng.randint(4, 16)):
                buf.append({"ui_in": (ui_hi << 3) | 1, "uio_in": uio_v, "ena": 1})

    for d in buf[:cycles]:
        yield d
