The independent, standard-library-only, cycle-exact Python model of `docs/spec.md` (`sw/model.py`) must match `tt_um_chronos` on all `same` rounds, including long runs.

```python
# sw/model.py — Chronos Model, standard library only.
# Model() with reset() and step(given) -> dict of outputs.
# inputs(seed, cycles) generates spec-legal pin sequences.
```

Promise 1: The model remains an independent, standard-library-only, cycle-exact implementation of `docs/spec.md`, including the tx_first_bit launch and all PHY corrections.

Promise 2: Synchronizer timing matches RTL exactly: the ui/uio chains advance at the END of `step()`, host edge detection and `pin_in` sampling use the `ui_s2`/`uio_s2` values from the start of the step, and `cs_n_prev`/`sck_prev` are set from those start-of-step values at step end. No `ui_s2_host` delay register and no step-entry synchronizer advance.

Promise 3: `model.test` (all p1–p63 sections) passes.

Promise 4: `same` (top `tt_um_chronos`, all seeds, long runs) passes with no `uo_out`/`uio_out`/`uio_oe` divergences. Seeds 14, 17 and 19 are green. The remaining divergence is seed 24, cycle 3679: RTL `uo_out` is 0x10, the model says 0x11 (MISO bit 0). At step 3678 the model detects an SCK fall with bit_cnt=1, word_idx=2, cmd_wr=0 and drives miso from tx_shift[14] (tx_shift=0x4774, next_tx_word=0x4774); RTL drives miso=0, so its tx_shift/next_tx_word history differs — the model's next_tx_word capture (sw/model.py:1548-1551) lands on a different edge than RTL's host_csr_rdata capture (rtl/host_if.v:240, on bit_cnt==15). Trace the read-word capture edge in both and align the model, without breaking p49/p50/p56 or p62/p63. Do not change RTL or tests.
