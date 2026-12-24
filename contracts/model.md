# model

A model of the whole chip `tt_um_chronos`, written from docs/spec.md alone. chip runs it next to the design on the same random inputs, and every difference shows that one of the two misread the specification. So it must never be made from the design, and nobody who writes it gets to see the design.

```python
class Model:
    def reset(self) -> None: ...
    def step(self, given: dict[str, int]) -> dict[str, int | None]: ...

def inputs(seed: int, cycles: int):  # yields dicts for step()
    ...
```

The module that it stands for, only for the names and widths of its pins:

```verilog
module tt_um_chronos (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
```

1. `Model()` and `reset()` bring it into the state that docs/spec.md promises for the end of a reset.
2. `step(given)` is one clock cycle. `given` holds every input but the clock and the reset: `ui_in` (8 bits), `uio_in` (8 bits), `ena` (1 bit).
3. It returns every output: `uo_out` (8 bits), `uio_out` (8 bits), `uio_oe` (8 bits). The values are those that can be seen at the pins at the end of the cycle, just before the rising clock edge, while the given inputs are there. An output that comes from a register therefore shows what the register held before this edge. After that, the state moves on as the edge would move it.
4. Where docs/spec.md leaves a value open, the output is `None`. It is never `None` where the text says what it is.
5. `CYCLES = 1000` at the top of the file says how many cycles one round needs, between 100 and 50000. Take as many as it needs to load the longest program or setting and to see what it does.
6. `inputs(seed, cycles)` yields `cycles` dicts with values for the inputs. The same seed gives the same inputs, and different seeds give different ones. They are inputs that the specification allows, and together the seeds 1 to 16 reach every feature, every mode, every end of a range and the cases where two things happen at once. Purely random bits rarely do; make up sensible sequences with random details. If the chip can be programmed, most rounds load a random program of sensible instructions with random operands, sometimes a cut-off or a nonsensical one, and let it run while the other inputs change. chip also runs it for hours with seeds of any size, so there has to be something new in each.
7. It uses the standard library only, and needs less than a tenth of a second for 1000 cycles.

It belongs to this text of the specification: 97bccceb85.
