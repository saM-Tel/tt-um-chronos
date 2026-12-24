Python assembler and disassembler (`sw/assembler.py`) for the Chronos-16 instruction set supporting labels, `.equ` constants, `.org`/`.word` directives, all 16 opcodes (`0x0..0xF`), symbolic CSR/event/flag names, and round-trip disassembly.

```python
class AsmError(ValueError):
    """Raised on syntax error, undefined symbol, out-of-range operand, or >512 words."""

CSR_NAMES: dict[str, int]

def assemble(source: str) -> list[int]: ...
def disassemble_word(word: int) -> str: ...
def disassemble(words: list[int]) -> list[str]: ...
def to_hex(words: list[int]) -> str: ...
```

| Symbol | Meaning |
|---|---|
| `AsmError` | Subclass of `ValueError` raised on any assembly error with line number |
| `CSR_NAMES` | Maps `PIN_MAP=0`, `PIN_OUT=1`, `PIN_STAT=2`, `DPLL_CFG=3`, `PHY_CFG=4`, `STUFF_CFG=5`, `PHY_CTRL=6`, `PHY_CTRL_STAT=6`, `MATCH_CFG=7`, `CRC_POLY_LO=8`, `CRC_POLY_HI=9`, `CRC_LO=10`, `CRC_HI=11`, `TX_DATA=12`, `RX_DATA=13`, `DL_REG=14`, `STAMP_REG=15` |
| `assemble(source)` | Assembles Chronos-16 assembly source into a `list[int]` of 16-bit unsigned words (`0..0xFFFF`, max length 512) |
| `disassemble_word(word)` | Disassembles one 16-bit instruction word into canonical assembly syntax |
| `disassemble(words)` | Disassembles a sequence of 16-bit words into a `list[str]` |
| `to_hex(words)` | Formats each word as 4 uppercase hex digits (`f"{w:04X}"`), joined by `\n` |

## Promises

1. Case-insensitive mnemonics, register names (`R0..R3`), and CSR/event/flag names; comments begin with `;` or `#`; labels end with `:` (standalone or prefixing an instruction); `.equ NAME, EXPR` defines integer constants supporting decimal, `0x` hex, `0b` binary, and `+`, `-`, `|`, `&`, `^`, `<<`, `>>`, `~` with parentheses; `.word EXPR` emits a raw 16-bit word; `.org EXPR` pads forward with `NOP` (`0xB800`, error if moving backward or >512).
2. Exact 16-bit encodings for all 16 opcodes (`0x0..0xF`):
   - `0x0` ALU `{4'h0, rd[11:10], rs[9:8], fn[7:4], imm4[3:0]}`: `MOV/ADD/SUB/AND/OR/XOR/NOT/CMP Rd, Rs` (`fn=0..7, imm4=0`); `SHL/SHR Rd, imm4` (`fn=8/9, imm4=1..15, rs=0`) and `SHL/SHR Rd, Rs` (`imm4=0`); `ADDI/SUBI/ANDI/ORI Rd, imm4` (`fn=A..D, rs=0`); `CRCSTEP Rs` (`fn=E, rd=0, imm4=0`); `BSWAP Rd, Rs` (`fn=F, imm4=0`); `BITREV Rd, Rs` (`fn=F, imm4=1`).
   - `0x1` LDI `{4'h1, rd[11:10], hi[9:8], imm8[7:0]}`: `LDI Rd, imm8` (`hi=0`), `LDIH Rd, imm8` (`hi=1`), `LDIN Rd, imm8` (`hi=2`), `ADDI8 Rd, imm8` (`hi=3`). Pseudo-op `LI Rd, imm16`: emits 1 word `LDI` if `0<=v<=0xFF`, `LDIN` if `0xFF00<=v<=0xFFFF`, else 2 words (`LDI Rd, v&0xFF` then `LDIH Rd, (v>>8)&0xFF`).
   - `0x2` TIME/DL `{4'h2, rd[11:10], mode[9:8], imm8[7:0]}`: `TIME Rd` (`mode=0, imm8=0`); `SETDL Rd` (`mode=1, imm8=0`) or `SETDL #imm8` (`mode=1, rd=0, imm8=1..255`); `ADDDL Rd` (`mode=2, imm8=0`) or `ADDDL #imm8` (`mode=2, rd=0, imm8=1..255`); `WAITDL` (`mode=3, rd=0`), `SYNCDL` (`mode=3, rd=1`), `SUBDL` (`mode=3, rd=2`), `GETSTAMP` (`mode=3, rd=3`).
   - `0x3` PIN `{4'h3, at_dl[11], is_oe[10], pmode[9:8], mask[7:4], val[3:0]}`: `PIN`/`PIN.AT mask, val` (`is_oe=0, pmode=0`), `PINOD`/`PINOD.AT mask, val` (`is_oe=1, pmode=0`), `PINOE`/`PINOE.AT mask, val` (`is_oe=0, pmode=1`), `PINBIT`/`PINBIT.AT`/`PINBIT.SHR`/`PINBIT.AT.SHR`/`PINBITOD`/`PINBITOD.AT`/`PINBITOD.SHR`/`PINBITOD.AT.SHR Rd` (`pmode=2, val=rd, mask=1 if .SHR else 0`), `PINRD`/`PINRD.AT Rd, mask` (`pmode=3, is_oe=0, val=rd`).
   - `0x4` WAIT_EV `{4'h4, to_en[11], pol[10:9], src[8:5], opt[4:0]}`: `WAITEV src, pol [, opt [, TO]]` (alias `WAIT_EV`); accepts integer `src` `0..15` or names (`P0=0, P1=1, P2=2, P3=3, SE0=4, RX=5, TXNF=6, TXIDLE=7, SYNC=8, CERR=9, SERR=10, TRIG=11, RXEOF=12`), `pol` `0..3` or (`LOW=0, HIGH=1, RISE=2, FALL=3`), `opt` `0..31` (default `0`), optional `TO` keyword sets `to_en=1` (also `WAITEV.TO` alias sets `to_en=1`).
   - `0x5` `CSRR Rd, csr`: `{4'h5, rd[11:10], 2'b00, csr[7:4], 4'b0000}`.
   - `0x6` `CSRW csr, Rs` (`imm_en=0, imm4=0`) or `CSRW csr, #imm4` (`imm_en=1, rs=0`): `{4'h6, rs[11:10], imm_en[9], 1'b0, csr[7:4], imm4[3:0]}`.
   - `0x7` `PKTLD Rd, [Ra]` (`is_wr=0, inc=0`), `PKTLD Rd, [Ra]+` (`is_wr=0, inc=1`), `PKTST [Ra], Rs` (`is_wr=1, inc=0`), `PKTST [Ra]+, Rs` (`is_wr=1, inc=1`): `{4'h7, is_wr[11], inc[10], rd_or_rs[9:8], ra[7:6], 6'b0}`.
   - `0x8` `{4'h8, fn[11:10], rd[9:8], tgt[7:6], imm6[5:0]}`: `PUSH Rs [, BLOCK]` (`fn=0, imm6=1 if BLOCK else 0`), `POP Rd [, BLOCK]` (`fn=1, imm6=1 if BLOCK else 0`), `TRIG tgt [, IRQ] [, NO_TRIG]` (`fn=2, imm6=(1 if IRQ else 0)|(2 if NO_TRIG else 0)`), `SEND tgt, Rs [, BLOCK]` (`fn=3, imm6=1 if BLOCK else 0`).
   - `0x9` `JMP target` (`0..511`), `0xA` `CALL target` (`0..511`), `0xB` `RET` (`0xB000`), `HALT` (`0xB400`), `NOP` (`0xB800`), `IRQ` (`0xBC00`).
   - `0xC` `BZ/BNZ/BC/BNC/BN/BNN/BRX/BTX target` (`cond=0..7`; for a label, `off9 = (target_pc - cur_pc) & 0x1FF`; for an integer offset, `off9 = val & 0x1FF`).
   - `0xD` `DJNZ Rd, target` (`{4'hD, rd[11:10], 1'b0, target[8:0]}`).
   - `0xE` `BPIN pin, pol, target` (`pin` `0..3` or `P0..P3`, `pol` `0..1`, `{4'hE, pin[11:10], pol[9], target[8:0]}`).
   - `0xF` `BSTAT flag, target` (`flag` `0..7` or `LATE=0, SYNC=1, CERR=2, SERR=3, SE0=4, TXB=5, DL=6, TRIG=7`, `{4'hF, flag[11:9], target[8:0]}`).
3. Forward and backward label resolution works across two passes (accounting accurately for 1-word vs 2-word `LI` expansion before computing label addresses).
4. `disassemble(words)` round-trips cleanly: for every valid canonical Chronos-16 instruction word `w` assembled by `assemble()`, `assemble("\n".join(disassemble(words))) == words`.
5. Raises `AsmError` on unknown mnemonics, duplicate labels, undefined labels, out-of-range immediates or target addresses (`>511`), or programs exceeding 512 words.
