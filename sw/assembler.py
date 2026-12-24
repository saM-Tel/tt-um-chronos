"""Chronos-16 Assembler and Disassembler."""

from __future__ import annotations

import re
from typing import Dict, List, Optional, Tuple


class AsmError(ValueError):
    """Raised on syntax error, undefined symbol, out-of-range operand, or >512 words."""


CSR_NAMES: dict[str, int] = {
    "PIN_MAP": 0,
    "PIN_OUT": 1,
    "PIN_STAT": 2,
    "DPLL_CFG": 3,
    "PHY_CFG": 4,
    "STUFF_CFG": 5,
    "PHY_CTRL": 6,
    "PHY_CTRL_STAT": 6,
    "MATCH_CFG": 7,
    "CRC_POLY_LO": 8,
    "CRC_POLY_HI": 9,
    "CRC_LO": 10,
    "CRC_HI": 11,
    "TX_DATA": 12,
    "RX_DATA": 13,
    "DL_REG": 14,
    "STAMP_REG": 15,
}

_CSR_REV: Dict[int, str] = {
    0: "PIN_MAP",
    1: "PIN_OUT",
    2: "PIN_STAT",
    3: "DPLL_CFG",
    4: "PHY_CFG",
    5: "STUFF_CFG",
    6: "PHY_CTRL_STAT",
    7: "MATCH_CFG",
    8: "CRC_POLY_LO",
    9: "CRC_POLY_HI",
    10: "CRC_LO",
    11: "CRC_HI",
    12: "TX_DATA",
    13: "RX_DATA",
    14: "DL_REG",
    15: "STAMP_REG",
}

EVENT_NAMES: dict[str, int] = {
    "P0": 0,
    "P1": 1,
    "P2": 2,
    "P3": 3,
    "SE0": 4,
    "RX": 5,
    "TXNF": 6,
    "TXIDLE": 7,
    "SYNC": 8,
    "CERR": 9,
    "SERR": 10,
    "TRIG": 11,
    "RXEOF": 12,
}

_EVENT_REV: Dict[int, str] = {v: k for k, v in EVENT_NAMES.items()}

POL_NAMES: dict[str, int] = {
    "LOW": 0,
    "HIGH": 1,
    "RISE": 2,
    "FALL": 3,
}

_POL_REV: Dict[int, str] = {v: k for k, v in POL_NAMES.items()}

FLAG_NAMES: dict[str, int] = {
    "LATE": 0,
    "SYNC": 1,
    "CERR": 2,
    "SERR": 3,
    "SE0": 4,
    "TXB": 5,
    "DL": 6,
    "TRIG": 7,
}

_FLAG_REV: Dict[int, str] = {v: k for k, v in FLAG_NAMES.items()}

_PIN_NAMES: dict[str, int] = {"P0": 0, "P1": 1, "P2": 2, "P3": 3}

_ALU_FN: dict[str, int] = {
    "MOV": 0,
    "ADD": 1,
    "SUB": 2,
    "AND": 3,
    "OR": 4,
    "XOR": 5,
    "NOT": 6,
    "CMP": 7,
    "SHL": 8,
    "SHR": 9,
    "ADDI": 10,
    "SUBI": 11,
    "ANDI": 12,
    "ORI": 13,
    "CRCSTEP": 14,
}

_ALU_REV: Dict[int, str] = {
    0: "MOV",
    1: "ADD",
    2: "SUB",
    3: "AND",
    4: "OR",
    5: "XOR",
    6: "NOT",
    7: "CMP",
    8: "SHL",
    9: "SHR",
    10: "ADDI",
    11: "SUBI",
    12: "ANDI",
    13: "ORI",
}

_BRANCH_COND: dict[str, int] = {
    "BZ": 0,
    "BNZ": 1,
    "BC": 2,
    "BNC": 3,
    "BN": 4,
    "BNN": 5,
    "BRX": 6,
    "BTX": 7,
}

_BRANCH_REV: Dict[int, str] = {v: k for k, v in _BRANCH_COND.items()}

_LDI_MAP: dict[str, int] = {
    "LDI": 0,
    "LDIH": 1,
    "LDIN": 2,
    "ADDI8": 3,
}

_LDI_REV: Dict[int, str] = {v: k for k, v in _LDI_MAP.items()}

_SYS_MAP: dict[str, int] = {
    "RET": 0xB000,
    "HALT": 0xB400,
    "NOP": 0xB800,
    "IRQ": 0xBC00,
}

_SYS_REV: Dict[int, str] = {v: k for k, v in _SYS_MAP.items()}

_PIN_MNEM_MAP = {
    "PIN": (0, 0, 0),
    "PIN.AT": (1, 0, 0),
    "PINOD": (0, 1, 0),
    "PINOD.AT": (1, 1, 0),
    "PINOE": (0, 0, 1),
    "PINOE.AT": (1, 0, 1),
    "PINBIT": (0, 0, 2),
    "PINBIT.AT": (1, 0, 2),
    "PINBIT.SHR": (0, 0, 2),
    "PINBIT.AT.SHR": (1, 0, 2),
    "PINBITOD": (0, 1, 2),
    "PINBITOD.AT": (1, 1, 2),
    "PINBITOD.SHR": (0, 1, 2),
    "PINBITOD.AT.SHR": (1, 1, 2),
    "PINRD": (0, 0, 3),
    "PINRD.AT": (1, 0, 3),
}

_TOKEN_RE = re.compile(
    r"\s*(?:"
    r"(?P<NUM>0[xX][0-9a-fA-F]+|0[bB][01]+|\d+)"
    r"|(?P<IDENT>[A-Za-z_][A-Za-z0-9_]*)"
    r"|(?P<OP><<|>>|[+\-|&^~()])"
    r")"
)


def _tokenize_expr(expr: str, lineno: int) -> List[Tuple[str, str]]:
    tokens: List[Tuple[str, str]] = []
    pos = 0
    n = len(expr)
    while pos < n:
        if expr[pos].isspace():
            pos += 1
            continue
        m = _TOKEN_RE.match(expr, pos)
        if not m or m.end() == pos:
            raise AsmError(f"Line {lineno}: invalid character in expression: {expr[pos:]!r}")
        if m.group("NUM") is not None:
            tokens.append(("NUM", m.group("NUM")))
        elif m.group("IDENT") is not None:
            tokens.append(("IDENT", m.group("IDENT")))
        else:
            tokens.append(("OP", m.group("OP")))
        pos = m.end()
    return tokens


class _ExprParser:
    def __init__(self, tokens: List[Tuple[str, str]], symbols: Dict[str, int], lineno: int):
        self.tokens = tokens
        self.symbols = symbols
        self.lineno = lineno
        self.pos = 0

    def peek(self) -> Optional[Tuple[str, str]]:
        if self.pos < len(self.tokens):
            return self.tokens[self.pos]
        return None

    def consume(self) -> Tuple[str, str]:
        tok = self.tokens[self.pos]
        self.pos += 1
        return tok

    def parse(self) -> int:
        if not self.tokens:
            raise AsmError(f"Line {self.lineno}: empty expression")
        val = self._parse_or()
        if self.pos < len(self.tokens):
            raise AsmError(f"Line {self.lineno}: unexpected token {self.tokens[self.pos][1]!r} in expression")
        return val

    def _parse_or(self) -> int:
        val = self._parse_xor()
        while (t := self.peek()) is not None and t == ("OP", "|"):
            self.consume()
            val |= self._parse_xor()
        return val

    def _parse_xor(self) -> int:
        val = self._parse_and()
        while (t := self.peek()) is not None and t == ("OP", "^"):
            self.consume()
            val ^= self._parse_and()
        return val

    def _parse_and(self) -> int:
        val = self._parse_shift()
        while (t := self.peek()) is not None and t == ("OP", "&"):
            self.consume()
            val &= self._parse_shift()
        return val

    def _parse_shift(self) -> int:
        val = self._parse_add()
        while (t := self.peek()) is not None and t[0] == "OP" and t[1] in ("<<", ">>"):
            op = self.consume()[1]
            rhs = self._parse_add()
            if rhs < 0:
                raise AsmError(f"Line {self.lineno}: negative shift count {rhs}")
            val = (val << rhs) if op == "<<" else (val >> rhs)
        return val

    def _parse_add(self) -> int:
        val = self._parse_unary()
        while (t := self.peek()) is not None and t[0] == "OP" and t[1] in ("+", "-"):
            op = self.consume()[1]
            rhs = self._parse_unary()
            val = (val + rhs) if op == "+" else (val - rhs)
        return val

    def _parse_unary(self) -> int:
        t = self.peek()
        if t is None:
            raise AsmError(f"Line {self.lineno}: unexpected end of expression")
        if t == ("OP", "+"):
            self.consume()
            return +self._parse_unary()
        if t == ("OP", "-"):
            self.consume()
            return -self._parse_unary()
        if t == ("OP", "~"):
            self.consume()
            return ~self._parse_unary()
        return self._parse_primary()

    def _parse_primary(self) -> int:
        t = self.peek()
        if t is None:
            raise AsmError(f"Line {self.lineno}: unexpected end of expression")
        kind, text = t
        if kind == "NUM":
            self.consume()
            return int(text, 0)
        if kind == "IDENT":
            self.consume()
            upper = text.upper()
            if upper in self.symbols:
                return self.symbols[upper]
            raise AsmError(f"Line {self.lineno}: undefined symbol {text!r}")
        if kind == "OP" and text == "(":
            self.consume()
            val = self._parse_or()
            if self.peek() != ("OP", ")"):
                raise AsmError(f"Line {self.lineno}: missing closing parenthesis")
            self.consume()
            return val
        raise AsmError(f"Line {self.lineno}: unexpected token {text!r} in expression")


def _eval_expr(expr: str, symbols: Dict[str, int], lineno: int) -> int:
    tokens = _tokenize_expr(expr.strip(), lineno)
    return _ExprParser(tokens, symbols, lineno).parse()


def _strip_comment(line: str) -> str:
    in_comment = False
    for i, ch in enumerate(line):
        if ch in (";", "#"):
            return line[:i]
    return line


def _split_operands(rest: str) -> List[str]:
    rest = rest.strip()
    if not rest:
        return []
    return [part.strip() for part in rest.split(",")]


def _parse_reg(token: str, lineno: int) -> int:
    t = token.strip().upper()
    if t in ("R0", "R1", "R2", "R3"):
        return int(t[1])
    raise AsmError(f"Line {lineno}: expected register R0..R3, got {token!r}")


def _is_reg(token: str) -> bool:
    return token.strip().upper() in ("R0", "R1", "R2", "R3")


def _parse_imm(token: str, symbols: Dict[str, int], lineno: int, lo: int, hi: int, name: str = "immediate") -> int:
    t = token.strip()
    if t.startswith("#"):
        t = t[1:].strip()
    val = _eval_expr(t, symbols, lineno)
    if val < lo or val > hi:
        raise AsmError(f"Line {lineno}: {name} {val} out of range [{lo}, {hi}]")
    return val


def _parse_named_or_int(
    token: str,
    names: Dict[str, int],
    symbols: Dict[str, int],
    lineno: int,
    lo: int,
    hi: int,
    what: str,
) -> int:
    t = token.strip()
    if t.startswith("#"):
        t = t[1:].strip()
    up = t.upper()
    if up in names:
        return names[up]
    val = _eval_expr(t, symbols, lineno)
    if val < lo or val > hi:
        raise AsmError(f"Line {lineno}: {what} {val} out of range [{lo}, {hi}]")
    return val


def _parse_bracket_reg(token: str, lineno: int) -> Tuple[int, int]:
    t = token.strip()
    inc = 0
    if t.endswith("+"):
        inc = 1
        t = t[:-1].strip()
    if not (t.startswith("[") and t.endswith("]")):
        raise AsmError(f"Line {lineno}: expected [Ra] or [Ra]+, got {token!r}")
    inner = t[1:-1].strip()
    ra = _parse_reg(inner, lineno)
    return ra, inc


def _split_line(raw_line: str, lineno: int) -> Tuple[List[str], Optional[str]]:
    # Strip comments carefully: '#' can appear as immediate prefix!
    # Contract says: "comments begin with ; or #"
    # However, SETDL #imm8, ADDDL #imm8, CSRW csr, #imm4 use # for immediates.
    # Handle '#' as a comment only at start of line (after whitespace) or preceded by whitespace
    # when not followed by a digit/identifier? Better: in assembly, if a line has #imm, we only
    # want '#' to start a comment when it is preceded by start-of-line or whitespace? No, in
    # "SETDL #5", '#' IS preceded by whitespace! So distinguish:
    # '#' starts a comment if it is NOT immediately part of an immediate token like '#5', '#0x10', '#0b10', '#SYM'.
    # If '#' is followed by space, another '#', end of line, or comment text (Wait: "# comment" vs "#5"):
    # Check: if '#' is at index 0 (ignoring leading whitespace) or preceded by whitespace AND
    # (at EOL, or followed by whitespace, or followed by '#'), it's a comment!
    # Wait: what about "NOP #comment"? If preceded by a mnemonic/operand without comma, e.g.
    # "HALT #done", that's a comment. In SETDL #imm, ADDDL #imm, CSRW csr, #imm, it's always the
    # mnemonic SETDL/ADDDL or after a comma for CSRW.
    # Let's check for ';' first (always a comment).
    line = raw_line
    semi = line.find(";")
    if semi != -1:
        line = line[:semi]

    # For '#':
    hash_pos = line.find("#")
    if hash_pos != -1:
        prefix = line[:hash_pos].strip()
        after = line[hash_pos + 1 :]
        if not prefix:
            line = ""
        else:
            # Check if this '#' is an immediate prefix in SETDL #imm, ADDDL #imm, CSRW csr, #imm
            # Remove any label prefix for checking
            chk = prefix
            if ":" in chk:
                chk = chk.split(":", 1)[1].strip()
            chk_upper = chk.upper()
            is_imm_ctx = (
                chk_upper in ("SETDL", "ADDDL")
                or (chk_upper.startswith("CSRW ") and chk_upper.endswith(","))
            )
            if not is_imm_ctx:
                line = line[:hash_pos]

    line = line.strip()
    if not line:
        return [], None

    labels: List[str] = []
    while True:
        # Match label at start of line
        m = re.match(r"^([A-Za-z_][A-Za-z0-9_]*)\s*:\s*", line)
        if m:
            labels.append(m.group(1).upper())
            line = line[m.end() :]
        else:
            break

    return labels, (line.strip() if line.strip() else None)


def _encode_instruction(
    mnem: str,
    operands: List[str],
    pc: int,
    symbols: Dict[str, int],
    labels: Dict[str, int],
    lineno: int,
) -> List[int]:
    m = mnem.upper()

    # Pseudo-op LI Rd, imm16
    if m == "LI":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: LI expects 2 operands")
        rd = _parse_reg(operands[0], lineno)
        val = _eval_expr(operands[1], symbols, lineno)
        if val < -32768 or val > 0xFFFF:
            raise AsmError(f"Line {lineno}: LI value {val} out of 16-bit range")
        v = val & 0xFFFF
        if 0 <= v <= 0xFF:
            return [(0x1 << 12) | (rd << 10) | (0 << 8) | v]
        if 0xFF00 <= v <= 0xFFFF:
            return [(0x1 << 12) | (rd << 10) | (2 << 8) | (v & 0xFF)]
        return [
            (0x1 << 12) | (rd << 10) | (0 << 8) | (v & 0xFF),
            (0x1 << 12) | (rd << 10) | (1 << 8) | ((v >> 8) & 0xFF),
        ]

    # 0x0 ALU
    if m in ("MOV", "ADD", "SUB", "AND", "OR", "XOR", "NOT", "CMP"):
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: {m} expects 2 operands")
        rd = _parse_reg(operands[0], lineno)
        rs = _parse_reg(operands[1], lineno)
        fn = _ALU_FN[m]
        return [(0x0 << 12) | (rd << 10) | (rs << 8) | (fn << 4)]

    if m in ("SHL", "SHR"):
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: {m} expects 2 operands")
        rd = _parse_reg(operands[0], lineno)
        fn = _ALU_FN[m]
        if _is_reg(operands[1]):
            rs = _parse_reg(operands[1], lineno)
            return [(0x0 << 12) | (rd << 10) | (rs << 8) | (fn << 4)]
        imm4 = _parse_imm(operands[1], symbols, lineno, 1, 15, "shift immediate")
        return [(0x0 << 12) | (rd << 10) | (fn << 4) | imm4]

    if m in ("ADDI", "SUBI", "ANDI", "ORI"):
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: {m} expects 2 operands")
        rd = _parse_reg(operands[0], lineno)
        imm4 = _parse_imm(operands[1], symbols, lineno, 0, 15, "imm4")
        fn = _ALU_FN[m]
        return [(0x0 << 12) | (rd << 10) | (fn << 4) | imm4]

    if m == "CRCSTEP":
        if len(operands) != 1:
            raise AsmError(f"Line {lineno}: CRCSTEP expects 1 operand")
        rs = _parse_reg(operands[0], lineno)
        return [(0x0 << 12) | (rs << 8) | (0xE << 4)]

    if m == "BSWAP":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: BSWAP expects 2 operands")
        rd = _parse_reg(operands[0], lineno)
        rs = _parse_reg(operands[1], lineno)
        return [(0x0 << 12) | (rd << 10) | (rs << 8) | (0xF << 4) | 0]

    if m == "BITREV":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: BITREV expects 2 operands")
        rd = _parse_reg(operands[0], lineno)
        rs = _parse_reg(operands[1], lineno)
        return [(0x0 << 12) | (rd << 10) | (rs << 8) | (0xF << 4) | 1]

    # 0x1 LDI
    if m in _LDI_MAP:
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: {m} expects 2 operands")
        rd = _parse_reg(operands[0], lineno)
        imm8 = _parse_imm(operands[1], symbols, lineno, 0, 255, "imm8")
        hi = _LDI_MAP[m]
        return [(0x1 << 12) | (rd << 10) | (hi << 8) | imm8]

    # 0x2 TIME/DL
    if m == "TIME":
        if len(operands) != 1:
            raise AsmError(f"Line {lineno}: TIME expects 1 operand")
        rd = _parse_reg(operands[0], lineno)
        return [(0x2 << 12) | (rd << 10) | (0 << 8)]

    if m in ("SETDL", "ADDDL"):
        if len(operands) != 1:
            raise AsmError(f"Line {lineno}: {m} expects 1 operand")
        mode = 1 if m == "SETDL" else 2
        if _is_reg(operands[0]):
            rd = _parse_reg(operands[0], lineno)
            return [(0x2 << 12) | (rd << 10) | (mode << 8)]
        imm8 = _parse_imm(operands[0], symbols, lineno, 1, 255, "imm8")
        return [(0x2 << 12) | (0 << 10) | (mode << 8) | imm8]

    if m == "WAITDL":
        if operands:
            raise AsmError(f"Line {lineno}: WAITDL takes no operands")
        return [(0x2 << 12) | (0 << 10) | (3 << 8)]
    if m == "SYNCDL":
        if operands:
            raise AsmError(f"Line {lineno}: SYNCDL takes no operands")
        return [(0x2 << 12) | (1 << 10) | (3 << 8)]
    if m == "SUBDL":
        if operands:
            raise AsmError(f"Line {lineno}: SUBDL takes no operands")
        return [(0x2 << 12) | (2 << 10) | (3 << 8)]
    if m == "GETSTAMP":
        if operands:
            raise AsmError(f"Line {lineno}: GETSTAMP takes no operands")
        return [(0x2 << 12) | (3 << 10) | (3 << 8)]

    # 0x3 PIN
    if m in _PIN_MNEM_MAP:
        at_dl, is_oe, pmode = _PIN_MNEM_MAP[m]
        if pmode in (0, 1):
            if len(operands) != 2:
                raise AsmError(f"Line {lineno}: {m} expects 2 operands (mask, val)")
            mask = _parse_imm(operands[0], symbols, lineno, 0, 15, "mask")
            val = _parse_imm(operands[1], symbols, lineno, 0, 15, "val")
            return [(0x3 << 12) | (at_dl << 11) | (is_oe << 10) | (pmode << 8) | (mask << 4) | val]
        if pmode == 2:
            if len(operands) != 1:
                raise AsmError(f"Line {lineno}: {m} expects 1 operand (Rd)")
            rd = _parse_reg(operands[0], lineno)
            mask = 1 if ".SHR" in m else 0
            return [(0x3 << 12) | (at_dl << 11) | (is_oe << 10) | (2 << 8) | (mask << 4) | rd]
        if pmode == 3:
            if len(operands) != 2:
                raise AsmError(f"Line {lineno}: {m} expects 2 operands (Rd, mask)")
            rd = _parse_reg(operands[0], lineno)
            mask = _parse_imm(operands[1], symbols, lineno, 0, 15, "mask")
            return [(0x3 << 12) | (at_dl << 11) | (0 << 10) | (3 << 8) | (mask << 4) | rd]

    # 0x4 WAIT_EV
    if m in ("WAITEV", "WAIT_EV", "WAITEV.TO", "WAIT_EV.TO"):
        if len(operands) < 2 or len(operands) > 4:
            raise AsmError(f"Line {lineno}: {m} expects 2 to 4 operands")
        to_en = 1 if m.endswith(".TO") else 0
        src = _parse_named_or_int(operands[0], EVENT_NAMES, symbols, lineno, 0, 15, "event source")
        pol = _parse_named_or_int(operands[1], POL_NAMES, symbols, lineno, 0, 3, "polarity")
        opt = 0
        if len(operands) >= 3:
            op2 = operands[2].strip().upper()
            if op2 == "TO":
                if len(operands) > 3:
                    raise AsmError(f"Line {lineno}: unexpected operand after TO")
                to_en = 1
            else:
                opt = _parse_imm(operands[2], symbols, lineno, 0, 31, "opt")
        if len(operands) == 4:
            if operands[3].strip().upper() != "TO":
                raise AsmError(f"Line {lineno}: expected TO as 4th operand, got {operands[3]!r}")
            to_en = 1
        return [(0x4 << 12) | (to_en << 11) | (pol << 9) | (src << 5) | opt]

    # 0x5 CSRR
    if m == "CSRR":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: CSRR expects 2 operands (Rd, csr)")
        rd = _parse_reg(operands[0], lineno)
        csr = _parse_named_or_int(operands[1], CSR_NAMES, symbols, lineno, 0, 15, "CSR")
        return [(0x5 << 12) | (rd << 10) | (csr << 4)]

    # 0x6 CSRW
    if m == "CSRW":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: CSRW expects 2 operands (csr, Rs|#imm4)")
        csr = _parse_named_or_int(operands[0], CSR_NAMES, symbols, lineno, 0, 15, "CSR")
        if _is_reg(operands[1]):
            rs = _parse_reg(operands[1], lineno)
            return [(0x6 << 12) | (rs << 10) | (0 << 9) | (csr << 4)]
        imm4 = _parse_imm(operands[1], symbols, lineno, 0, 15, "imm4")
        return [(0x6 << 12) | (1 << 9) | (csr << 4) | imm4]

    # 0x7 PKTLD / PKTST
    if m == "PKTLD":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: PKTLD expects 2 operands (Rd, [Ra][+])")
        rd = _parse_reg(operands[0], lineno)
        ra, inc = _parse_bracket_reg(operands[1], lineno)
        return [(0x7 << 12) | (0 << 11) | (inc << 10) | (rd << 8) | (ra << 6)]

    if m == "PKTST":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: PKTST expects 2 operands ([Ra][+], Rs)")
        ra, inc = _parse_bracket_reg(operands[0], lineno)
        rs = _parse_reg(operands[1], lineno)
        return [(0x7 << 12) | (1 << 11) | (inc << 10) | (rs << 8) | (ra << 6)]

    # 0x8 PUSH / POP / TRIG / SEND
    if m in ("PUSH", "POP"):
        if len(operands) < 1 or len(operands) > 2:
            raise AsmError(f"Line {lineno}: {m} expects 1 or 2 operands")
        reg = _parse_reg(operands[0], lineno)
        imm6 = 0
        if len(operands) == 2:
            if operands[1].strip().upper() != "BLOCK":
                raise AsmError(f"Line {lineno}: expected BLOCK, got {operands[1]!r}")
            imm6 = 1
        fn = 0 if m == "PUSH" else 1
        return [(0x8 << 12) | (fn << 10) | (reg << 8) | imm6]

    if m == "TRIG":
        if len(operands) < 1 or len(operands) > 3:
            raise AsmError(f"Line {lineno}: TRIG expects 1 to 3 operands")
        tgt = _parse_imm(operands[0], symbols, lineno, 0, 3, "target lane")
        imm6 = 0
        for kw in operands[1:]:
            k = kw.strip().upper()
            if k == "IRQ":
                imm6 |= 1
            elif k == "NO_TRIG":
                imm6 |= 2
            else:
                raise AsmError(f"Line {lineno}: unknown TRIG option {kw!r}")
        return [(0x8 << 12) | (2 << 10) | (tgt << 6) | imm6]

    if m == "SEND":
        if len(operands) < 2 or len(operands) > 3:
            raise AsmError(f"Line {lineno}: SEND expects 2 or 3 operands")
        tgt = _parse_imm(operands[0], symbols, lineno, 0, 3, "target lane")
        rs = _parse_reg(operands[1], lineno)
        imm6 = 0
        if len(operands) == 3:
            if operands[2].strip().upper() != "BLOCK":
                raise AsmError(f"Line {lineno}: expected BLOCK, got {operands[2]!r}")
            imm6 = 1
        return [(0x8 << 12) | (3 << 10) | (rs << 8) | (tgt << 6) | imm6]

    # 0x9 JMP / 0xA CALL
    if m in ("JMP", "CALL"):
        if len(operands) != 1:
            raise AsmError(f"Line {lineno}: {m} expects 1 operand")
        tgt = _parse_imm(operands[0], symbols, lineno, 0, 511, "target address")
        op = 0x9 if m == "JMP" else 0xA
        return [(op << 12) | tgt]

    # 0xB SYS
    if m in _SYS_MAP:
        if operands:
            raise AsmError(f"Line {lineno}: {m} takes no operands")
        return [_SYS_MAP[m]]

    # 0xC Branch
    if m in _BRANCH_COND:
        if len(operands) != 1:
            raise AsmError(f"Line {lineno}: {m} expects 1 operand")
        cond = _BRANCH_COND[m]
        op_tok = operands[0].strip()
        if op_tok.upper() in labels:
            target_pc = labels[op_tok.upper()]
            off9 = (target_pc - pc) & 0x1FF
        else:
            val = _eval_expr(op_tok, symbols, lineno)
            off9 = val & 0x1FF
        return [(0xC << 12) | (cond << 9) | off9]

    # 0xD DJNZ
    if m == "DJNZ":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: DJNZ expects 2 operands (Rd, target)")
        rd = _parse_reg(operands[0], lineno)
        tgt = _parse_imm(operands[1], symbols, lineno, 0, 511, "target address")
        return [(0xD << 12) | (rd << 10) | tgt]

    # 0xE BPIN
    if m == "BPIN":
        if len(operands) != 3:
            raise AsmError(f"Line {lineno}: BPIN expects 3 operands (pin, pol, target)")
        pin = _parse_named_or_int(operands[0], _PIN_NAMES, symbols, lineno, 0, 3, "pin")
        pol = _parse_imm(operands[1], symbols, lineno, 0, 1, "polarity")
        tgt = _parse_imm(operands[2], symbols, lineno, 0, 511, "target address")
        return [(0xE << 12) | (pin << 10) | (pol << 9) | tgt]

    # 0xF BSTAT
    if m == "BSTAT":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: BSTAT expects 2 operands (flag, target)")
        flag = _parse_named_or_int(operands[0], FLAG_NAMES, symbols, lineno, 0, 7, "flag")
        tgt = _parse_imm(operands[1], symbols, lineno, 0, 511, "target address")
        return [(0xF << 12) | (flag << 9) | tgt]

    raise AsmError(f"Line {lineno}: unknown mnemonic {mnem!r}")


def _instruction_size(mnem: str, operands: List[str], symbols: Dict[str, int], lineno: int) -> int:
    m = mnem.upper()
    if m == "LI":
        if len(operands) != 2:
            raise AsmError(f"Line {lineno}: LI expects 2 operands")
        _parse_reg(operands[0], lineno)
        val = _eval_expr(operands[1], symbols, lineno)
        if val < -32768 or val > 0xFFFF:
            raise AsmError(f"Line {lineno}: LI value {val} out of 16-bit range")
        v = val & 0xFFFF
        if 0 <= v <= 0xFF or 0xFF00 <= v <= 0xFFFF:
            return 1
        return 2
    return 1


def assemble(source: str) -> list[int]:
    """Assemble Chronos-16 source text into a list of 16-bit unsigned words."""
    equs: Dict[str, int] = {}
    parsed_lines: List[Tuple[int, List[str], Optional[str], List[str]]] = []

    # Pre-pass: strip comments, collect labels, evaluate .equ immediately
    for lineno, raw in enumerate(source.splitlines(), start=1):
        line_labels, rest = _split_line(raw, lineno)
        if rest is None:
            if line_labels:
                parsed_lines.append((lineno, line_labels, None, []))
            continue
        parts = rest.split(None, 1)
        mnem = parts[0]
        op_str = parts[1] if len(parts) > 1 else ""
        operands = _split_operands(op_str)
        if mnem.upper() == ".EQU":
            if line_labels:
                raise AsmError(f"Line {lineno}: label not allowed on .equ directive")
            if len(operands) != 2:
                raise AsmError(f"Line {lineno}: .equ expects NAME, EXPR")
            name = operands[0].strip().upper()
            if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", name):
                raise AsmError(f"Line {lineno}: invalid .equ name {operands[0]!r}")
            equs[name] = _eval_expr(operands[1], equs, lineno)
            continue
        parsed_lines.append((lineno, line_labels, mnem, operands))

    # Pass 1: resolve label addresses (accounting for .org and 1/2-word LI)
    labels: Dict[str, int] = {}
    pc = 0
    for lineno, line_labels, mnem, operands in parsed_lines:
        for lbl in line_labels:
            if lbl in labels:
                raise AsmError(f"Line {lineno}: duplicate label {lbl!r}")
            labels[lbl] = pc
        if mnem is None:
            continue
        m_up = mnem.upper()
        if m_up == ".ORG":
            if len(operands) != 1:
                raise AsmError(f"Line {lineno}: .org expects 1 operand")
            new_pc = _eval_expr(operands[0], {**equs, **labels}, lineno)
            if new_pc < pc:
                raise AsmError(f"Line {lineno}: .org {new_pc} moves backward from {pc}")
            if new_pc > 512:
                raise AsmError(f"Line {lineno}: .org {new_pc} exceeds 512 words")
            pc = new_pc
        elif m_up == ".WORD":
            pc += len(operands) if operands else 1
        else:
            pc += _instruction_size(mnem, operands, {**equs, **labels}, lineno)
        if pc > 512:
            raise AsmError(f"Line {lineno}: program exceeds 512 words")

    # Pass 2: emit machine code
    symbols: Dict[str, int] = {**equs, **labels}
    words: List[int] = []
    for lineno, _line_labels, mnem, operands in parsed_lines:
        if mnem is None:
            continue
        m_up = mnem.upper()
        cur_pc = len(words)
        if m_up == ".ORG":
            new_pc = _eval_expr(operands[0], symbols, lineno)
            if new_pc < cur_pc:
                raise AsmError(f"Line {lineno}: .org {new_pc} moves backward from {cur_pc}")
            if new_pc > 512:
                raise AsmError(f"Line {lineno}: .org {new_pc} exceeds 512 words")
            while len(words) < new_pc:
                words.append(0xB800)  # NOP
        elif m_up == ".WORD":
            if not operands:
                raise AsmError(f"Line {lineno}: .word expects at least 1 operand")
            for op in operands:
                val = _eval_expr(op, symbols, lineno)
                if val < -32768 or val > 0xFFFF:
                    raise AsmError(f"Line {lineno}: .word value {val} out of 16-bit range")
                words.append(val & 0xFFFF)
        else:
            encoded = _encode_instruction(mnem, operands, cur_pc, symbols, labels, lineno)
            words.extend(encoded)
        if len(words) > 512:
            raise AsmError(f"Line {lineno}: program exceeds 512 words")

    return words


def disassemble_word(word: int) -> str:
    """Disassemble a single 16-bit Chronos-16 instruction word into canonical assembly."""
    w = word & 0xFFFF
    op = (w >> 12) & 0xF

    if op == 0x0:
        rd = (w >> 10) & 0x3
        rs = (w >> 8) & 0x3
        fn = (w >> 4) & 0xF
        imm4 = w & 0xF
        if fn in (0, 1, 2, 3, 4, 5, 6, 7):
            return f"{_ALU_REV[fn]} R{rd}, R{rs}"
        if fn in (8, 9):
            if imm4 == 0:
                return f"{_ALU_REV[fn]} R{rd}, R{rs}"
            return f"{_ALU_REV[fn]} R{rd}, {imm4}"
        if fn in (10, 11, 12, 13):
            return f"{_ALU_REV[fn]} R{rd}, {imm4}"
        if fn == 14:
            return f"CRCSTEP R{rs}"
        if fn == 15:
            if imm4 == 0:
                return f"BSWAP R{rd}, R{rs}"
            if imm4 == 1:
                return f"BITREV R{rd}, R{rs}"
            return f".WORD 0x{w:04X}"

    if op == 0x1:
        rd = (w >> 10) & 0x3
        hi = (w >> 8) & 0x3
        imm8 = w & 0xFF
        return f"{_LDI_REV[hi]} R{rd}, 0x{imm8:02X}"

    if op == 0x2:
        rd = (w >> 10) & 0x3
        mode = (w >> 8) & 0x3
        imm8 = w & 0xFF
        if mode == 0:
            return f"TIME R{rd}"
        if mode == 1:
            return f"SETDL #{imm8}" if imm8 else f"SETDL R{rd}"
        if mode == 2:
            return f"ADDDL #{imm8}" if imm8 else f"ADDDL R{rd}"
        if mode == 3:
            return ("WAITDL", "SYNCDL", "SUBDL", "GETSTAMP")[rd]

    if op == 0x3:
        at_dl = (w >> 11) & 1
        is_oe = (w >> 10) & 1
        pmode = (w >> 8) & 0x3
        mask = (w >> 4) & 0xF
        val = w & 0xF
        at_s = ".AT" if at_dl else ""
        if pmode == 0:
            base = "PINOD" if is_oe else "PIN"
            return f"{base}{at_s} 0x{mask:X}, 0x{val:X}"
        if pmode == 1:
            return f"PINOE{at_s} 0x{mask:X}, 0x{val:X}"
        if pmode == 2:
            base = "PINBITOD" if is_oe else "PINBIT"
            shr_s = ".SHR" if (mask & 1) else ""
            return f"{base}{at_s}{shr_s} R{val & 3}"
        if pmode == 3:
            return f"PINRD{at_s} R{val & 3}, 0x{mask:X}"

    if op == 0x4:
        to_en = (w >> 11) & 1
        pol = (w >> 9) & 0x3
        src = (w >> 5) & 0xF
        opt = w & 0x1F
        src_s = _EVENT_REV.get(src, str(src))
        pol_s = _POL_REV.get(pol, str(pol))
        if to_en:
            return f"WAITEV {src_s}, {pol_s}, {opt}, TO"
        if opt:
            return f"WAITEV {src_s}, {pol_s}, {opt}"
        return f"WAITEV {src_s}, {pol_s}"

    if op == 0x5:
        rd = (w >> 10) & 0x3
        csr = (w >> 4) & 0xF
        return f"CSRR R{rd}, {_CSR_REV.get(csr, str(csr))}"

    if op == 0x6:
        rs = (w >> 10) & 0x3
        imm_en = (w >> 9) & 1
        csr = (w >> 4) & 0xF
        imm4 = w & 0xF
        csr_s = _CSR_REV.get(csr, str(csr))
        if imm_en:
            return f"CSRW {csr_s}, #{imm4}"
        return f"CSRW {csr_s}, R{rs}"

    if op == 0x7:
        is_wr = (w >> 11) & 1
        inc = (w >> 10) & 1
        reg = (w >> 8) & 0x3
        ra = (w >> 6) & 0x3
        plus = "+" if inc else ""
        if is_wr:
            return f"PKTST [R{ra}]{plus}, R{reg}"
        return f"PKTLD R{reg}, [R{ra}]{plus}"

    if op == 0x8:
        fn = (w >> 10) & 0x3
        reg = (w >> 8) & 0x3
        tgt = (w >> 6) & 0x3
        imm6 = w & 0x3F
        if fn == 0:
            return f"PUSH R{reg}, BLOCK" if (imm6 & 1) else f"PUSH R{reg}"
        if fn == 1:
            return f"POP R{reg}, BLOCK" if (imm6 & 1) else f"POP R{reg}"
        if fn == 2:
            opts = []
            if imm6 & 1:
                opts.append("IRQ")
            if imm6 & 2:
                opts.append("NO_TRIG")
            return f"TRIG {tgt}" + (f", {', '.join(opts)}" if opts else "")
        if fn == 3:
            return f"SEND {tgt}, R{reg}, BLOCK" if (imm6 & 1) else f"SEND {tgt}, R{reg}"

    if op == 0x9:
        return f"JMP {w & 0x1FF}"

    if op == 0xA:
        return f"CALL {w & 0x1FF}"

    if op == 0xB:
        return _SYS_REV.get(w, f".WORD 0x{w:04X}")

    if op == 0xC:
        cond = (w >> 9) & 0x7
        off9 = w & 0x1FF
        return f"{_BRANCH_REV[cond]} {off9}"

    if op == 0xD:
        rd = (w >> 10) & 0x3
        tgt = w & 0x1FF
        return f"DJNZ R{rd}, {tgt}"

    if op == 0xE:
        pin = (w >> 10) & 0x3
        pol = (w >> 9) & 1
        tgt = w & 0x1FF
        return f"BPIN P{pin}, {pol}, {tgt}"

    if op == 0xF:
        flag = (w >> 9) & 0x7
        tgt = w & 0x1FF
        return f"BSTAT {_FLAG_REV.get(flag, str(flag))}, {tgt}"

    return f".WORD 0x{w:04X}"


def disassemble(words: list[int]) -> list[str]:
    """Disassemble a sequence of 16-bit Chronos-16 instruction words."""
    return [disassemble_word(w) for w in words]


def to_hex(words: list[int]) -> str:
    """Format words as 4 uppercase hex digits per line."""
    return "\n".join(f"{w & 0xFFFF:04X}" for w in words)
