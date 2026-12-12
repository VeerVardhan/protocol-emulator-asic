"""
asm.py -- assembler for PEMU programs (docs/isa.md).

WHY IT LOOKS LIKE PIOASM
    The syntax follows the RP2040 'pioasm' language, so existing PIO programs
    and tutorials carry over. PEMU additions are new operand names
    (IN CRC/STAMP, MOV CRC, WAIT FLAG, SET TCTL), never new syntax.

    .program name            start a program (one per file is typical)
    .side_set n [opt] [pindirs]
    .wrap_target / .wrap     loop boundaries (default: whole program)
    .define NAME expr        constant
    .word expr               raw 16-bit word
    label:                   local address
    instr operands [side v] [delay]

Output: a Program with `words` (list of 16-bit ints, local addresses 0..n-1),
`wrap_bottom`, `wrap_top`, `sideset_count` (including the enable bit) and
`side_en`, `side_pindir`, which the loader writes into EXECCTRL / PINCTRL2.

Command line:  python -m pemu.asm prog.pasm [-o prog.hex]
"""
import re
import sys
from dataclasses import dataclass, field

# ---- operand tables (encodings from docs/isa.md section 4) -----------------
JMP_COND = {"": 0, "!x": 1, "x--": 2, "!y": 3, "y--": 4, "x!=y": 5, "pin": 6, "!osre": 7}
WAIT_SRC = {"gpio": 0, "pin": 1, "irq": 2, "flag": 3}
FLAGS = {"match": 0, "stuff_slot": 1, "stuff_err": 2, "edge": 3, "crc_zero": 4}
IN_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "crc": 4, "stamp": 5, "isr": 6, "osr": 7}
OUT_DST = {"pins": 0, "x": 1, "y": 2, "null": 3, "pindirs": 4, "pc": 5, "isr": 6, "exec": 7}
MOV_DST = {"pins": 0, "x": 1, "y": 2, "crc": 3, "exec": 4, "pc": 5, "isr": 6, "osr": 7}
MOV_SRC = {"pins": 0, "x": 1, "y": 2, "null": 3, "crc": 4, "status": 5, "isr": 6, "osr": 7}
SET_DST = {"pins": 0, "x": 1, "y": 2, "pindirs": 4, "tctl": 5}
# Names usable in expressions, e.g.  set tctl, CRC_EN | STUFF_EN
BUILTIN = {"CRC_EN": 1, "STUFF_EN": 2, "LINE_EN": 4, "CRC_LOAD": 8, "LINK_RESET": 16}


class AsmError(Exception):
    pass


@dataclass
class Program:
    name: str = ""
    words: list = field(default_factory=list)
    wrap_bottom: int = 0
    wrap_top: int = 0
    sideset_count: int = 0       # value for PINCTRL2.SIDESET_COUNT (includes enable bit)
    side_en: int = 0
    side_pindir: int = 0
    labels: dict = field(default_factory=dict)

    def execctrl(self, jmp_sel=0, status_sel=0):
        """EXECCTRL value for this program (wrap + side-set mode)."""
        return (self.wrap_bottom | (self.wrap_top << 5) | (self.side_en << 10) |
                (self.side_pindir << 11) | (jmp_sel << 12) | (status_sel << 15))


def _strip(line):
    """Remove ; and // comments."""
    return re.split(r";|//", line, maxsplit=1)[0].strip()


class Assembler:
    def __init__(self, text):
        self.text = text
        self.defines = dict(BUILTIN)

    # ---- expression evaluation: integers, defines, labels, + - | & << >> ----
    def value(self, expr, labels=None, lineno=0):
        env = dict(self.defines)
        if labels:
            env.update(labels)
        e = expr.strip()
        tokens = re.findall(r"[A-Za-z_][A-Za-z0-9_]*", e)
        for t in tokens:
            if t not in env:
                raise AsmError(f"line {lineno}: unknown symbol '{t}'")
        try:
            return int(eval(e, {"__builtins__": {}}, env))  # tokens checked above
        except Exception as ex:  # noqa: BLE001 - report any parse problem
            raise AsmError(f"line {lineno}: bad expression '{expr}': {ex}")

    def assemble(self):
        prog = Program()
        lines = []
        ss_bits, ss_opt = 0, False
        # ---- pass 1: directives, labels, addresses --------------------------
        wrap_target = wrap = None
        in_block = False
        for lineno, raw in enumerate(self.text.splitlines(), 1):
            # Skip pioasm '% c-sdk { ... %}' pass-through blocks.
            if raw.strip().startswith("%"):
                in_block = not raw.strip().startswith("%}")
                continue
            if in_block:
                continue
            line = _strip(raw)
            if not line:
                continue
            # Labels: 'name:' or 'public name:' at the start of a line.
            m = re.match(r"^(?:public\s+)?([A-Za-z_][A-Za-z0-9_]*)\s*:(.*)$", line)
            if m:
                prog.labels[m.group(1)] = len(lines)
                line = m.group(2).strip()
            if not line:
                continue
            if line.startswith("."):
                parts = line.split()
                d = parts[0].lower()
                if d == ".program":
                    prog.name = parts[1] if len(parts) > 1 else ""
                elif d == ".side_set":
                    ss_bits = int(parts[1])
                    ss_opt = "opt" in parts[2:]
                    prog.side_pindir = int("pindirs" in parts[2:])
                elif d == ".wrap_target":
                    wrap_target = len(lines)
                elif d == ".wrap":
                    wrap = len(lines) - 1
                elif d == ".define":
                    name = parts[2] if parts[1] == "public" else parts[1]
                    rest = " ".join(parts[3:] if parts[1] == "public" else parts[2:])
                    self.defines[name] = self.value(rest, prog.labels, lineno)
                elif d == ".word":
                    lines.append((lineno, ".word " + " ".join(parts[1:])))
                elif d in (".origin", ".lang_opt", ".pio_version", ".clock_div", ".fifo",
                           ".in", ".out", ".set", ".mov_status"):
                    pass  # accepted for pioasm compatibility; configuration is done by the loader
                else:
                    raise AsmError(f"line {lineno}: unknown directive {d}")
                continue
            lines.append((lineno, line))
        if len(lines) > 32:
            raise AsmError(f"program has {len(lines)} instructions; at most 32 fit an engine")
        prog.wrap_bottom = wrap_target if wrap_target is not None else 0
        prog.wrap_top = wrap if wrap is not None else len(lines) - 1
        prog.sideset_count = ss_bits + (1 if ss_opt else 0)
        prog.side_en = int(ss_opt)
        if prog.sideset_count > 5:
            raise AsmError("side-set uses more than 5 bits")
        delay_bits = 5 - prog.sideset_count
        # ---- pass 2: encode --------------------------------------------------
        for lineno, line in lines:
            prog.words.append(self.encode(line, lineno, prog, ss_bits, ss_opt, delay_bits))
        return prog

    # ---- one instruction ------------------------------------------------------
    def encode(self, line, lineno, prog, ss_bits, ss_opt, delay_bits):
        if line.startswith(".word"):
            return self.value(line[5:], prog.labels, lineno) & 0xFFFF
        # delay: trailing [expr]
        delay = 0
        m = re.search(r"\[([^\]]+)\]\s*$", line)
        if m:
            delay = self.value(m.group(1), prog.labels, lineno)
            line = line[:m.start()].strip()
        # side-set: trailing 'side v' / 'sideset v'
        side = None
        m = re.search(r"\bside(?:set)?\s+(\S+)\s*$", line, re.I)
        if m:
            side = self.value(m.group(1), prog.labels, lineno)
            line = line[:m.start()].strip()
        if delay >= (1 << delay_bits):
            raise AsmError(f"line {lineno}: delay {delay} needs more than {delay_bits} bits")
        if side is None and ss_bits and not ss_opt:
            raise AsmError(f"line {lineno}: side-set value required (side_set is not 'opt')")
        dsf = delay
        if side is not None:
            if not ss_bits:
                raise AsmError(f"line {lineno}: 'side' used without .side_set")
            if side >= (1 << ss_bits):
                raise AsmError(f"line {lineno}: side value {side} does not fit {ss_bits} bits")
            ssv = side | ((1 << ss_bits) if ss_opt else 0)
            dsf |= ssv << delay_bits
        op, _, rest = line.partition(" ")
        op = op.lower()
        args = [a.strip() for a in rest.split(",")] if rest.strip() else []
        lo = [a.lower() for a in args]

        def ins(opc, f1, f2):
            return (opc << 13) | (dsf << 8) | ((f1 & 7) << 5) | (f2 & 31)

        def count(a):
            n = self.value(a, prog.labels, lineno)
            if not 1 <= n <= 32:
                raise AsmError(f"line {lineno}: bit count {n} out of range")
            if n == 32:
                return 0   # pioasm 'whole register': 0 means the full 16 bits in PEMU
            if n > 16:
                raise AsmError(f"line {lineno}: PEMU shifts at most 16 bits")
            return n

        def lookup(table, a, what):
            if a not in table:
                raise AsmError(f"line {lineno}: unknown {what} '{a}'")
            return table[a]

        if op == "nop":
            return ins(5, 2, 2)                                  # mov y, y
        if op == "jmp":
            # 'jmp label', 'jmp cond label' or 'jmp cond, label'
            toks = rest.replace(",", " ").split()
            cond = toks[0].lower() if len(toks) == 2 else ""
            target = self.value(toks[-1], prog.labels, lineno)
            return ins(0, lookup(JMP_COND, cond, "jmp condition"), target)
        if op == "wait":
            # wait <pol> <src> <idx> [rel]
            toks = rest.lower().replace(",", " ").split()
            pol = self.value(toks[0], prog.labels, lineno)
            src = lookup(WAIT_SRC, toks[1], "wait source")
            if src == 3:
                idx = FLAGS[toks[2]] if toks[2] in FLAGS else self.value(toks[2], prog.labels, lineno)
            else:
                idx = self.value(toks[2], prog.labels, lineno)
            if len(toks) > 3 and toks[3] == "rel":
                idx |= 16
            return ins(1, (pol << 2) | src, idx)
        if op == "in":
            return ins(2, lookup(IN_SRC, lo[0], "in source"), count(args[1]))
        if op == "out":
            return ins(3, lookup(OUT_DST, lo[0], "out destination"), count(args[1]))
        if op in ("push", "pull"):
            words = rest.lower().split()
            iff = int(("iffull" if op == "push" else "ifempty") in words)
            block = int("noblock" not in words)
            return ins(4, ((op == "pull") << 2) | (iff << 1) | block, 0)
        if op == "mov":
            dst = lookup(MOV_DST, lo[0], "mov destination")
            s = lo[1].replace(" ", "")
            opn = 0
            if s.startswith("::"):
                opn, s = 2, s[2:]
            elif s[:1] in ("!", "~"):
                opn, s = 1, s[1:]
            return ins(5, dst, (opn << 3) | lookup(MOV_SRC, s, "mov source"))
        if op == "irq":
            toks = rest.lower().split()
            mode = toks[0] if toks[0] in ("set", "nowait", "wait", "clear") else "set"
            if toks[0] == mode:
                toks = toks[1:]
            idx = self.value(toks[0], prog.labels, lineno)
            if len(toks) > 1 and toks[1] == "rel":
                idx |= 16
            f1 = {"set": 0, "nowait": 0, "wait": 1, "clear": 2}[mode]
            return ins(6, f1, idx)
        if op == "set":
            dst = lookup(SET_DST, lo[0], "set destination")
            v = self.value(args[1], prog.labels, lineno)
            if not 0 <= v <= 31:
                raise AsmError(f"line {lineno}: set value {v} does not fit 5 bits")
            return ins(7, dst, v)
        raise AsmError(f"line {lineno}: unknown instruction '{op}'")


def assemble(text):
    """Assemble program text and return a Program."""
    return Assembler(text).assemble()


def assemble_file(path):
    with open(path) as f:
        return assemble(f.read())


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="PEMU assembler")
    ap.add_argument("source")
    ap.add_argument("-o", "--output", help="write one hex word per line")
    a = ap.parse_args(argv)
    prog = assemble_file(a.source)
    out = "\n".join(f"{w:04x}" for w in prog.words) + "\n"
    if a.output:
        with open(a.output, "w") as f:
            f.write(out)
    else:
        sys.stdout.write(out)
    sys.stderr.write(f"{prog.name}: {len(prog.words)} words, wrap {prog.wrap_bottom}..{prog.wrap_top}, "
                     f"side-set bits {prog.sideset_count}\n")


if __name__ == "__main__":
    main()
