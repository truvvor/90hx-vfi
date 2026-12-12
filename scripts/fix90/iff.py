"""IFF record codec for GA102 (the boot-time register-write program, OTP rows 518..575).

Word format (M, verified on the factory program of two 90HX cards):
    opcode = word & 0x3F          0x3D = WRITE_DW, 0x3C = MODIFY_DW, 0x3F = INVALID (skipped)
    addr  = (word >> 6) << 2      byte address, word aligned
    WRITE_DW   : next row = data
    MODIFY_DW  : next two rows = AND mask, OR value   (reg = (reg & AND) | OR)
A row of 0xFFFFFFFF decodes as INVALID.  Any other opcode is an error: the decoder
stops there, because the hardware behaviour on an unknown opcode is unknown.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from . import ga102kf as kf

OP_WRITE_DW = 0x3D
OP_MODIFY_DW = 0x3C
OP_INVALID = 0x3F
OP_MASK = 0x3F


class IffError(ValueError):
    pass


def encode_op(addr, op):
    if addr & 3 or not 0 <= addr <= 0xFFFFFFFC:
        raise IffError("address 0x%X is not word aligned" % addr)
    if op & ~OP_MASK:
        raise IffError("opcode 0x%X does not fit in 6 bits" % op)
    return ((addr >> 2) << 6) | op


def encode_write_dw(addr, data):
    return [encode_op(addr, OP_WRITE_DW), data & 0xFFFFFFFF]


def encode_modify_dw(addr, and_mask, or_value):
    return [encode_op(addr, OP_MODIFY_DW), and_mask & 0xFFFFFFFF, or_value & 0xFFFFFFFF]


def opcode(word):
    return word & OP_MASK


def cmd_addr(word):
    return (word >> 6) << 2


@dataclass(frozen=True)
class Record:
    row: int                 # OTP row of the command word
    op: str                  # WRITE_DW / MODIFY_DW / INVALID
    addr: int = None
    args: tuple = ()
    end: int = None          # last OTP row consumed

    @property
    def regs(self):
        """Registers this record writes."""
        return () if self.addr is None else (self.addr,)


@dataclass
class Program:
    first: int
    words: list
    records: list = field(default_factory=list)
    errors: list = field(default_factory=list)   # (row, message)

    @property
    def last(self):
        return self.first + len(self.words) - 1

    def reg_writes(self):
        """Initial register values implied by the program alone (no previous state)."""
        return replay(self.records)[0]

    def pending(self):
        return len(self.words) - (self.records[-1].end - self.first + 1 if self.records else 0)


def decode(words, first_row):
    """Decode a window; returns Program.  Stops at the first unknown opcode."""
    prog = Program(first_row, list(words))
    i = 0
    n = len(words)
    while i < n:
        w = words[i]
        row = first_row + i
        op = opcode(w)
        if w == 0xFFFFFFFF or op == OP_INVALID:
            prog.records.append(Record(row, "INVALID", None, (), row))
            i += 1
            continue
        need = {OP_WRITE_DW: 1, OP_MODIFY_DW: 2}.get(op)
        if need is None:
            prog.errors.append((row, "unknown opcode 0x%02X in word 0x%08X" % (op, w)))
            break
        if i + need >= n:
            prog.errors.append((row, "truncated record: needs %d data word(s)" % need))
            break
        args = tuple(words[i + 1:i + 1 + need])
        prog.records.append(Record(row, "WRITE_DW" if op == OP_WRITE_DW else "MODIFY_DW",
                                   cmd_addr(w), args, row + need))
        i += need + 1
    return prog


def replay(records, regs=None):
    """Apply records to a register image.  Returns (image, trace[(addr, old, new)])."""
    img = dict(regs or {})
    trace = []
    for rec in records:
        if rec.addr is None:
            continue
        old = img.get(rec.addr, 0)
        if rec.op == "WRITE_DW":
            new = rec.args[0]
        else:
            new = (old & rec.args[0]) | rec.args[1]
        if new != old:
            trace.append((rec.addr, old, new))
        img[rec.addr] = new
    return img, trace


def iff516_program(factory_words):
    """Rows 516..575 for plan iff516: WRITE_DW(SPARSE_4, 1) followed by the factory program."""
    if len(factory_words) != kf.IFF_LAST - kf.IFF_START + 1:
        raise IffError("factory program must be %d words, got %d"
                       % (kf.IFF_LAST - kf.IFF_START + 1, len(factory_words)))
    return encode_write_dw(kf.FPF["SPARE_FUSES_4"], 1) + [w & 0xFFFFFFFF for w in factory_words]


# Known-good anchors (M): row -> decoded record.  Used by selfcheck() and the tests.
ANCHORS = {
    518: ("WRITE_DW", 0x1373A0, (0x00000008,)),
    548: ("WRITE_DW", 0x11838C, (0x00048B8F,)),
    556: ("MODIFY_DW", 0x137098, (0x077FFFFF, 0x70000000)),
    564: ("MODIFY_DW", 0x8C2C0, (0xFF7FDFFB, 0x00802004)),
    567: ("MODIFY_DW", 0x000020C, (0xDFFFFFF3, 0x2000000C)),
    572: ("WRITE_DW", 0x12267C, (0x00000040,)),
}


def selfcheck():
    """Decode the factory program and return a list of problems (empty = codec is consistent)."""
    bad = []
    prog = decode(kf.IFF_FACTORY, kf.IFF_START)
    if prog.errors:
        bad.append("factory program has decode errors: %r" % (prog.errors,))
    if prog.last != kf.IFF_LAST:
        bad.append("window end %d != %d" % (prog.last, kf.IFF_LAST))
    if len(prog.records) != 27:
        bad.append("expected 27 records, got %d" % len(prog.records))
    by_row = {r.row: r for r in prog.records}
    for row, (op, addr, args) in ANCHORS.items():
        rec = by_row.get(row)
        if rec is None or (rec.op, rec.addr, rec.args) != (op, addr, args):
            bad.append("row %d: got %r, expected %r" % (row, rec, (op, addr, args)))
    new = decode(iff516_program(kf.IFF_FACTORY), 516)
    if new.errors or len(new.records) != 28:
        bad.append("iff516 program does not decode: %r" % (new.errors,))
    else:
        first = new.records[0]
        if (first.row, first.op, first.addr, first.args) != (516, "WRITE_DW", 0x824310, (1,)):
            bad.append("iff516 first record is %r" % (first,))
        img = new.reg_writes()
        if img.get(0x824310) != 1:
            bad.append("replayed program writes SPARE_4 = %r" % (img.get(0x824310),))
    return bad
