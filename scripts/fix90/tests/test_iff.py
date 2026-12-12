"""IFF instruction stream codec."""
from fix90 import iff, ga102kf as kf


def test_factory_program_decodes():
    p = iff.decode(kf.IFF_FACTORY, kf.IFF_START)
    assert p.errors == []
    assert len(p.records) == 27 and p.first == 518 and p.last == 575
    writes = p.reg_writes()
    assert len(writes) == 19 and all(0 <= a < 0x02000000 for a in writes)      # PMC-top registers
    assert kf.FPF["SPARE_FUSES_4"] not in writes        # the stock program leaves SPARE_4 alone


def test_encoding_roundtrip():
    w = iff.encode_write_dw(0x824310, 1)
    assert w == [0x0824313D, 1]                          # instruction word, then data word
    assert iff.opcode(w[0]) == iff.OP_WRITE_DW and iff.cmd_addr(w[0]) == 0x824310
    m = iff.encode_modify_dw(0x1100, 0xF0, 0x0F)
    assert m == [0x0001103C, 0xF0, 0x0F]
    assert iff.opcode(m[0]) == iff.OP_MODIFY_DW
    p = iff.decode(w + m, 516)
    assert p.errors == []
    assert [(r.row, r.addr, r.args) for r in p.records] == [(516, 0x824310, (1,)), (518, 0x1100, (0xF0, 0x0F))]
    img, trace = iff.replay(p.records)
    assert img[0x824310] == 1 and img[0x1100] == 0x0F


def test_selfcheck_iff516():
    assert iff.selfcheck() == []
    p = iff.decode(iff.iff516_program(list(kf.IFF_FACTORY)), 516)
    assert len(p.records) == 28 and p.records[0].addr == 0x824310


def test_unknown_opcode_stops_the_decoder():
    p = iff.decode([0x00000001, 0x0824313D, 1], 516)
    assert p.records == [] and p.errors


def test_invalid_word_is_rejected():
    assert iff.opcode(0xFFFFFFFF) == iff.OP_INVALID
    p = iff.decode([0xFFFFFFFF], 516)
    assert [r.op for r in p.records] == ["INVALID"] and p.reg_writes() == {}
