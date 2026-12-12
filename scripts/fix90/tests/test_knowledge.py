"""Fuse map, field decoder, option map and plans."""
from fix90 import ga102kf as kf


def _rows203():
    rows = [0] * 203
    for r, v in kf.CARD2_ROWS.items():
        rows[r] = v
    return rows


def test_fpf_decode_reproduces_card2():
    rows = _rows203()
    f = kf.fpf_decode(rows)
    assert f["SPARE_FUSES_4"] == 0x10
    assert (f["SPARE_FUSES_3"], f["SPARE_FUSES_2"], f["SPARE_FUSES_1"], f["SPARE_FUSES_0"]) == (0x10, 0x40, 0x29, 0x3)
    assert f["SKU_CONVERSION"] == 0x56BF
    assert f["TPC_ENABLED_COUNT0"] == 1 and f["TPC_ENABLED_COUNT1"] == 0
    assert f["OVERLOCK_INFO"] == 0xD
    assert [f["FC_%d" % n] for n in range(16, 24)] == [0xF] * 8 and f["FC_24"] == 0x3
    assert all(f["FC_%d" % n] == 0 for n in range(25, 32))
    assert kf.fpf_decode(rows[187:203]) == f                  # the 16-row short form


def test_booter_gate():
    assert kf.booter_gate_ok(0) and kf.booter_gate_ok(1) and kf.booter_gate_ok(0x100)
    assert not kf.booter_gate_ok(0x10) and not kf.booter_gate_ok(0x11) and not kf.booter_gate_ok(0x3)
    assert not kf.booter_gate_ok(0x1FF)                       # what a blank data word would latch


def test_field_pairs_are_pri_odd_red_even():
    for name, pri, red, lo, hi in kf.FPF_FIELDS:
        assert pri % 2 == 1 and red == pri + 1, name
    names = [f[0] for f in kf.FPF_FIELDS]
    assert len(names) == len(set(names)) == 41          # 32 FEATURE_CONTROL + 9


def test_row200_changes_only_spare4():
    rows = _rows203()
    fixed = list(rows)
    fixed[200] |= 0x00800000
    before, after = kf.fpf_decode(rows), kf.fpf_decode(fixed)
    assert after["SPARE_FUSES_4"] == 1
    assert {k for k in before if before[k] != after[k]} == {"SPARE_FUSES_4"}


def test_forbidden_rows():
    assert 192 in kf.FORBIDDEN_ROWS and 199 in kf.FORBIDDEN_ROWS
    assert 200 not in kf.FORBIDDEN_ROWS and 516 not in kf.FORBIDDEN_ROWS
    assert 518 in kf.FORBIDDEN_ROWS and 579 in kf.FORBIDDEN_ROWS


def test_option_map_loaded():
    opts = kf.options()
    assert len(opts) == 457 and len({o["name"] for o in opts}) == 457
    with_reg = [o for o in opts if o["reg"] is not None]
    assert len(with_reg) == 404
    assert all(0x820000 <= o["reg"] < 0x830000 for o in with_reg)
    by_name = {o["name"]: o for o in opts}
    assert by_name["opt_debug_sw_override_enable"]["reg"] == kf.OPT["opt_debug_sw_override_enable"]
    assert by_name["opt_secure_fuse_wdata_wr_secure"]["reg"] == kf.OPT["opt_secure_fuse_wdata_wr_secure"]
    assert by_name["opt_secure_pmgr_i2c2_wr_secure"]["reg"] == kf.OPT["opt_secure_pmgr_i2c2_wr_secure"]
    assert all(kf.OPT[n] == o["reg"] for n, o in by_name.items() if o["reg"] is not None and n in kf.OPT)


def test_plans_are_ordered_and_only_set_bits():
    assert [r for r, _ in kf.plan_targets("row200")] == [200]
    assert [r for r, _ in kf.plan_targets("iff516")] == [517, 516]      # data before instruction
    for plan in kf.PLANS:
        for row, value in kf.plan_targets(plan):
            assert (row == 200 or 343 <= row < 580) and row not in kf.FORBIDDEN_ROWS
            assert 0 < value < 0xFFFFFFFF
    assert kf.iff_record(516, 575) == 0x023F0204 and kf.iff_record(518, 575) == 0x023F0206
    assert kf.PCI_ID == 0x10DE220D
