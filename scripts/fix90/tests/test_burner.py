"""The OTP writer: refusals, invariants and the two plans on the simulator."""
import json

import pytest

from fix90 import classify as cl, ga102kf as kf
from fix90.bar0 import Bar0Error, SimBar0
from fix90.burn import ALLOWED_WRITES, Burner, BurnRefused, Journal, SafetyTrip
from fix90.sim import SimWorld, state_for_strength

RESTORED = {"PS18": kf.PM["PS18_OFF"], "GPIO19": kf.PM["GPIO19_LOW"]}


def golden(plan_reach=True, seed=1):
    w = SimWorld(seed=seed, iff_reaches_fpf=plan_reach)
    w.card.cold_boot(state_for_strength(0.65, w.card.rng))
    return w


def verdict_after_cold_boot(w):
    w.power_cycle(None)
    return cl.classify(cl.snapshot(w.fuse, rows=range(187, 203)))


class FakeReal(SimBar0):
    """The simulator behind an io that claims to be real hardware."""

    def __init__(self, card, tmp, bdf="0000:01:00.0", writable=False):
        super().__init__(card)
        self.sim = False
        self.writable = writable
        self.vendor, self.device = kf.DEVID
        self.path = str(tmp)
        self.bdf = bdf


def test_outside_window_nothing_is_written():
    w = SimWorld()
    rep = Burner(w.bar, "row200", Journal(None), execute=True).run()
    assert rep.status == "refused" and any("window not open" in r for r in rep.reasons), rep.reasons
    assert w.card.otp_writes == []
    assert all(a not in (kf.PM["PS18"], kf.PM["GPIO19"]) for a, _ in w.card.violations)
    assert {k: w.card.s[k] for k in RESTORED} == RESTORED


@pytest.mark.parametrize("writable, kw, needle", [
    (True, dict(bdf="0000:05:00.0", uuid=kf.CARD2_UUID), "reference card"),
    (True, dict(bdf="0000:01:00.0", uuid=kf.GOOD_UUID), "reference card UUID"),
    (True, dict(bdf="0000:01:00.0", uuid="GPU-someone-elses"), "not the authorised"),
    (True, dict(bdf="0000:01:00.0"), "pass the UUID"),
    (False, dict(bdf="0000:01:00.0", uuid=kf.CARD2_UUID), "BAR0 is open read-only"),
])
def test_real_hardware_identity_gates(tmp_path, writable, kw, needle):
    w = golden()
    rep = Burner(FakeReal(w.card, tmp_path, writable=writable), "row200", Journal(None), execute=True, **kw).run()
    assert rep.status == "refused" and any(needle in r for r in rep.reasons), rep.reasons
    assert w.card.otp_writes == []


def test_bound_driver_and_wrong_device_are_refused(tmp_path):
    w = golden()
    io = FakeReal(w.card, tmp_path, writable=True)
    (tmp_path / "driver").mkdir()
    rep = Burner(io, "row200", Journal(None), execute=True, uuid=kf.CARD2_UUID).run()
    assert any("driver is bound" in r for r in rep.reasons)
    (tmp_path / "driver").rmdir()
    io.device = 0x2684
    rep = Burner(io, "row200", Journal(None), execute=True, uuid=kf.CARD2_UUID).run()
    assert any("not a CMP 90HX" in r for r in rep.reasons)


def test_unknown_plan_is_refused():
    with pytest.raises(BurnRefused):
        Burner(SimWorld().bar, "row199", Journal(None))


def test_validate_only_without_execute():
    w = golden()
    rep = Burner(w.bar, "row200", Journal(None), execute=False).run()
    assert rep.status == "validated"
    assert rep.as_dict()["predicted"]["SPARE_FUSES_4"] == "0x1"
    assert w.card.otp_writes == [] and rep.wrote == []                      # nothing programmed
    b = Burner(w.bar, "row200", Journal(None), execute=False)
    b.run()
    assert all(a != kf.REG["EN_SW_OVERRIDE"] for _, a, _ in b.io.log)       # not even armed


def test_row200_golden_end_to_end():
    w = golden()
    b = Burner(w.bar, "row200", Journal(None), execute=True)
    assert b.pretest()["ok"]
    rep = b.run()
    assert rep.status == "programmed+verified", rep.reasons
    assert w.card.rows[200] == 0x00800000
    assert [(r, v, ok) for r, v, ok, _ in w.card.otp_writes] == [(200, 0x00800000, True)]
    assert w.card.violations == []                           # every write was accepted
    assert all(a in ALLOWED_WRITES for _, a, _ in b.io.log)  # and all were allow-listed
    assert not any(a in kf.PLM.values() for _, a, _ in b.io.log)
    assert {k: w.card.s[k] for k in RESTORED} == RESTORED
    v = verdict_after_cold_boot(w)
    assert v.state == "stock" and v.spare4 == 1 and v.booter_ok


def test_operator_can_still_stop_it():
    w = golden()
    rep = Burner(w.bar, "row200", Journal(None), execute=True, confirm=lambda: False).run()
    assert rep.status == "refused" and rep.reasons == ["operator did not confirm"]
    assert w.card.otp_writes == [] and {k: w.card.s[k] for k in RESTORED} == RESTORED


def test_link_loss_during_program_restores_supply_and_reports():
    w = golden()
    b = Burner(w.bar, "row200", Journal(None), execute=True)
    real = b.fuse.wait_idle
    real_wr = b.io.wr32
    state = {"write_sent": False}

    def wr(addr, value):
        real_wr(addr, value)
        if addr == kf.REG["FUSECTRL"] and value == kf.CMD["WRITE"]:
            state["write_sent"] = True

    def flaky(timeout_s=None):
        if state["write_sent"]:                               # the poll right after FUSECTRL=WRITE
            state["write_sent"] = False
            raise Bar0Error("link lost")
        return real(timeout_s)

    b.io.wr32 = wr
    b.fuse.wait_idle = flaky
    rep = b.run()
    assert rep.status == "stopped" and any("link lost" in r for r in rep.reasons)
    assert w.card.rows[200] == 0x00800000                     # it did land
    assert rep.wrote == [(200, 0x00800000)]
    assert {k: w.card.s[k] for k in RESTORED} == RESTORED


def test_guard_trips_on_a_write_outside_the_allow_list():
    w = golden()
    b = Burner(w.bar, "row200", Journal(None), execute=True)
    with pytest.raises(SafetyTrip):
        b.io.wr32(kf.PLM["WDATA"], 0xFFFFFFFF)
    assert b.io.log[-1][0] == "trip" and w.card.rows[200] == 0


def test_already_programmed_and_dirty_row():
    w = golden()
    w.card.rows[200] = 0x00800000
    rep = Burner(w.bar, "row200", Journal(None), execute=True).run()
    assert rep.status == "programmed+verified" and w.card.otp_writes == []
    w = golden()
    w.card.rows[200] = 0x00000004
    rep = Burner(w.bar, "row200", Journal(None), execute=True).run()
    assert rep.status == "refused" and any("outside the target" in r for r in rep.reasons)


def test_iff516_needs_a_passed_pretest():
    w = golden()
    rep = Burner(w.bar, "iff516", Journal(None), execute=True).run()
    assert rep.status == "refused" and any("pretest" in r for r in rep.reasons)
    assert w.card.otp_writes == []


def test_iff516_end_to_end_and_permanence():
    w = golden()
    b = Burner(w.bar, "iff516", Journal(None), execute=True)
    pre = b.pretest()
    assert pre["ok"] and pre["mode"] == "sw-iff", pre
    rep = b.run()
    assert rep.status == "programmed+verified", rep.reasons
    assert [r for r, _, _, _ in w.card.otp_writes] == [517, 516]
    v = verdict_after_cold_boot(w)
    assert v.spare4 == 1 and v.booter_ok
    assert v.reads["IFF_RECORD"] == kf.iff_record(516, 575)


def test_iff516_falls_back_when_iff_does_not_reach_fpf():
    w = golden(plan_reach=False)
    b = Burner(w.bar, "iff516", Journal(None), execute=True)
    pre = b.pretest()
    assert pre["ok"] is False
    rep = b.run()
    assert rep.status == "refused" and w.card.otp_writes == []
    assert b.pretest_ok is False


def test_journal_is_appended(tmp_path):
    path = tmp_path / "j" / "burn.jsonl"
    w = golden()
    Burner(w.bar, "row200", Journal(str(path)), execute=True).run()
    kinds = [json.loads(l)["kind"] for l in path.read_text(encoding="utf-8").splitlines()]
    assert kinds[0] == "resense" and "otp-write" in kinds and kinds[-1] == "complete"
