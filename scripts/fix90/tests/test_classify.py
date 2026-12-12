"""Classification from register reads only."""
import copy

from fix90 import classify as cl
from fix90.bar0 import SimBar0
from fix90.fuseregs import FuseRegs
from fix90.sim import state_for_strength


def _reads(card):
    return cl.snapshot(FuseRegs(SimBar0(card)))


def test_stock_card2(card2):
    v = cl.classify(_reads(card2))
    assert v.state == "stock"
    assert v.spare4 == 0x10 and not v.booter_ok
    assert v.gates["dsov"] is False and v.gates["crc"] is True and v.gates["program_en"] is True


def test_golden_needs_resense_note(sim):
    sim.card.cold_boot(state_for_strength(0.65, sim.card.rng))
    v = cl.classify(cl.snapshot(sim.fuse, rows=range(187, 203)))
    assert v.state == "golden" and v.golden_for("row200") and v.golden_for("iff516")
    assert any("re-sense" in n for n in v.notes)


def test_over_hit_under_lost(sim):
    rng = sim.card.rng
    sim.card.cold_boot(state_for_strength(0.9, rng))
    assert cl.classify(_reads(sim.card)).state == "over"
    sim.card.cold_boot(state_for_strength(0.5, rng))
    v = cl.classify(_reads(sim.card))
    assert v.state == "hit" and any("PLM_WDATA" in n for n in v.notes)
    sim.card.cold_boot(state_for_strength(0.3, rng))
    assert cl.classify(_reads(sim.card)).state == "under"
    sim.card.cold_boot(state_for_strength(1.5, rng))
    assert cl.classify(_reads(sim.card)).state == "lost"


def test_reads_are_not_mutated(sim):
    reads = _reads(sim.card)
    saved = copy.deepcopy(reads)
    cl.classify(reads)
    assert reads == saved
