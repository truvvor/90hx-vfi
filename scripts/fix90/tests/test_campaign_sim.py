"""End-to-end dry runs on the simulator and the planner."""
from fix90.bar0 import Bar0Error
from fix90.campaign import Campaign, Planner
from fix90.pico import RailParams
from fix90.sim import SimWorld


def quiet(*a, **k):
    pass


def test_dry_run_row200_fixes_the_card():
    w = SimWorld(seed=1)
    rep = Campaign(w, "row200", execute=True, budget=40, log=quiet).run()
    assert rep.sim is True and rep.outcome == "fixed", rep.as_dict()
    assert rep.baseline.startswith("stock")
    assert [s.state for s in rep.shots][-1] == "golden"
    assert len(rep.shots) <= 40 and [s.n for s in rep.shots] == list(range(1, len(rep.shots) + 1))
    assert rep.pretest["ok"] and rep.burn["status"] == "programmed+verified"
    assert rep.permanence == {"state": "stock", "spare4": "0x1", "booter_ok": True}
    assert w.card.otp_writes == [(200, 0x00800000, True, "burned")]


def test_dry_run_iff516_with_and_without_fpf_reach():
    w = SimWorld(seed=1, iff_reaches_fpf=True)
    rep = Campaign(w, "iff516", execute=True, budget=40, log=quiet).run()
    assert rep.outcome == "fixed" and rep.permanence["booter_ok"]
    w = SimWorld(seed=1, iff_reaches_fpf=False)
    rep = Campaign(w, "iff516", execute=True, budget=40, log=quiet).run()
    assert rep.outcome == "pretest-failed" and w.card.otp_writes == []


def test_dry_run_is_reproducible_for_a_seed():
    a = Campaign(SimWorld(seed=7), "row200", execute=True, log=quiet).run().as_dict()
    b = Campaign(SimWorld(seed=7), "row200", execute=True, log=quiet).run().as_dict()
    assert a == b


def test_without_execute_the_card_is_left_alone():
    w = SimWorld(seed=1)
    rep = Campaign(w, "row200", execute=False, budget=40, log=quiet).run()
    assert rep.outcome == "burn-validated" and w.card.otp_writes == []


def test_hunt_only_never_burns_and_does_not_call_an_open_booter_fixed():
    """A good card (booter gate already open) is not "already-fixed" for a pure window
    search, and golden ends the campaign: no pretest, no burn, even with --execute."""
    from fix90 import classify as cl
    from fix90.campaign import Planner
    from fix90.fuseregs import FuseRegs, addr_of

    addr = addr_of("SPARE_FUSES_4")

    class Proxy:
        def __init__(self, inner):
            self.inner = inner

        def rd32(self, a):
            return 0 if a == addr else self.inner.rd32(a)     # SPARE_4 = 0: the booter gate is open

        def __getattr__(self, name):
            return getattr(self.inner, name)

    def world():
        w = SimWorld(seed=1)
        w.bar = Proxy(w.bar)
        w.fuse = FuseRegs(w.bar, sleeper=w.card.sleep)
        return w

    assert Campaign(world(), "row200", execute=True, log=quiet).run().outcome == "already-fixed"
    w = world()
    rep = Campaign(w, "row200", execute=True, hunt_only=True, budget=40, log=quiet,
                   planner=Planner(rails=(1,))).run()
    assert rep.outcome == "golden" and rep.shots and rep.burn == {} and rep.pretest == {}
    assert w.card.otp_writes == [] and rep.permanence == {}


def test_journal_keeps_registers_and_trace_of_every_shot(tmp_path):
    """Offline analysis needs the raw evidence of a shot, not only its verdict: the named
    registers and the ADC trace summary go into the journal (rows are never there)."""
    import json
    from fix90.burn import Journal
    from fix90.campaign import Planner
    path = tmp_path / "j.jsonl"
    rep = Campaign(SimWorld(seed=1), "row200", journal=Journal(str(path)), log=quiet,
                   planner=Planner(rails=(1,))).run()
    shots = [json.loads(x) for x in path.read_text(encoding="utf-8").splitlines()]
    shots = [e for e in shots if e.get("kind") == "shot"]
    assert len(shots) == len(rep.shots) >= 1
    assert all("FUSECTRL" in e["reads"] and isinstance(e["trace"], str) for e in shots)
    assert all("rows" not in e for e in shots)


def test_planner_brackets_the_transition():
    p = Planner(delays=(0, 100, 200, 300, 400, 500), width=100)
    for d, state in zip((0, 100, 200), ("stock", "under", "over")):
        shot = p.next()
        assert shot.delay_us == d and shot.mask == 2
        p.record(shot, state)
    shot = p.next()                                           # first transition seen -> bisect at once
    assert shot.delay_us == 150 and "bracket" in p.why
    p.record(shot, "golden")
    assert p.next() is None


def test_planner_keeps_bisecting_until_the_gap_is_small():
    p = Planner(delays=(0, 1000), width=100, min_gap=20)
    for d, state in ((0, "stock"), (1000, "over")):
        shot = p.next()
        assert shot.delay_us == d
        p.record(shot, state)
    seen = []
    while True:
        shot = p.next()
        if shot is None or shot.mask != 2:
            break
        seen.append(shot.delay_us)
        p.record(shot, "under")                               # window never found on the shallow side
    assert seen == [500, 750, 875, 937, 968]                  # 32 us to the deep side: finer than min_gap
    assert shot is not None and shot.mask == 1 and "NVVDD" in p.why   # then the other rail


def test_planner_moves_the_pulse_area():
    p = Planner(rails=(2,), delays=(0, 100, 200), width=100)
    for _ in range(3):
        p.record(p.next(), "over")
    assert p.next().width_us == 50                         # everything too deep -> shorter pulses
    p = Planner(rails=(2,), delays=(0, 100, 200), width=100)
    for _ in range(3):
        p.record(p.next(), "stock")
    assert p.next().width_us == 200                        # nothing happened -> longer pulses
    p = Planner(rails=(2,), delays=(0, 100, 200), width=100)
    for _ in range(3):
        p.record(p.next(), "hit")
    assert p.next().width_us == 150                        # window open, PLM closed -> a little more


def test_second_rail_is_swept_before_width_changes():
    p = Planner(rails=(2, 1), delays=(0,), width=100)
    first = p.next()
    assert first.mask == 2 and isinstance(first, RailParams)
    p.record(first, "stock")
    second = p.next()
    assert second.mask == 1 and second.src == 0
    p.record(second, "stock")
    assert p.next().width_us == 200


def test_read_only_bar0_hunts_on_the_registers_alone():
    """Without --execute BAR0 is open read-only: row read commands are refused,
    the classification must not call every such cycle 'lost'."""

    class ReadOnly:
        def __init__(self, inner):
            self.inner = inner

        def __getattr__(self, name):
            return getattr(self.inner, name)

        def wr32(self, addr, value):
            raise Bar0Error("BAR0 of sim is open read-only")

    ref = Campaign(SimWorld(seed=7), execute=False, log=quiet).run()
    w = SimWorld(seed=7)
    w.fuse.io = ReadOnly(w.fuse.io)
    rep = Campaign(w, execute=False, log=quiet).run()
    assert [(s.n, s.state) for s in rep.shots] == [(s.n, s.state) for s in ref.shots]
    assert rep.outcome == ref.outcome and len(rep.shots) == len(ref.shots)
