"""Rail-trigger command contract: parameters, serial client, simulator twin."""
import pytest

from fix90 import sim
from fix90.campaign import Campaign
from fix90.pico import RAIL_USAGE, DipRangeError, Pico, PicoError, RailParams, SimPico, parse_kv


def test_rail_params_roundtrip_and_limits():
    p = RailParams(src=0, thr_mv=250, delay_us=120, width_us=25, count=2, gap_us=40, post_us=500, mask=1)
    assert p.cmd() == "a 0 250 120 25 2 40 500 1" and RailParams.parse(p.cmd()) == p
    assert p.problems() == []
    assert RailParams(src=2).problems() == [("src", 2, 0, 1)]
    assert RailParams(width_us=0).problems()[0] == ("width_us", 0, 1, 2000)
    assert RailParams(mask=8).problems()[0][0] == "mask"
    assert RailParams(post_us=60000).problems() == []
    assert RailParams(post_us=60001).problems() == [("post_us", 60001, 0, 60000)]   # uint16_t in the firmware
    for bad in ("a 1", "a 1 2 3 4 5 6 7 8 9 10", "v", "", "a 1 2 x 4 5 6 7 8"):
        with pytest.raises(ValueError):
            RailParams.parse(bad)


def test_optional_dip_argument():
    # the 9th value is the PWMVID dip CCR (CCR_MIN..CCR_MAX-1); the pull-down shots do not use it
    assert RailParams.parse("a 1 300 350 50 3 50 300 2 150") == RailParams()
    assert RailParams.parse("a 1 300 350 50 3 50 300 2 2") == RailParams()
    with pytest.raises(DipRangeError):
        RailParams.parse("a 1 300 350 50 3 50 300 2 1")
    with pytest.raises(DipRangeError):
        RailParams.parse("a 1 300 350 50 3 50 300 2 219")


def test_parse_kv():
    assert parse_kv("rail armed src=1 thr_mv=300 delay=350 width=50 count=3 gap=50 post=300 mask=2 dip=2") == {
        "src": 1, "thr_mv": 300, "delay": 350, "width": 50, "count": 3, "gap": 50, "post": 300, "mask": 2,
        "dip": 2}
    assert parse_kv("trace n=3650 first=0 t0=1500 ns_per=2000 over=0 ring=16384") == {
        "n": 3650, "first": 0, "t0": 1500, "ns_per": 2000, "over": 0, "ring": 16384}


class FakeSerial:
    def __init__(self, lines):
        self.lines = list(lines)
        self.written = []

    def reset_input_buffer(self):
        pass

    def write(self, data):
        self.written.append(data)

    def readline(self):
        return self.lines.pop(0) if self.lines else b""


STATUS = (b"pwmvid clk=150MHz mode=normal wrap=221 ccr=90 duty=40.54% adc=0 mv=0 stock=90 "
          b"flash=valid rst=hz armed=1 fired=0 auto=0 left=0 now=0\n")


def test_serial_client_framing():
    s = FakeSerial([STATUS, b"ok\n"])
    p = Pico("COMX", opener=lambda **kw: s)
    st = p.status()
    assert st["armed"] == 1 and st["mode"] == "normal" and st["ccr"] == 90 and st["left"] == 0
    assert s.written == [b"v\n"]
    s.lines += [b"err already-armed\n"]
    with pytest.raises(PicoError) as e:
        p.arm(RailParams())
    assert "already-armed" in str(e.value)
    s.lines += [b"duty 40.54%\n", b""]
    with pytest.raises(PicoError):
        p.cmd("d 90")


def test_serial_result_line_of_the_shot():
    s = FakeSerial([STATUS.replace(b"armed=1 fired=0", b"armed=0 fired=1"),
                    b"rail src=1 thr=372 delay=350 width=50 count=3 gap=50 post=300 mask=2 trig=372 "
                    b"lat_us=6 late_us=4 pex0=0 pexrel_us=531 trace=ok skipped=0\n", b"ok\n"])
    p = Pico("COMX", opener=lambda **kw: s)
    res = p.shot_result()
    assert (res["lat_us"], res["late_us"], res["trace"], res["pexrel_us"]) == (6, 4, "ok", 531)


def test_arm_refuses_parameters_the_firmware_would_reject():
    s = FakeSerial([b"ok\n"])
    p = Pico("COMX", opener=lambda **kw: s)
    with pytest.raises(PicoError):
        p.arm(RailParams(thr_mv=99))
    assert s.written == []


def test_sim_pico_mirrors_the_firmware():
    w = sim.SimWorld()
    p = w.pico
    assert p.status()["flash"] == "valid" and p.status()["mode"] == "normal"      # stock CCR stored
    assert p.status()["now"] == 990                                           # the card is powered
    assert p.cmd("a 1 300 350 50 3 50 300 2") == [
        "err rail-already-high (src=1 reads above thr_mv=300; power the card off first)"]
    w.power_off()                                                             # ... and must not be
    assert p.cmd("a 1 300 350 50 3 50 300 2")[0] == (
        "rail armed src=1 thr_mv=300 delay=350 width=50 count=3 gap=50 post=300 mask=2 dip=2")
    assert p.cmd("a 1 300 350 50 3 50 300 2") == ["err already-armed"]
    assert p.cmd("a 9 300 350 50 3 50 300 2") == ["err src-range 0..1"]
    assert p.cmd("a 1 99 350 50 3 50 300 2") == ["err thr-range 100..1200"]
    assert p.cmd("a 1 300 350 50 3 50 60001 2") == ["err post-range 0..60000"]
    assert p.cmd("a 1 300 350 50 3 50 300 2 1") == ["err dip-range 2..218"]
    assert p.cmd("a 9 300 350 50 3 50 300 2 1") == ["err src-range 0..1"]   # fixed fields first
    assert p.cmd("a 1 300 350 50 3 50 300") == ["err usage a <src> <thr_mv> <delay_us> <width_us> "
                                                  "<count> <gap_us> <post_us> <mask> [dip_ccr]"]
    bare = SimPico()                                                   # no stock CCR stored
    assert bare.cmd("a 1 300 350 50 3 50 300 2") == ["err calib-mode (store a stock CCR with 'w' first)"]
    assert bare.cmd("Q 1") == ["err calib-mode (store a stock CCR with 'w' first)"]
    bare.flash = "valid"
    assert bare.cmd("Q 1") == ["err not-armed (arm with 'a' or 'A' first, or pass the a-arguments)"]
    assert bare.cmd("Q 2") == ["err usage Q 1 [n [a-args]] | Q 0"]
    assert bare.cmd("Q 0")[0].startswith("slot auto=0 left=0")
    assert bare.store_stock() == {"ccr": 90, "rst": "hz"}                  # 'w': one call leaves the calibration mode
    assert bare.status()["flash"] == "valid" and bare.status()["mode"] == "normal"
    assert bare.arm(RailParams())["thr_mv"] == 300
    assert p.cmd("y")[0].startswith("err no-glitch-capture (run 'g', or arm with 'a' and power-cycle)")
    assert p.rail_result() is None and p.shot_result() is None
    assert p.rail_result() is None
    assert p.cmd("Q 1 7")[0].startswith("slot auto=1 left=7 ccr=90 src=1 thr_mv=300")
    assert p.status()["auto"] == 1 and p.status()["left"] == 7
    assert p.cmd("Q 0")[0].startswith("slot auto=0 left=0")
    assert p.cmd("a 1 300 350 50 3 50 300 2") == ["err already-armed"]
    assert p.status()["armed"] == 1
    w.power_cycle(None)                            # armed: fires on any power-on, same parameters
    st = p.status()
    assert (st["armed"], st["fired"]) == (0, 1)
    res = p.shot_result()
    assert (res["mask"], res["trace"], res["count"], res["skipped"], res["lat_us"], res["late_us"]) == (
        2, "ok", 3, 0, 4, 4)
    t = p.trace()
    assert t.header["n"] == 3650 and t.header["t0"] == 1500 and t.header["ns_per"] == 2000
    assert len(t.samples) == 3650 and t.samples[1499] >= 360          # rail reached the threshold
    d = 350 // 2                                                    # 2 us per sample
    assert min(t.samples[1500 + d:1500 + d + 125]) < t.samples[1499] * 2 // 3 and max(t.samples) <= 4095
    assert t.us(1500) == 0.0 and t.us(0) == -3000.0 and t.us(3649) == 4298.0
    assert p.cmd("q") == ["err not-armed"]


def test_deferred_arm_waits_for_the_switch_off():
    w = sim.SimWorld()
    p = w.pico
    assert p.status()["armed"] == 0 and p.rail_high          # the card is up and idle
    out = p.deferred_arm(RailParams(src=0, mask=1))
    assert (out["src"], out["mask"], out["thr_mv"]) == (0, 1, 300)
    st = p.status()
    assert (st["armed"], st["waitlow"], st["fired"]) == (1, 1, 0)    # nothing fires while the card is on
    w.power_cycle(None)                        # off, then on: the deferred trigger fires
    st = p.status()
    assert (st["armed"], st["fired"], st["waitlow"]) == (0, 1, 0)
    assert p.shot_result()["mask"] == 1
    p.deferred_arm(RailParams())               # again on a powered card ...
    assert p.disarm() == ["rail disarmed"]
    w.power_cycle(None)
    assert p.status()["fired"] == 0 and w.last["state"] == "clean"   # ... disarmed: a clean cycle


def test_auto_arm_with_arguments_needs_no_armed_trigger():
    p = SimPico()
    p.flash = "valid"
    p.rail_high = True                          # stand is on: 'a' is impossible, 'Q 1 n <a-args>' is not
    slot = p.auto_arm(5, RailParams(src=0, thr_mv=300, delay_us=800, width_us=200, count=1, mask=1))
    assert (slot["auto"], slot["left"], slot["src"], slot["delay"], slot["width"], slot["count"], slot["mask"]) == (
        1, 5, 0, 800, 200, 1, 1)
    st = p.status()
    assert (st["auto"], st["left"], st["armed"]) == (1, 5, 0)   # stored only: nothing is armed now
    assert p.cmd("Q 1 5 0 300 800 200 1 50 300 2 1") == ["err dip-range 2..218"]
    assert p.cmd("Q 1 5 0 300 800") == ["err usage Q 1 n " + RAIL_USAGE]      # too few arguments
    assert p.cmd("Q 1 5 2 300 800 200 1 50 300 2")[0] == "err src-range 0..1"
    assert p.cmd("Q 1 300 800 200 1 50 300 2") == ["err usage Q 1 n " + RAIL_USAGE]   # n forgotten
    try:
        p.auto_arm(5, RailParams(width_us=5000))
        raise AssertionError("out of range accepted")
    except PicoError:
        pass
    assert p.auto_arm_off()["auto"] == 0


def test_arm_refuses_while_the_card_is_powered():
    p = SimPico()
    p.flash = "valid"
    p.rail_high = True
    assert p.cmd("a 1 300 350 50 3 50 300 2") == [
        "err rail-already-high (src=1 reads above thr_mv=300; power the card off first)"]
    assert p.status()["armed"] == 0


def test_an_armed_pico_fires_on_every_power_on():
    w = sim.SimWorld()
    w.power_off()
    w.pico.arm(RailParams())
    w.power_cycle(None)                       # the Pico cannot tell a "clean" cycle from a hunt
    assert w.pico.status()["fired"] == 1 and w.pico.status()["armed"] == 0
    assert w.pico.status()["now"] == 990
    w.power_off()
    w.pico.arm(RailParams())
    assert w.pico.disarm() == ["rail disarmed"] and w.pico.status()["armed"] == 0
    w.power_cycle(None)
    assert w.pico.status()["fired"] == 0 and w.last["state"] == "clean"   # no new shot


def test_shot_seen_too_late_is_not_a_result():
    w = sim.SimWorld()
    w.power_off()
    w.pico.arm(RailParams())
    w.late_fire = True
    w.power_cycle(None)
    assert w.last["state"] == "stock"                     # nothing was output
    assert (w.pico.status()["fired"], w.pico.status()["armed"]) == (1, 0)
    res = w.pico.rail_result()
    assert res["skipped"] == 1 and res["late_us"] == 900 and res["trace"] == "ok"
    assert w.pico.shot_result() is None


def test_clean_cycle_disarms_the_pico():
    w = sim.SimWorld()
    w.power_off()
    w.pico.arm(RailParams())
    w.power_on()
    lines = []
    c = Campaign(w, log=lines.append)
    c._clean_cycle()
    assert w.pico.status()["armed"] == 0 and w.last["state"] == "clean"
    assert any("снимаю" in x for x in lines)
    c._clean_cycle()                                      # already disarmed: nothing to say
    assert sum("снимаю" in x for x in lines) == 1


def test_campaign_does_not_feed_a_shot_without_pulse_to_the_planner():
    w = sim.SimWorld()
    lines = []
    c = Campaign(w, log=lines.append)
    orig = w.power_cycle

    def cycle(glitch=None):
        w.late_fire = w.cycles == 0                        # first cycle: the crossing is seen too late
        return orig(glitch)

    w.power_cycle = cycle
    r = c.run()
    assert r.shots[0].fired is False
    assert all(s.fired for s in r.shots[1:])
    assert len(c.planner.seen) == sum(1 for s in r.shots if s.fired)
    assert any("не засчитан" in x for x in lines)


def test_campaign_stops_when_the_pico_never_fires():
    w = sim.SimWorld()
    w.no_fire = True
    lines = []
    r = Campaign(w, log=lines.append).run()
    assert r.outcome == "pico-never-fired"
    assert w.pico.status()["armed"] == 0 and r.shots == []


def test_real_world_arms_only_after_the_rail_is_low():
    """On real hardware the card is powered while the tool decides the next shot;
    the firmware refuses 'a' then, so the cycle must be power off -> arm -> power on."""
    from fix90.campaign import RealWorld

    events = []

    class Bar:
        label = "fake"
        writable = False

        def close(self):
            pass

        def rd32(self, addr):
            return 0xB72000A1

    class Pic(SimPico):
        def cmd(self, line):
            events.append(line)
            return SimPico.cmd(self, line)

    w = RealWorld("0000:01:00.0", "COMX", "GPU-x", poll_s=0)
    w.bar, w.pico = Bar(), Pic()
    w.pico.flash = "valid"
    w.timeout_s = 0.5                                   # a stuck wait must fail the test, not hang it

    def open_bar():
        w.bar = Bar()                                   # the card is back: a fresh mapping answers
    w._open_bar = open_bar

    def prompt(text):
        events.append("prompt " + text.split()[0])
        if text.startswith("ВЫКЛЮЧИТЕ"):
            w.pico.rail_high, w.pico.now = False, 0          # the operator switched the card off

    w.prompt = prompt
    w.pico.rail_high, w.pico.now = True, 990                 # the card is up
    cfg = RailParams()
    info = w.power_cycle(cfg)
    assert info == {"cmd": cfg.cmd()}
    assert events == ["prompt ВЫКЛЮЧИТЕ", "v", "a " + cfg.cmd()[2:], "prompt Pico", "v"]   # last 'v': Pico is back
    assert w.pico.cfg == cfg and w.pico.status()["armed"] == 1
    # the rail stays high (the operator pressed Enter without switching off): arm is never sent
    events.clear()
    w.pico.now = 990                                          # the card is powered again
    w.prompt = lambda text: events.append("prompt")
    w.pico.arm = lambda c: events.append("ARM")
    w.timeout_s = 0.05
    with pytest.raises(TimeoutError) as e:
        w.power_cycle(cfg)
    assert "rail did not go low" in str(e.value) and "ARM" not in events


def _s3_world(events, lines, tmp_path, pause_s=0, until=None):
    """S3World on the simulator Pico: the fake suspend plays the power cycle of the card
    inside the host's sleep (rails fall, rails return, an armed trigger fires)."""
    from fix90.campaign import S3World

    class Bar:
        label = "fake"
        writable = False

        def close(self):
            pass

        def rd32(self, addr):
            return 0xB72000A1

    class Pic(SimPico):
        def cmd(self, line):
            events.append(line)
            return SimPico.cmd(self, line)

    def suspend():
        events.append("S3")
        w.pico.rail_high, w.pico.now = False, 0               # the rails fall
        w.pico.rail_high, w.pico.now = True, 990              # the resume: the rails are back
        if w.pico.armed:                                       # an armed trigger fires on that
            w.pico.armed, w.pico.fired, w.pico.wait_low = False, True, False
            w.pico.result = ("src=0 thr_mv=300 delay=0 width=100 count=3 gap=20 post=300 mask=1 "
                             "trig=372 lat_us=4 late_us=4 pex0=0 pexrel_us=180 trace=ok skipped=0")
            w.pico.trace_data = ["trace n=16 first=0 t0=8 ns_per=2000 over=0 ring=16384"] + ["3BC"] * 2
        return 90.0

    def open_bar():
        w.bar = Bar()                                          # the card is back: a fresh mapping answers
        return w.bar

    w = S3World("0000:01:00.0", "COMX", "GPU-x", poll_s=0, dwell_s=90, pause_s=pause_s, until=until,
                suspend=suspend, log=lines.append)
    w.RTC_WAKEALARM = str(tmp_path / "wakealarm")              # the alarm is cleared after every resume
    w.bar, w.pico = Bar(), Pic()
    w.pico.flash = "valid"
    w.pico.rail_high, w.pico.now = True, 990                  # the card is up
    w._open_bar = open_bar
    return w


def test_s3_world_arms_then_sleeps_without_the_flash_slot(tmp_path):
    """--cycle s3: the stand is suspended to RAM; the card loses its power and the Pico
    keeps it.  The trigger is armed ('A') right before the sleep; the flash slot stays
    untouched, because a slot would fire by itself on a boot the campaign cannot see."""
    events, lines = [], []
    w = _s3_world(events, lines, tmp_path)
    cfg = RailParams()
    info = w.power_cycle(cfg)
    assert events == ["A " + cfg.cmd()[2:], "S3", "v"]           # 'v': the Pico answers after the resume
    assert info == {"cmd": cfg.cmd(), "s3_s": 90.0, "cycle": 1}
    st = w.pico.status()
    assert st["fired"] == 1 and st["armed"] == 0 and st["auto"] == 0 and st["left"] == 0
    assert any("S3 1" in x for x in lines)
    with open(w.RTC_WAKEALARM) as f:
        assert f.read() == "0\n"                              # no alarm left behind


def test_s3_world_clean_cycle_clears_the_slot_and_disarms(tmp_path):
    events, lines = [], []
    w = _s3_world(events, lines, tmp_path)
    w.pico.rail_high = False
    w.pico.cmd("a " + RailParams().args())
    w.pico.cmd("Q 1")
    w.pico.rail_high = True
    events.clear()
    assert w.power_cycle(None) == {"cmd": None, "s3_s": 90.0, "cycle": 1}
    assert events == ["Q 0", "v", "q", "S3", "v"]            # slot, trigger, and only then the sleep
    st = w.pico.status()
    assert st["fired"] == 0 and st["armed"] == 0 and st["auto"] == 0


def test_s3_world_release_and_stop_file(tmp_path):
    from fix90.campaign import StopHunt

    events, lines = [], []
    w = _s3_world(events, lines, tmp_path)
    w.stop_file = str(tmp_path / "STOP")
    w.pico.cmd("A " + RailParams().args())
    w.pico.cmd("Q 1")
    w.release()
    assert events[-2:] == ["Q 0", "q"]
    st = w.pico.status()
    assert st["auto"] == 0 and st["armed"] == 0
    events.clear()
    w.release()                                              # already free: nothing is sent
    assert events == ["v"]
    (tmp_path / "STOP").write_text("")
    with pytest.raises(StopHunt) as e:
        w.power_cycle(RailParams())
    assert "stop file" in str(e.value) and "S3" not in events


def test_s3_world_pauses_awake_before_each_cycle_and_keeps_the_deadline(tmp_path, monkeypatch):
    """Control: after the first cycle every next one waits pause_s with the stand awake
    (a window to stop it), and a passed deadline ends the hunt before anything is armed."""
    from fix90 import campaign as camp
    from fix90.campaign import StopHunt

    events, lines, slept = [], [], []
    monkeypatch.setattr(camp.time, "sleep", lambda s: slept.append(s))
    monkeypatch.setattr(camp.time, "time", lambda: 1000.0)
    w = _s3_world(events, lines, tmp_path, pause_s=7, until=1500.0)
    w.power_cycle(RailParams())
    w.power_cycle(RailParams())
    assert slept == [7.0] and w.cycles == 2                    # no pause before the very first cycle
    monkeypatch.setattr(camp.time, "time", lambda: 1500.0)
    events.clear()
    with pytest.raises(StopHunt) as e:
        w.power_cycle(RailParams())
    assert "deadline" in str(e.value) and events == [] and w.cycles == 2
    with pytest.raises(ValueError):
        _s3_world(events, lines, tmp_path, pause_s=-1)


def test_s3_suspend_programs_the_rtc_alarm_and_sleeps_deep(tmp_path, monkeypatch):
    import builtins
    import io
    from fix90 import campaign as camp

    rtc, state, mode = (str(tmp_path / n) for n in ("wakealarm", "state", "mem_sleep"))
    log, clock, real_open = [], {"t": 1000.0, "mode": "[s2idle] deep\n"}, builtins.open

    class W(io.StringIO):
        def __init__(self, path):
            super().__init__()
            self.path = path

        def write(self, text):
            log.append((self.path, text))
            if self.path == state:
                clock["t"] += 90.0                            # the host sleeps inside this write
            return len(text)

    def fake_open(path, fmode="r", *a, **k):
        path = str(path)
        if path in (rtc, state, mode):
            if "w" in fmode:
                return W(path)
            return io.StringIO(clock["mode"] if path == mode else "freeze mem disk\n")
        return real_open(path, fmode, *a, **k)

    monkeypatch.setattr(builtins, "open", fake_open)
    monkeypatch.setattr(camp.time, "time", lambda: clock["t"])
    w = camp.S3World("0000:01:00.0", "COMX", "GPU-x", dwell_s=45)
    for name, path in (("RTC_WAKEALARM", rtc), ("POWER_STATE", state), ("MEM_SLEEP", mode)):
        monkeypatch.setattr(camp.S3World, name, path)
    assert w._suspend_to_ram() == 90.0
    assert log == [(mode, "deep\n"), (rtc, "0\n"), (rtc, "+45\n"), (state, "mem\n")]
    log.clear()
    clock["mode"] = "s2idle [deep]\n"
    w._suspend_to_ram()
    assert log == [(rtc, "0\n"), (rtc, "+45\n"), (state, "mem\n")]     # already deep: the mode is left alone
    with pytest.raises(ValueError):
        camp.S3World("0000:01:00.0", "COMX", "GPU-x", dwell_s=5)


def test_campaign_opens_a_real_pico_on_first_use():
    """RealWorld keeps its Pico closed until first use, so campaign code must ask the
    world for it: world.pico alone is None on real hardware (the first unattended run
    on the stand stopped right there, before anything was armed)."""
    from fix90.campaign import RealWorld

    w = RealWorld("0000:01:00.0", "COMX", "GPU-x", log=lambda s: None)
    w._open_pico = lambda: setattr(w, "pico", SimPico(pd="direct"))
    c = Campaign(w, pd="direct")
    assert w.pico is None and c._pico() is w.pico
    assert c._pico().status()["pd"] == "direct"
    lines = []
    w = sim.SimWorld(seed=1, pd="direct")
    assert Campaign(w, pd="direct", log=lines.append)._pico() is w.pico   # the simulator: same object
    # ... and the same for BAR0: the first classification opens the mapping itself
    model = sim.SimWorld(seed=1)
    w = RealWorld("0000:01:00.0", "COMX", "GPU-x", log=lambda s: None)
    w._open_bar = lambda: setattr(w, "bar", model.bar0()) or w.bar
    assert w.bar is None
    reads, v = Campaign(w, log=lambda s: None)._classify()
    assert v.state == "stock" and w.bar is not None


def test_real_world_restores_a_dead_bar_after_a_power_cycle():
    """After a power cycle the card's config space is blank: BAR0 reads all ones until the
    upstream restore_config (BAR0 address + PCI_COMMAND.MEMORY) has run."""
    from fix90 import campaign as camp

    state = {"alive": False}
    calls, made, lines = [], [], []

    class Dead:
        label = "dead"
        writable = False

        def __init__(self):
            self.closed = 0

        def rd32(self, addr):
            return 0xB72000A1 if state["alive"] else 0xFFFFFFFF

        def close(self):
            self.closed += 1

    def open_bar():
        w.bar = Dead()
        made.append(w.bar)
        return w.bar

    def restore(bdf):
        calls.append(bdf)
        state["alive"] = True
        return True

    w = camp.RealWorld("0000:01:00.0", "COMX", "GPU-x", log=lines.append, restore=restore)
    w._open_bar = open_bar
    assert w._card_back() is True                        # dead mapping -> restore -> live mapping
    assert calls == ["0000:01:00.0"] and len(made) == 2 and made[0].closed == 1
    assert any("восстановлен" in x for x in lines)
    assert w._card_back() is True and calls == ["0000:01:00.0"] and len(made) == 3
    assert made[2].closed == 0                           # a live mapping stays mapped
    state["alive"] = False
    w.restore_decode = False
    assert w._card_back() is False and len(made) == 4    # off: all ones is simply "the card is away"
    w.restore_decode = True
    w._restore_fn = lambda bdf: (_ for _ in ()).throw(RuntimeError("has a driver bound"))
    assert w._card_back() is False and any("restore_config" in x for x in lines)
    assert camp.load_restore_config().__name__ == "restore_config"   # the upstream function is importable
