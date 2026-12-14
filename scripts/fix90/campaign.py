"""Campaign: baseline -> cold-cycle hunt -> golden -> pretest -> burn -> permanence.

The glitch is a bootstrap only.  A shot is one cold power cycle with the Pico
armed; the result is classified from register reads and journalled.  The planner
sweeps rail x delay at a pulse width, brackets the transition between "too
shallow" and "too deep" and adjusts the pulse area until a golden window shows.
Only then does the burner run, and only with --execute (or in the simulator).

Who removes the card's power is the world's business: RealWorld asks the
operator, S3World suspends the whole stand to RAM (the card loses its power,
the host and the Pico keep theirs) and wakes it by the RTC alarm.

hunt_only looks for the window and nothing else: a card whose booter gate is
already open is not "already-fixed", and on golden the campaign stops and
leaves the card as it is - no pretest, no burn, even with --execute.
"""
from __future__ import annotations

import os
import time
from dataclasses import asdict, dataclass, field

from . import classify as cl
from . import ga102kf as kf
from .bar0 import Bar0Error, SysfsBar0
from .burn import Burner, Journal
from .fuseregs import FuseRegs
from .pico import Pico, PicoError, RailParams

LOW = ("stock", "under", "warm")
HIGH = ("over", "lost", "poison")


def load_restore_config():
    """Upstream glitch/ga102_classify.py :: restore_config(bdf).

    A power cycle leaves an unbound card with a blank config space: no BAR, no
    memory decode, so resource0 reads all ones.  restore_config writes the BAR0
    address that sysfs still holds back into config space and sets only
    PCI_COMMAND.MEMORY; it refuses while a driver is bound.  fix90 itself never
    writes config space."""
    import importlib.util
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        "glitch", "ga102_classify.py")
    spec = importlib.util.spec_from_file_location("ga102_classify_upstream", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.restore_config


@dataclass
class Shot:
    n: int
    params: dict
    state: str
    detail: str = ""
    fired: bool = True             # False: the actuators did not move, the shot told nothing


class Planner:
    """Deterministic search for the Goldilocks band."""

    def __init__(self, rails=(2, 1), delays=(0, 100, 200, 300, 400, 500, 700, 900),
                 width=100, count=3, thr_mv=300, min_gap=20):
        self.rails = tuple(rails)
        self.delays = tuple(delays)
        self.thr_mv = thr_mv
        self.min_gap = min_gap
        self.seen = {}                     # (mask, width, count, delay) -> state
        self.levels = {r: [(width, count)] for r in rails}
        self.why = ""

    @staticmethod
    def key(p):
        return (p.mask, p.width_us, p.count, p.delay_us)

    def make(self, mask, width, count, delay):
        return RailParams(src=1 if mask & 2 else 0, thr_mv=self.thr_mv, delay_us=delay,
                          width_us=width, count=count, mask=mask)

    def record(self, p, state):
        self.seen[self.key(p)] = state

    def _group(self, mask, width, count):
        pts = sorted((d, s) for (m, w, c, d), s in self.seen.items() if (m, w, c) == (mask, width, count))
        return pts

    def _bracket(self):
        """Midpoint of the narrowest shallow/deep transition that is still worth splitting."""
        best = None
        for mask in self.rails:
            for width, count in self.levels[mask]:
                pts = self._group(mask, width, count)
                for (d0, s0), (d1, s1) in zip(pts, pts[1:]):
                    lo_hi = (s0 in LOW and s1 in HIGH) or (s0 in HIGH and s1 in LOW)
                    if not lo_hi or d1 - d0 < 2 * self.min_gap:
                        continue
                    mid = (d0 + d1) // 2
                    if (mask, width, count, mid) in self.seen:
                        continue
                    if best is None or d1 - d0 < best[0]:
                        best = (d1 - d0, mask, width, count, mid)
        return best

    def _add_levels(self):
        """After a complete sweep, move the pulse area in the direction the results point."""
        added = False
        for mask in self.rails:
            for width, count in list(self.levels[mask]):
                pts = self._group(mask, width, count)
                if len(pts) < len(self.delays):
                    continue
                states = [s for _, s in pts]
                new = None
                if all(s in HIGH for s in states):
                    new = (max(10, width // 2), count)
                elif "hit" in states and not any(s in HIGH for s in states):
                    new = (min(2000, width * 3 // 2), count)
                elif all(s in LOW for s in states) and width < 2000:
                    new = (min(2000, width * 2), count)
                if new and new not in self.levels[mask]:
                    self.levels[mask].append(new)
                    added = True
        return added

    def next(self):
        """Next shot and the reason, or None when the planner is out of ideas."""
        if any(s == "golden" for s in self.seen.values()):
            return None
        b = self._bracket()
        if b:
            gap, mask, width, count, mid = b
            self.why = "bracket: midpoint of a %d us shallow/deep transition" % gap
            return self.make(mask, width, count, mid)
        while True:
            for mask in self.rails:
                for width, count in self.levels[mask]:
                    for d in self.delays:
                        p = self.make(mask, width, count, d)
                        if self.key(p) not in self.seen:
                            self.why = "sweep rail=%s width=%d count=%d" % (
                                {1: "NVVDD", 2: "MSVDD"}.get(mask, hex(mask)), width, count)
                            return p
            if not self._add_levels():
                return None


class RealWorld:
    """Real card (sysfs BAR0) + serial Pico; the operator does every power cycle."""

    sim = False

    def __init__(self, bdf, port, uuid, open_rw=False, prompt=input, poll_s=2.0, timeout_s=900, log=print,
                 restore_decode=True, restore=None):
        self.bdf = bdf.lower()
        self.restore_decode = restore_decode
        self._restore_fn = restore
        self.port = port
        self.uuid = uuid
        self.open_rw = open_rw
        self.prompt = prompt
        self.poll_s = poll_s
        self.timeout_s = timeout_s
        self.log = log
        self.bar = None
        self.pico = None
        self.fuse = FuseRegs(_Reopening(self))

    def _open_bar(self):
        self.bar = SysfsBar0(self.bdf, open_rw=self.open_rw)
        return self.bar

    def _open_pico(self):
        self.pico = Pico(self.port)

    def _close_bar(self):
        """Drop the BAR0 mapping: after a power cycle it may cover a stale address."""
        if self.bar is not None:
            try:
                self.bar.close()
            except (AttributeError, Bar0Error, OSError):
                pass
            self.bar = None

    def _restore(self):
        if self._restore_fn is None:
            self._restore_fn = load_restore_config()
        return self._restore_fn

    def _pico(self):
        if self.pico is None:
            self._open_pico()
        return self.pico

    def power_cycle(self, glitch=None):
        """The operator switches the card's power; the host and the Pico stay on.
        A shot arms the trigger only while the rail is low (the firmware refuses
        otherwise), so the cycle is: power off -> arm -> power on."""
        self._close_bar()                    # the old mapping cannot outlive the cycle
        if glitch is None:
            self.prompt("Холодный цикл БЕЗ глича (Pico не взведён). Выключите питание карты не менее чем "
                        "на 10 с, включите и нажмите Enter, когда карта появится в lspci.")
            self._wait(self._card_back, "card did not come back")
            self._wait(self._pico_back, "Pico did not come back")
            return {"cycle": "clean"}
        self.prompt("ВЫКЛЮЧИТЕ питание карты (только карты: хост и Pico должны остаться под питанием) "
                    "не менее чем на 10 с и нажмите Enter.")
        self._wait(lambda: self._rail_low(glitch.thr_mv), "rail did not go low (sense wire, or thr_mv too low)")
        self._pico().arm(glitch)
        cmd = glitch.cmd()
        self.prompt("Pico взведён: %s. ВКЛЮЧИТЕ питание карты. Enter - когда карта появится в lspci." % cmd)
        self._wait(self._card_back, "card did not come back")
        self._wait(self._pico_back, "Pico did not come back")
        return {"cmd": cmd}

    def _rail_low(self, thr_mv):
        """True while the NVVDD sense reads below 3/4 of the trigger threshold."""
        try:
            st = self._pico().status()
        except (PicoError, OSError, AttributeError):
            return False
        return st.get("now", 4095) < thr_mv * 4095 // 3300 * 3 // 4

    def _card_back(self):
        """True when a fresh BAR0 mapping answers with the GA10x arch byte.  A mapping that
        only "does not raise" is not enough: all ones means the card is away or
        its memory decode is off."""
        try:
            self._open_bar()
            if kf.link_ok(self.bar.rd32(0)):
                return True
        except (Bar0Error, OSError):
            pass
        self._close_bar()
        if not self.restore_decode:
            return False
        try:
            back = self._restore()(self.bdf)           # BAR0 + PCI_COMMAND.MEMORY, nothing else
        except Exception as e:                         # driver bound / no permission / no device
            self.log("restore_config: %s: %s" % (type(e).__name__, e))
            return False
        if not back:
            return False
        try:
            self._open_bar()
            if kf.link_ok(self.bar.rd32(0)):
                self.log("BAR0 не отвечал после цикла: восстановлен (BAR0 и бит MEMORY в config space)")
                return True
        except (Bar0Error, OSError):
            pass
        self._close_bar()
        return False

    def _pico_back(self):
        """The Pico answers 'v'.  Whether it fired is known only to the caller:
        a shot that did not happen is reported there, not waited for here."""
        try:
            if self.pico is None:
                self._open_pico()
            self.pico.status()
            return True
        except (PicoError, OSError, AttributeError):
            self.pico = None
            return False

    def _wait(self, probe, message):
        deadline = time.monotonic() + self.timeout_s
        while time.monotonic() < deadline:
            if probe():
                return
            time.sleep(self.poll_s)
        raise TimeoutError("%s within %d s" % (message, self.timeout_s))


class StopHunt(Exception):
    """The hunt ends between two shots: the operator created the stop file."""


class S3World(RealWorld):
    """The whole stand is suspended to RAM (deep S3) and wakes by the RTC alarm.

    In S3 the card loses its power - a cold power-on for it - while the host
    keeps its memory and this process and the Pico keeps the USB standby
    power, so a trigger armed with 'A' right before the suspend fires on the
    next rise of the rail.  Nobody is asked anything.

    Bounded by construction: a shot budget, a wall-clock deadline (--until),
    a stop file, and a pause awake before every cycle, so the stand is always
    reachable long enough to be stopped.  The flash slot is never used: a slot
    would fire by itself on a boot this process cannot see.  If a board cuts
    the USB power in S3, the deferred trigger is simply lost and the campaign
    ends with pico-never-fired."""

    RTC_WAKEALARM = "/sys/class/rtc/rtc0/wakealarm"
    POWER_STATE = "/sys/power/state"
    MEM_SLEEP = "/sys/power/mem_sleep"

    def __init__(self, *args, dwell_s=90, pause_s=20, until=None, suspend=None, stop_file=None, **kwargs):
        super().__init__(*args, **kwargs)
        if not 10 <= dwell_s <= 3600:
            raise ValueError("dwell_s=%r: 10..3600 s" % (dwell_s,))
        if pause_s < 0:
            raise ValueError("pause_s=%r: >= 0" % (pause_s,))
        self.dwell_s = dwell_s
        self.pause_s = pause_s
        self.deadline = until                  # epoch seconds or None
        self.stop_file = stop_file
        self.cycles = 0
        self._suspend = suspend or self._suspend_to_ram

    def power_cycle(self, glitch=None):
        if self.stop_file and os.path.exists(self.stop_file):
            raise StopHunt("stop file %s" % self.stop_file)
        if self.deadline and time.time() >= self.deadline:
            raise StopHunt("deadline %s" % time.strftime("%H:%M", time.localtime(self.deadline)))
        if self.cycles and self.pause_s:
            time.sleep(self.pause_s)          # a window in which the stand can be stopped
        self._close_bar()                    # the old mapping cannot outlive the cycle
        pico = self._pico()
        if glitch is None:
            pico.auto_arm_off()
            if pico.status().get("armed") == 1:
                pico.disarm()
            cmd = None
        else:
            pico.deferred_arm(glitch)
            cmd = glitch.cmd()
        self.cycles += 1
        slept = self._suspend()
        with open(self.RTC_WAKEALARM, "w") as f:
            f.write("0\n")                   # no alarm left behind
        self.log("S3 %d: карта была без питания %.0f с" % (self.cycles, slept))
        self._wait(self._card_back, "card did not come back")
        self._wait(self._pico_back, "Pico did not come back")
        return {"cmd": cmd, "s3_s": round(slept, 1), "cycle": self.cycles}

    def release(self):
        """After the campaign: no armed trigger and nothing in the flash slot,
        so the next power-on of the card is a clean one."""
        try:
            st = self._pico().status()
            if st.get("auto") == 1:
                self._pico().auto_arm_off()
                self.log("слот авто-взведения очищен")
            if st.get("armed") == 1:
                self._pico().disarm()
                self.log("триггер снят со взведения")
        except (PicoError, OSError, AttributeError) as e:
            self.log("НЕ УДАЛОСЬ ОСВОБОДИТЬ PICO: %s" % e)

    def _suspend_to_ram(self):
        """RTC wakealarm in dwell_s seconds, then 'mem': the write returns when
        the host has resumed.  The sleep mode must be 'deep' (S3): in s2idle
        the card keeps its power and nothing is cycled."""
        with open(self.MEM_SLEEP) as f:
            mode = f.read()
        if "[deep]" not in mode:
            with open(self.MEM_SLEEP, "w") as f:
                f.write("deep\n")
        for text in ("0\n", "+%d\n" % self.dwell_s):
            with open(self.RTC_WAKEALARM, "w") as f:
                f.write(text)
        t = time.time()                       # monotonic stops while the host sleeps
        with open(self.POWER_STATE, "w") as f:
            f.write("mem\n")
        return time.time() - t


class _Reopening:
    """BAR0 facade that survives a re-enumeration of the card."""

    def __init__(self, world):
        self.world = world

    def _bar(self):
        """A mapping opened on first use: on real hardware nothing has opened BAR0
        before the campaign's first read."""
        if self.world.bar is None:
            self.world._open_bar()
        return self.world.bar

    @property
    def label(self):
        return self.world.bar.label if self.world.bar else self._bar().label

    def rd32(self, addr):
        return self._bar().rd32(addr)

    def wr32(self, addr, value):
        self._bar().wr32(addr, value)

    def write_file(self, name, text):
        self._bar().write_file(name, text)


@dataclass
class CampaignReport:
    plan: str
    sim: bool
    baseline: str = ""
    shots: list = field(default_factory=list)
    outcome: str = ""
    pretest: dict = field(default_factory=dict)
    burn: dict = field(default_factory=dict)
    permanence: dict = field(default_factory=dict)
    journal: str = ""

    def as_dict(self):
        return asdict(self)


class Campaign:
    def __init__(self, world, plan="row200", journal=None, execute=False, budget=40,
                 planner=None, log=print, confirm=None, pd=None, hunt_only=False):
        self.world = world
        self.hunt_only = hunt_only
        self.pd = pd                # 'gate' | 'direct': wiring the board must have
        self.plan = plan
        self.journal = journal or Journal(None)
        self.execute = execute
        self.budget = budget
        self.planner = planner or Planner()
        self.log = log
        self.confirm = confirm
        self.report = CampaignReport(plan, sim=bool(getattr(world, "sim", False)))

    def _pico(self):
        """The world's Pico.  A real one is opened on first use; the simulator's exists
        from the start.  Campaign code must come here: world.pico alone is None on
        real hardware until something opened it."""
        opener = getattr(self.world, "_pico", None)
        return opener() if callable(opener) else self.world.pico

    def _classify(self, rows=()):
        """Register snapshot + verdict.  Rows are extra evidence: with BAR0 open
        read-only (no --execute) their read commands are refused, and the
        classification runs on the registers alone."""
        try:
            reads = cl.snapshot(self.world.fuse, rows=rows)
        except Bar0Error as e:
            if "read-only" not in str(e):
                raise
            reads = cl.snapshot(self.world.fuse)
        return reads, cl.classify(reads)

    def run(self):
        r = self.report
        r.journal = getattr(self.journal, "path", "") or ""
        self.journal.event("start", plan=self.plan, sim=r.sim, execute=self.execute)
        st = self._pico().status()
        if self.pd and st.get("pd") != self.pd:
            r.outcome = "wrong-firmware"
            r.baseline = ("прошивка сообщает pd=%r, плата собрана как %r: прошить нужный UF2"
                          % (st.get("pd"), self.pd))
            self.log(r.baseline)
            self.journal.event("wrong-firmware", want=self.pd)
            return r
        try:
            reads, v0 = self._classify()
        except (Bar0Error, OSError) as e:
            r.outcome = "card-unreadable"
            r.baseline = str(e)
            return r
        r.baseline = v0.summary()
        self.log("исходное состояние: %s" % v0.summary())
        if v0.state == "lost":
            self._clean_cycle()
            reads, v0 = self._classify()
            r.baseline = v0.summary()
        if v0.booter_ok and not self.hunt_only:
            r.outcome = "already-fixed"
            return r
        if v0.state == "golden" and v0.golden_for(self.plan):
            self.log("окно уже открыто без глича - это ненормально, останов")
            r.outcome = "window-open-without-glitch"
            return r
        golden_reads = self._hunt()
        if golden_reads is None:
            r.outcome = r.outcome or "no-window"     # _hunt names its own reasons
            return r
        if self.hunt_only:
            self.log("окно открыто; --hunt-only: ни предтеста, ни прожига. Карта не циклируется, "
                     "пока не будет указания: окно живёт до следующего старта карты.")
            self.journal.event("golden", hunt_only=True, reads=golden_reads)
            return r
        return self._finish(golden_reads)

    def _clean_cycle(self):
        """Cold boot without any glitch.  An armed Pico would fire on it, so the
        Pico is disarmed first (an auto-arm stored with 'Q 1' is the operator's)."""
        pico = self._pico()
        if pico is not None:
            try:
                if pico.status().get("armed") == 1:
                    self.log("Pico взведён - снимаю перед чистым циклом")
                    pico.disarm()
            except (PicoError, OSError, AttributeError):
                pass
        return self.world.power_cycle(None)

    def _hunt(self):
        r = self.report
        n = 0
        while n < self.budget:
            params = self.planner.next()
            if params is None:
                self.log("планировщик исчерпал варианты")
                return None
            why = self.planner.why
            try:
                info = self.world.power_cycle(params)      # the world arms the trigger
            except StopHunt as e:
                r.outcome = "stopped (%s)" % e
                return None
            except TimeoutError as e:
                r.outcome = "timeout: %s" % e
                return None
            except (PicoError, OSError, AttributeError) as e:
                r.outcome = "pico-unavailable: %s" % e
                return None
            n += 1
            try:
                pico = self._pico()
                shot = pico.shot_result()
                res = pico.rail_result()
            except (PicoError, OSError, AttributeError) as e:
                r.outcome = "pico-unavailable: %s" % e
                return None
            try:
                reads, v = self._classify(rows=range(187, 203))
                state, detail = v.state, v.summary()
            except (Bar0Error, OSError) as e:
                reads, state, detail = {}, "lost", str(e)
            try:
                trace = self._pico().trace().summary()
            except (PicoError, OSError, AttributeError):
                trace = None
            self.journal.event("shot", n=n, params=params.as_dict(), state=state, detail=detail,
                               why=why, power=info, fired=shot is not None, pico=res,
                               reads={k: v if isinstance(v, (int, str, bool, type(None))) else str(v)
                                      for k, v in reads.items()},
                               trace=trace)
            if shot is None:
                # The actuators did not move: this cycle says nothing about the
                # parameters and is not fed to the planner.
                if res is None:
                    self.log("Pico не сработал (порог не достигнут) - снимаю с взведения")
                    try:
                        pico.disarm()
                    except (PicoError, OSError, AttributeError):
                        pass
                    r.outcome = "pico-never-fired"
                    return None
                self.log("выстрел %2d не засчитан: импульса не было (late_us=%s)" % (n, res.get("late_us")))
                r.shots.append(Shot(n, params.as_dict(), state, detail, fired=False))
                if state in ("lost", "poison"):
                    self.log("карта потеряна/отравлена: чистый холодный цикл")
                    self._clean_cycle()
                continue
            self.planner.record(params, state)
            r.shots.append(Shot(n, params.as_dict(), state, detail))
            self.log("выстрел %2d  %s  -> %-6s %s" % (n, _short(params), state, detail.split("  ", 1)[-1]))
            if state == "golden" and cl.classify(reads).golden_for(self.plan):
                r.outcome = "golden"
                return reads
            if state in ("lost", "poison"):
                self.log("карта потеряна/отравлена: чистый холодный цикл")
                self._clean_cycle()
        return None

    def _finish(self, golden_reads):
        r = self.report
        v = cl.classify(golden_reads)
        self.log("GOLDEN: %s" % v.summary())
        io = self.world.fuse.io
        if hasattr(io, "inner"):
            io = io.inner
        elif hasattr(io, "world"):
            io = self.world.bar
        burner = Burner(io, self.plan, self.journal, uuid=getattr(self.world, "uuid", None),
                        bdf=getattr(self.world, "bdf", None), execute=self.execute,
                        confirm=self.confirm)
        pre = burner.pretest()
        r.pretest = pre
        self.log("предтест (%s): %s" % (pre.get("mode"), "ok" if pre.get("ok") else "FAIL %s" % pre.get("error")))
        if not pre.get("ok"):
            r.outcome = "pretest-failed"
            return r
        rep = burner.run()
        r.burn = rep.as_dict()
        self.log("прожиг: %s %s" % (rep.status, rep.reasons))
        if rep.status != "programmed+verified":
            r.outcome = "burn-" + rep.status
            return r
        self._clean_cycle()                              # cold boot without any glitch
        reads, v = self._classify(rows=range(187, 203))
        ok = v.booter_ok
        r.permanence = {"state": v.state, "spare4": "0x%X" % (v.spare4 or 0), "booter_ok": ok}
        self.journal.event("permanence", **r.permanence)
        r.outcome = "fixed" if ok else "not-permanent"
        self.log("проверка постоянства (холодный старт без глича): SPARE_4=0x%X -> %s"
                 % (v.spare4 or 0, " booter открыт" if ok else "ЗАКРЫТ"))
        return r


def _short(p):
    return "rail=%s w=%d n=%d gap=%d d=%d" % ({1: "NV", 2: "MS", 3: "NV+MS"}.get(p.mask, p.mask),
                                              p.width_us, p.count, p.gap_us, p.delay_us)
