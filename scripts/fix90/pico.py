"""Pico glitcher link: serial client, firmware command contract, in-memory twin.

New firmware function (this fork): a *rail-edge trigger* for cold power-on.
    a <src> <thr_mv> <delay_us> <width_us> <count> <gap_us> <post_us> <mask> [dip_ccr]
  The Pico waits for the selected rail (src 0 = NVVDD, 1 = MSVDD, seen through
  the ADC) to cross thr_mv, then waits delay_us and outputs <count> dips of
  width_us separated by gap_us on the actuators in <mask>
  (1 = NVVDD REFIN pull-down, 2 = MSVDD REFIN pull-down, 4 = PWMVID, legacy).
  The Pico never touches PEX_RST* in this mode.  It fires once per arm; a crossing
  seen more than 500 us after it happened (late_us) is not fired at all
  (skipped=1), and the Pico disarms itself either way.
    A <same args>    like 'a', but a rail that is high now is accepted: the trigger
                 waits for the card to be switched off, then fires on the next power-on
                 (a Pico that keeps its power while the stand is switched off)
    q            disarm
    Q 1 [n] | Q 0   store/clear the armed configuration as an auto-arm for n boots
    Q 1 n <a-args>   store an auto-arm without an armed trigger: for a Pico that boots
                 together with the stand and arms itself before USB is up
    v            status; carries armed=/fired=/auto=/left=/now=/waitlow= and, after a
                 shot, the "rail ..." result line
    y            ADC capture around the trigger
Every command ends with "ok" or "err <reason>", as in the upstream firmware.

RailParams is the single definition of the command: the serial client, the
simulator and the planner all use it.
"""
from __future__ import annotations

import re
import time
from dataclasses import asdict, dataclass

# Same numbers as the RAIL_* defines in firmware/90hx/pwmvid.c.
CCR_MIN, CCR_MAX = 2, 219                  # PWMVID dip CCR: valid range CCR_MIN..CCR_MAX-1
RAIL_LIMITS = {"src": (0, 1), "thr_mv": (100, 1200), "delay_us": (0, 5000), "width_us": (1, 2000),
               "count": (1, 16), "gap_us": (0, 5000), "post_us": (0, 60000), "mask": (1, 7)}
DIP_LIMIT = (CCR_MIN, CCR_MAX - 1)
RAIL_FIELDS = ("src", "thr_mv", "delay_us", "width_us", "count", "gap_us", "post_us", "mask")
RAIL_USAGE = "a <src> <thr_mv> <delay_us> <width_us> <count> <gap_us> <post_us> <mask> [dip_ccr]"
RAIL_LATE_MAX_US = 500                     # later than this: the shot is not fired
RAIL_RESULT_KEYS = ("src", "thr", "delay", "width", "count", "gap", "post", "mask", "trig", "lat_us",
                    "late_us", "pex0", "pexrel_us", "trace", "skipped")


class UsageError(ValueError):
    """Not a rail-arm command at all."""


class FieldRangeError(ValueError):
    """A fixed argument is outside its RAIL_LIMITS; str(e) is the firmware's text."""


class DipRangeError(ValueError):
    """The optional dip_ccr argument is outside CCR_MIN..CCR_MAX-1."""


@dataclass(frozen=True)
class RailParams:
    src: int = 1
    thr_mv: int = 300
    delay_us: int = 350
    width_us: int = 50
    count: int = 3
    gap_us: int = 50
    post_us: int = 300
    mask: int = 2

    def args(self):
        """The eight fixed fields as the firmware reads them after 'a' or 'Q 1 n'."""
        return " ".join(str(getattr(self, f)) for f in RAIL_FIELDS)

    def cmd(self):
        return "a " + self.args()

    def as_dict(self):
        return asdict(self)

    @staticmethod
    def parse(line, with_dip=False):
        """Parameters of an 'a' line; with_dip=True returns (params, dip_ccr).

        Checks run in the firmware's order: usage, fixed fields, dip.  The
        optional 9th value is the PWMVID dip CCR (CCR_MIN..CCR_MAX-1), which
        the pull-down actuators do not use."""
        p = line.split()
        if not p or p[0] != "a" or len(p) not in (9, 10):
            raise UsageError("not a rail-arm command: %r" % line)
        try:
            vals = [int(x) for x in p[1:]]
        except ValueError:
            raise UsageError("non-integer argument in %r" % line)
        cfg = RailParams(*vals[:8])
        bad = cfg.problems()
        if bad:
            f, v, lo, hi = bad[0]
            raise FieldRangeError("%s-range %d..%d" % (f.replace("_us", "").replace("_mv", ""), lo, hi))
        dip = vals[8] if len(vals) == 9 else CCR_MIN
        if not DIP_LIMIT[0] <= dip <= DIP_LIMIT[1]:
            raise DipRangeError("dip-range %d..%d" % DIP_LIMIT)
        return (cfg, dip) if with_dip else cfg

    def problems(self):
        """Arguments the firmware would reject (same limits)."""
        bad = []
        for f in RAIL_FIELDS:
            lo, hi = RAIL_LIMITS[f]
            v = getattr(self, f)
            if not lo <= v <= hi:
                bad.append((f, v, lo, hi))
        return bad


def parse_kv(line):
    """'a=1 b=xx c=1.5' -> {'a': 1, 'b': 'xx', 'c': 1.5} (ints stay ints)."""
    out = {}
    for tok in line.split():
        if "=" not in tok:
            continue
        k, v = tok.split("=", 1)
        try:
            out[k] = int(v)
        except ValueError:
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


class PicoError(RuntimeError):
    pass


@dataclass
class Trace:
    header: dict
    samples: list

    def us(self, i):
        """Time of sample i relative to the trigger, in microseconds."""
        return (self.header["first"] + i - self.header["t0"]) * self.header["ns_per"] / 1000.0

    def summary(self):
        s = self.samples
        if not s:
            return "empty"
        peak = max(s)
        return "n=%d peak=0x%03X mv_peak=%d" % (len(s), peak, peak * 3300 // 4095)


class PicoBase:
    """Protocol twin: the same methods for a serial Pico and for the simulator."""
    sim = False

    def cmd(self, line):
        """Send one line, return the data lines.  Raises PicoError on 'err'."""
        raise NotImplementedError

    def _ok(self, line):
        lines = self.cmd(line)
        if lines and lines[-1].startswith("err"):
            raise PicoError("%r: %s" % (line, lines[-1]))
        if not lines or not lines[-1].startswith("ok"):
            raise PicoError("%r: no ok (%r)" % (line, lines[-1:] or None))
        return lines[:-1]

    def status(self):
        st = {}
        for line in self._ok("v"):
            st.update(parse_kv(line))
        return st

    def arm(self, p: RailParams):
        bad = p.problems()
        if bad:
            raise PicoError("rail parameters out of range: %r" % (bad,))
        return parse_kv(self._ok(p.cmd())[0])

    def deferred_arm(self, p: RailParams):
        """'A': like arm(), but a rail that is high now is accepted: the trigger waits
        for the card to be switched off and fires on its next power-on.  For a Pico
        that keeps its power while the stand is switched off.  Older firmware
        answers 'err unknown'."""
        bad = p.problems()
        if bad:
            raise PicoError("rail parameters out of range: %r" % (bad,))
        return parse_kv(self._ok("A " + p.args())[0])

    def disarm(self):
        return self._ok("q")

    def store_stock(self):
        """'w': keep the current CCR as stock.  A fresh Pico boots in calibration
        mode (no slot); one 'w' leaves it, which 'a' and 'Q' require."""
        return parse_kv(self._ok("w")[0])

    def auto_arm(self, boots=None, rail=None):
        """'Q 1 [n] [a-args]': keep the configuration in the flash slot, so that the
        next n Pico boots arm the trigger before USB is up (a Pico powered from
        the stand boots together with it).  Needs a stored stock CCR and either
        an armed trigger ('a' / 'A') or the full 'a' arguments in the rail argument."""
        line = "Q 1" + ("" if boots is None else " %d" % boots)
        if rail is not None:
            bad = rail.problems()
            if bad:
                raise PicoError("rail parameters out of range: %r" % (bad,))
            line += " " + rail.args()
        return parse_kv(self._ok(line)[0])

    def auto_arm_off(self):
        """'Q 0': clear the stored auto-arm.  Obligatory after a campaign."""
        return parse_kv(self._ok("Q 0")[0])

    def rail_result(self):
        """The result line of the shot as soon as the trigger fired (also when
        the crossing was seen too late and nothing was output: skipped=1)."""
        st = self.status()
        if st.get("fired") != 1:
            return None
        return {k: st[k] for k in st if k in RAIL_RESULT_KEYS}

    def shot_result(self):
        """Result of a shot that really drove the actuators, else None.

        None means the power cycle told nothing about the parameters: the Pico
        was not armed, the rail never crossed thr_mv, or the crossing was seen
        more than RAIL_LATE_MAX_US after it happened (late_us).  The planner
        must not record such a cycle."""
        res = self.rail_result()
        if res is None or res.get("skipped") == 1 or res.get("late_us", 0) > RAIL_LATE_MAX_US:
            return None
        return res

    def trace(self):
        lines = self._ok("y")
        header = parse_kv(lines[0])
        samples = [int(t, 16) for line in lines[1:] for t in line.split()]
        return Trace(header, samples)


class Pico(PicoBase):
    """Real Pico over USB CDC (pyserial)."""

    def __init__(self, port, baud=115200, timeout=2.0, opener=None):
        import serial                                   # pyserial: imported lazily, dry runs do not need it
        self.port_name = port
        self._serial = (opener or serial.Serial)(port=port, baudrate=baud, timeout=timeout)

    def cmd(self, line):
        s = self._serial
        s.reset_input_buffer()
        s.write((line + "\n").encode("ascii"))
        out = []
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            raw = s.readline()
            if not raw:
                break
            text = raw.decode("ascii", "replace").strip()
            if not text:
                continue
            if text == "ok" or text.startswith("err"):
                out.append(text)
                return out
            out.append(text)
        raise PicoError("%r: no terminator (got %r)" % (line, out[-2:]))

    def close(self):
        self._serial.close()


class SimPico(PicoBase):
    """In-memory twin of pwmvid.c for the rail-trigger commands.  It answers the
    same text; the actuator effect on the card is produced by sim.SimWorld."""

    sim = True

    def __init__(self, pd="gate"):
        # wiring the emulated firmware reports in 'v' (pd=gate | pd=direct);
        # pd=None emulates an older firmware without the field
        self.pd = pd
        self.ccr = 90
        self.stock = 90
        self.flash = "none"
        self.rst = "hz"
        self.armed = False
        self.fired = False
        self.cfg = None
        self.result = None
        self.trace_data = None
        self.dip = CCR_MIN          # optional dip_ccr of the last 'a' line
        self.auto = False           # 'Q 1': an auto-arm is stored in the flash slot
        self.left = 0               # armed boots left in the slot
        self.rail_high = False      # the watched rail is above thr_mv: 'a' refuses
        self.wait_low = False       # 'A' on a powered card: fires after the next switch-off
        self.now = 0                # newest ADC sample while a capture runs

    def cmd(self, line):
        p = line.split()
        if not p:
            return ["err empty"]
        c = p[0]
        if c in ("a", "A"):
            try:
                cfg, dip = RailParams.parse("a" + line[1:], with_dip=True)     # the 'A' line as the 'a' parser reads it
            except UsageError:
                return ["err usage " + RAIL_USAGE]
            except ValueError as e:                       # FieldRangeError / DipRangeError
                return ["err " + str(e)]
            if self.armed:
                return ["err already-armed"]
            if self.flash != "valid":
                return ["err calib-mode (store a stock CCR with 'w' first)"]
            if self.rail_high and c == "a":
                return ["err rail-already-high (src=%d reads above thr_mv=%d; power the card off first)"
                        % (cfg.src, cfg.thr_mv)]
            self.cfg, self.armed = cfg, True
            self.wait_low = c == "A" and self.rail_high
            self.dip = dip
            self.fired = False
            self.result = None
            self.now = 0
            out = ["rail armed " + self._cfg_text(cfg) + " dip=%d" % self.dip]
            if self.wait_low:
                out.append("rail high now: the trigger waits until it falls (card off), then fires on its rise")
            return out + ["ok"]
        if c == "q":
            if not self.armed:
                return ["err not-armed"]
            self.armed = False
            return ["rail disarmed", "ok"]
        if c == "w":
            self.stock, self.flash = self.ccr, "valid"
            return ["stock ccr=%d saved rst=hz" % self.ccr, "ok"]
        if c == "Q":
            on = p[1] if len(p) > 1 else ""
            if on not in ("0", "1"):
                return ["err usage Q 1 [n [a-args]] | Q 0"]
            if self.flash != "valid":
                return ["err calib-mode (store a stock CCR with 'w' first)"]
            cfg, dip = self.cfg, self.dip
            if on == "1":
                if len(p) > 3:                       # "Q 1 n <a-args>": no armed trigger needed
                    if len(p) < 11:
                        return ["err usage Q 1 n " + RAIL_USAGE]
                    try:
                        cfg, dip = RailParams.parse("a " + " ".join(p[3:]), with_dip=True)
                    except UsageError:
                        return ["err usage Q 1 n " + RAIL_USAGE]
                    except ValueError as e:
                        return ["err " + str(e)]
                    if not self.armed:
                        self.cfg = cfg
                elif not self.armed:
                    return ["err not-armed (arm with 'a' or 'A' first, or pass the a-arguments)"]
                self.auto = True
                self.left = min(1000, max(1, int(p[2]) if len(p) > 2 and p[2].isdigit() else 20))
            else:
                self.auto, self.left = False, 0
            return ["slot auto=%d left=%d ccr=%d %s dip=%d" % (
                int(self.auto), self.left, self.ccr, self._cfg_text(cfg) if cfg else "",
                dip), "ok"]
        if c == "v":
            st = ("pwmvid clk=150MHz mode=%s wrap=221 ccr=%d duty=%d.%02d%% adc=0 mv=0 stock=%d flash=%s "
                  "rst=%s armed=%d fired=%d auto=%d left=%d now=%d waitlow=%d" % (
                      "normal" if self.flash == "valid" else "calib", self.ccr, self.ccr * 100 // 222,
                      (self.ccr * 10000 // 222) % 100, self.stock, self.flash, self.rst, self.armed,
                      int(self.fired), int(self.auto), self.left, self.now,
                      int(self.armed and self.wait_low)))
            out = [st] if self.pd is None else [st, "pd=%s" % self.pd]
            if self.fired and self.result:
                out.append("rail " + self.result)
            return out + ["ok"]
        if c == "y":
            if not self.trace_data:
                return ["err no-glitch-capture (run 'g', or arm with 'a' and power-cycle)"]
            return self.trace_data + ["ok"]
        return ["ok"]

    @staticmethod
    def _cfg_text(cfg):
        return ("src=%d thr_mv=%d delay=%d width=%d count=%d gap=%d post=%d mask=%d" % (
            cfg.src, cfg.thr_mv, cfg.delay_us, cfg.width_us, cfg.count, cfg.gap_us, cfg.post_us, cfg.mask))
