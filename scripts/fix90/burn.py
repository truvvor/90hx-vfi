"""The only OTP writer in fix90.

Gates, in order; any failure raises BurnRefused and nothing irreversible happens:
  identity     device id, BDF, UUID, no bound driver, BAR0 open for write
  window       five reads open (DSOV, CRC, PLM_FUSECTRL, PLM_OPT, PLM_WDATA) + idle
  rows         physical read of the plan rows and of the FPF data pairs
  plan         only 0->1 bits, no forbidden row, decode prediction gives SPARE_4 = 1
  arm          S/G sequence: re-sense if PROGRAM_EN is 0, SW override on, SBFE/WDATA_SECURE := 0,
               each write read back, window re-checked
  confirm      operator confirmation callback
  program      S sequence: FUSE_EN + PS18 on, per row FUSEADDR/FUSEWDATA/FUSECTRL=WRITE,
               PS18/FUSE_EN restored in a finally block
  verify       physical read-back of every row equals the target

The writer can only set bits (target & ~current); it has no path that clears
anything.  Writes outside a small allow-list of volatile registers trip a
SafetyTrip before they reach the hardware; PLM registers are never written.
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass, field

from . import classify as cl
from . import ga102kf as kf
from . import iff as iffmod
from .bar0 import Bar0, Bar0Error, Lost
from .fuseregs import FuseError, FuseRegs, PrivRejected

GOOD_BDF = "0000:05:00.0"
ALLOWED_WRITES = frozenset([
    kf.REG["FUSECTRL"], kf.REG["FUSEADDR"], kf.REG["FUSEWDATA"], kf.REG["IFF_RECORD"],
    kf.REG["IFF_SW_FUSING"], kf.REG["EN_SW_OVERRIDE"], kf.REG["PRIV2INTFC"],
    kf.OPT["opt_secured_burn_feature_enable"], kf.OPT["opt_secure_fuse_wdata_wr_secure"],
    kf.PM["PS18"], kf.PM["GPIO19"],
])
DECODE_ROWS = range(187, 203)


class BurnRefused(Exception):
    def __init__(self, reasons):
        self.reasons = [str(r) for r in reasons]
        super().__init__("; ".join(self.reasons))


class SafetyTrip(Exception):
    pass


class GuardedBar0(Bar0):
    """Write allow-list in front of the real BAR0."""

    def __init__(self, inner):
        self.inner = inner
        self.label = inner.label
        self.writable = True
        self.sim = getattr(inner, "sim", False)
        self.sleep = getattr(inner, "sleep", None)
        self.log = []

    def rd32(self, addr):
        return self.inner.rd32(addr)

    def wr32(self, addr, value):
        if addr not in ALLOWED_WRITES:
            self.log.append(("trip", addr, value))
            raise SafetyTrip("write outside the allow-list: 0x%08X := 0x%08X" % (addr, value))
        self.log.append(("wr", addr, value))
        self.inner.wr32(addr, value)

    def write_file(self, name, text):
        if name != "reset":
            raise SafetyTrip("sysfs write %r refused" % name)
        self.inner.write_file(name, text)


class Journal:
    """Append-only JSONL; every event is flushed and fsynced."""

    def __init__(self, path):
        self.path = path
        if path is not None:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)

    def event(self, kind, **data):
        rec = {"t": time.strftime("%Y-%m-%dT%H:%M:%S"), "kind": kind}
        rec.update(data)
        text = json.dumps(rec, ensure_ascii=False, sort_keys=True)
        if self.path is not None:
            with open(self.path, "a", encoding="utf-8") as f:
                f.write(text + "\n")
                f.flush()
                os.fsync(f.fileno())
        return rec


@dataclass
class BurnReport:
    plan: str
    status: str = "new"
    verdict: str = ""
    reasons: list = field(default_factory=list)
    rows_before: dict = field(default_factory=dict)
    rows_after: dict = field(default_factory=dict)
    wrote: list = field(default_factory=list)
    predicted: dict = field(default_factory=dict)
    writes: int = 0

    def as_dict(self):
        return {"plan": self.plan, "status": self.status, "verdict": self.verdict,
                "reasons": self.reasons,
                "rows_before": {str(k): "0x%08X" % v for k, v in self.rows_before.items()},
                "rows_after": {str(k): "0x%08X" % v for k, v in self.rows_after.items()},
                "wrote": [[r, "0x%08X" % w] for r, w in self.wrote],
                "predicted": {k: "0x%X" % v for k, v in self.predicted.items()}}


class Burner:
    def __init__(self, io, plan, journal=None, *, uuid=None, bdf=None, execute=False,
                 confirm=None, pretest_ok=False):
        if plan not in kf.PLANS:
            raise BurnRefused(["unknown plan %r (choose from %s)" % (plan, ", ".join(kf.PLANS))])
        self.plan = plan
        self.journal = journal or Journal(None)
        self.uuid = uuid
        self.bdf = bdf.lower() if bdf else getattr(io, "bdf", None)
        self.execute = execute
        self.confirm = confirm
        self.pretest_ok = pretest_ok
        self.io = GuardedBar0(io)
        self.fuse = FuseRegs(self.io)
        self.report = BurnReport(plan)
        self._events = []

    # ------------------------------------------------------------------ gates
    def _guard(self):
        reasons = []
        io = self.io
        if not io.sim:
            inner = io.inner
            if not getattr(inner, "writable", False):
                reasons.append("BAR0 is open read-only")
            if not self.bdf:
                reasons.append("real hardware needs the BDF of the broken card")
            elif self.bdf == GOOD_BDF:
                reasons.append("%s is the reference card: it is never written" % self.bdf)
            if (getattr(inner, "vendor", None), getattr(inner, "device", None)) != kf.DEVID:
                reasons.append("device is not a CMP 90HX (10DE:220D)")
            if self.bdf and os.path.exists(inner.path + "/driver"):
                reasons.append("a driver is bound to the device; unload and blacklist it first")
            if self.uuid is None:
                reasons.append("pass the UUID of the broken card (--uuid)")
            elif self.uuid == kf.GOOD_UUID:
                reasons.append("that is the reference card UUID: it is never written")
            elif self.uuid != kf.CARD2_UUID:
                reasons.append("UUID is not the authorised broken card")
            if not reasons and inner.lost():
                reasons.append("BAR0 reads all ones")
        if self.plan == "iff516" and self.execute and not self.pretest_ok:
            reasons.append("plan iff516 needs a passed SW-IFF pretest first")
        if reasons:
            raise BurnRefused(reasons)

    def _rows_to_read(self):
        rows = set(r for r, _ in kf.plan_targets(self.plan))
        if self.plan == "row200":
            rows |= set(DECODE_ROWS)
        else:
            rows |= set(range(kf.IFF_START, kf.IFF_LAST + 1))
        return sorted(rows)

    def _validate(self, rows):
        reasons = []
        targets = kf.plan_targets(self.plan)
        final = dict(rows)
        for row, target in targets:
            cur = rows[row]
            if row >= 580 or row in kf.FORBIDDEN_ROWS:
                reasons.append("row %d is not writable by this tool" % row)
            if cur & ~target:
                reasons.append("row %d = 0x%08X has bits outside the target 0x%08X" % (row, cur, target))
            final[row] = cur | target
        if self.plan == "row200":
            before = kf.fpf_decode([rows.get(r, 0) for r in DECODE_ROWS])
            after = kf.fpf_decode([final.get(r, 0) for r in DECODE_ROWS])
            self.report.predicted = after
            if after.get("SPARE_FUSES_4") != 1:
                reasons.append("decode prediction gives SPARE_4 = 0x%X, not 1"
                               % after.get("SPARE_FUSES_4", 0))
            for k in before:
                if k != "SPARE_FUSES_4" and before[k] != after.get(k):
                    reasons.append("decode prediction changes %s" % k)
        else:
            factory = [final[r] for r in range(kf.IFF_START, kf.IFF_LAST + 1)]
            live = iffmod.decode(factory, kf.IFF_START)
            if live.errors or len(live.records) != 27:
                reasons.append("factory IFF window does not decode: %r" % (live.errors or len(live.records),))
            prog = iffmod.decode(iffmod.iff516_program(factory), 516)
            first = prog.records[0] if prog.records else None
            if prog.errors or first is None or (first.addr, first.args) != (kf.FPF["SPARE_FUSES_4"], (1,)):
                reasons.append("iff516 program does not start with WRITE_DW(SPARSE_4, 1)")
            self.report.predicted = {"IFF_RECORD": kf.iff_record(516, kf.IFF_LAST), "SPARE_FUSES_4": 1}
        if reasons:
            raise BurnRefused(reasons)

    def _physical(self, rows):
        """Physical OTP values.  Once the IFF RAM holds data, rows 516..575 answer with
        the shadow copy unless the window is isolated (IFF_RECORD START > LAST)."""
        out = self.fuse.read_rows(rows, isolate_iff=True)
        if self.plan == "iff516" and not getattr(self.fuse, "rows_isolated", False):
            raise BurnRefused(["IFF RAM cannot be isolated: no physical read of rows 516/517"])
        return out

    def _window(self):
        reads = cl.snapshot(self.fuse)
        verdict = cl.classify(reads)
        self.report.verdict = verdict.summary()
        if not verdict.golden_for(self.plan):
            raise BurnRefused(["window not open for plan %s: %s %s"
                               % (self.plan, verdict.summary(), " ".join(verdict.notes))])
        return reads, verdict

    # -------------------------------------------------------------------- arm
    def _arm(self):
        """S/G: restore PROGRAM_EN by a re-sense if needed, then open the overrides."""
        if self.fuse.rd("ENABLE_FUSE_PROGRAM_STATUS") != 1:
            self.journal.event("resense", why="PROGRAM_EN != 1")
            self.fuse.resense()
            if self.fuse.rd("ENABLE_FUSE_PROGRAM_STATUS") != 1:
                raise BurnRefused(["PROGRAM_EN stays 0 after SENSE_CTRL"])
        self.fuse.enable_sw_override()
        self.fuse.override_option("opt_secured_burn_feature_enable", 0)
        self.fuse.override_option("opt_secure_fuse_wdata_wr_secure", 0)
        reads = cl.snapshot(self.fuse)
        verdict = cl.classify(reads)
        self.report.verdict = verdict.summary()
        if not verdict.golden_for(self.plan):
            raise BurnRefused(["window closed again after arming: %s" % verdict.summary()])
        self.journal.event("armed", verdict=verdict.summary())

    # ---------------------------------------------------------------- pretest
    def pretest(self):
        """Non-permanent what-if before the irreversible step."""
        out = {"plan": self.plan, "ok": False}
        try:
            self._guard_readonly()
            _, verdict = self._window()
            if self.plan == "row200":
                rows = self.fuse.read_rows(DECODE_ROWS)
                self._validate({r: rows.get(r, 0) for r in DECODE_ROWS})
                out.update(mode="decode", ok=True, predicted={k: "0x%X" % v for k, v in self.report.predicted.items()})
            else:
                self._arm()
                factory = self.fuse.read_rows(range(kf.IFF_START, kf.IFF_LAST + 1))
                words = [factory[r] for r in range(kf.IFF_START, kf.IFF_LAST + 1)]
                self._validate({516: 0, 517: 0, **factory})
                program = iffmod.iff516_program(words)
                self.fuse.wr_checked("IFF_RECORD", kf.iff_record(516, kf.IFF_LAST), what="IFF_RECORD")
                for row, word in zip(range(516, 576), program):
                    self.fuse.sw_iff_write(row, word)
                shadow = self.fuse.read_rows(range(516, 576))   # no isolation: the IFF RAM answers
                bad = [r for r in range(516, 576) if shadow[r] != program[r - 516]]
                if bad:
                    raise BurnRefused(["shadow rows do not read back: %r" % bad])
                self.fuse.resense()                       # S: re-latch with the IFF RAM
                spare4 = self.fuse.rd("SPARE_FUSES_4")
                out.update(mode="sw-iff", shadow_ok=True, spare4_after_relatch="0x%X" % spare4,
                           ok=kf.booter_gate_ok(spare4))
            self.pretest_ok = out["ok"]
        except (BurnRefused, FuseError, Bar0Error, OSError) as e:
            out["error"] = getattr(e, "reasons", None) or [str(e)]
        self.journal.event("pretest", **out)
        return out

    def _guard_readonly(self):
        io = self.io.inner
        if not io.sim and (not self.bdf or self.bdf == GOOD_BDF or io.lost()
                           or (getattr(io, "vendor", None), getattr(io, "device", None)) != kf.DEVID):
            raise BurnRefused(["identity check failed for the pretest"])

    # ------------------------------------------------------------------ write
    def _program(self, rows):
        wrote = []
        self.fuse.wr("FUSECTRL", kf.CMD["IDLE"])
        self.fuse.wait_idle()
        try:
            self.fuse.wr_checked("GPIO19", kf.PM["GPIO19_HIGH"], what="GPIO19 (FUSE_EN)")
            self.fuse.wr_checked("PS18", kf.PM["PS18_ON"], what="PS18")
            self.fuse.sleep(kf.PM["PS18_SETTLE_US"] * 1e-6)
            for row, target in kf.plan_targets(self.plan):
                delta = target & ~rows[row]
                if not delta:
                    self.journal.event("skip", row=row, why="already programmed")
                    continue
                # Intent is journaled before the bus write, the fact after it.
                self.journal.event("otp-intent", row=row, wdata="0x%08X" % delta, cached="0x%08X" % rows[row],
                                   target="0x%08X" % target)
                self.fuse.wr_checked("FUSEADDR", row, what="FUSEADDR")
                self.fuse.wr_checked("FUSEWDATA", delta, what="FUSEWDATA")
                self.fuse.wr("FUSECTRL", kf.CMD["WRITE"])    # command bits self-clear: no read-back
                wrote.append((row, delta))              # the command reached the bus: assume programmed
                self.fuse.wait_idle()
                self.journal.event("otp-write", row=row, wdata="0x%08X" % delta)
        finally:
            self.report.wrote = wrote          # even if the poll after a write failed
            # Invariant: supply off and FUSE_EN low whatever happened above.
            for name, value in (("PS18", kf.PM["PS18_OFF"]), ("GPIO19", kf.PM["GPIO19_LOW"])):
                try:
                    self.fuse.wr(name, value)
                except Exception as e:                     # noqa: BLE001 - reported, never hidden
                    self.journal.event("restore-failed", reg=name, error=str(e))

    def _verify(self):
        self.fuse.wr("EN_SW_OVERRIDE", 0)
        after = {}
        bad = []
        for row, target in kf.plan_targets(self.plan):
            value = self.fuse.read_row(row, isolate_iff=True)
            after[row] = value
            if value != target or self.fuse.rd("DEBUGCTRL") != 0:
                bad.append((row, value, target))
        self.report.rows_after = after
        self.journal.event("readback", rows={str(r): "0x%08X" % v for r, v in after.items()}, ok=not bad)
        if bad:
            raise BurnRefused(["read-back mismatch (row, read, target): %r" % bad])

    def run(self):
        try:
            self._guard()
            reads, verdict = self._window()
            rows = self._physical(self._rows_to_read())
            self.report.rows_before = rows
            self._validate(rows)
        except BurnRefused as e:
            self.report.status = "refused"
            self.report.reasons = e.reasons
            self.journal.event("refused", reasons=e.reasons)
            return self.report
        except (FuseError, Bar0Error, OSError, SafetyTrip) as e:
            self.report.status = "stopped"
            self.report.reasons = ["%s: %s" % (type(e).__name__, e)]
            self.journal.event("stopped", error="%s: %s" % (type(e).__name__, e))
            return self.report
        if not self.execute:
            self.report.status = "validated"
            self.journal.event("validated", note="no --execute: nothing armed, nothing programmed")
            return self.report
        try:
            self._arm()
            if self.confirm is not None and not self.confirm():
                raise BurnRefused(["operator did not confirm"])
            self.journal.event("intent", plan=self.plan, targets=[[r, "0x%08X" % t] for r, t in kf.plan_targets(self.plan)])
            self._program(rows)
            self._verify()
            self.report.status = "programmed+verified"
            self.journal.event("complete", plan=self.plan)
        except BurnRefused as e:
            self.report.status = "stopped" if self.report.wrote else "refused"
            self.report.reasons = e.reasons
            self.journal.event(self.report.status, reasons=e.reasons)
        except (FuseError, Bar0Error, OSError, SafetyTrip) as e:
            self.report.status = "stopped"
            self.report.reasons = ["%s: %s" % (type(e).__name__, e)]
            self.journal.event("stopped", error="%s: %s" % (type(e).__name__, e))
        finally:
            self.report.writes = len([x for x in self.io.log if x[0] == "wr"])
        return self.report
