"""Fuse-block register sequences.  One implementation serves the real card
(sysfs BAR0) and the simulator, so a dry run exercises exactly the code that
will later touch hardware.

Reads only, except the methods whose names say "write".  Following the GA100
cmp-unlock practice every configuration write is read back.
"""
from __future__ import annotations

import time

from . import ga102kf as kf
from .bar0 import Bar0Error, Lost

NAMES = {}
NAMES.update(kf.REG)
NAMES.update({"PLM_" + k: v for k, v in kf.PLM.items()})
NAMES.update(kf.OPT)
NAMES.update(kf.FPF_REGS)
NAMES.update({"PS18": kf.PM["PS18"], "GPIO19": kf.PM["GPIO19"], "PCIE_ID": 0})

POISON = 0xBADF


class FuseError(Exception):
    pass


class Poison(FuseError):
    """FUSECTRL state reads 0xBADF: the controller is poisoned until reset."""


class Timeout(FuseError):
    pass


class PrivRejected(FuseError):
    """A configuration write did not read back: the hardware refused it."""


def state_of(ctrl):
    return (ctrl >> 16) & 0x1F


def addr_of(name):
    return name if isinstance(name, int) else NAMES[name]


class FuseRegs:
    def __init__(self, bar0, sleeper=None, poll_s=0.0005, timeout_s=0.5, settle_s=0.0001):
        self.io = bar0
        # A simulator supplies its own clock through the io object; hardware waits for real.
        self.sleep = sleeper or getattr(bar0, "sleep", None) or time.sleep
        self.poll_s = poll_s
        self.timeout_s = timeout_s
        self.settle_s = settle_s
        self.writes = 0

    # ------------------------------------------------------------- primitives
    def rd(self, name):
        return self.io.rd32(addr_of(name))

    def wr(self, name, value):
        self.writes += 1
        self.io.wr32(addr_of(name), value & 0xFFFFFFFF)
        self.sleep(self.settle_s)

    def wr_checked(self, name, value, mask=0xFFFFFFFF, what=None):
        """Write, then prove by reading that the hardware accepted it."""
        self.wr(name, value)
        got = self.rd(name)
        if got & mask != value & mask:
            raise PrivRejected("%s: wrote 0x%08X, reads 0x%08X (mask 0x%08X)"
                               % (what or ("0x%08X" % addr_of(name)), value, got, mask))

    def ctrl(self):
        return self.rd("FUSECTRL")

    def wait_idle(self, timeout_s=None):
        polls = int((timeout_s or self.timeout_s) / self.poll_s)
        for _ in range(max(1, polls)):
            c = self.ctrl()
            st = state_of(c)
            if st == POISON:
                raise Poison("FUSECTRL state 0xBADF")
            if st == kf.STATE["IDLE"]:
                return c
            self.sleep(self.poll_s)
        raise Timeout("FUSECTRL state 0x%X after %.2f s" % (state_of(self.ctrl()), timeout_s or self.timeout_s))

    # ------------------------------------------------------------------ rows
    def read_row(self, row, isolate_iff=False):
        """Physical row read (CMD_READ) with the row address checked afterwards."""
        saved_iff = None
        if isolate_iff and self.rd("DISABLE_SW_OVERRIDE_STATUS") == 0:   # M: only then is it writable
            # M/S: with START > LAST the controller stops redirecting reads of the
            # IFF rows to the IFF RAM.  Best effort: if the write does not take,
            # fall back to a plain read and say so via iff_isolated.
            try:
                saved_iff = self.rd("IFF_RECORD")
                self.wr("IFF_RECORD", kf.iff_record(1, 0))
                if self.rd("IFF_RECORD") != kf.iff_record(1, 0):
                    saved_iff = None
            except (Bar0Error, OSError):
                saved_iff = None
        self.wr("FUSEADDR", row)
        self.wr("FUSECTRL", kf.CMD["READ"])
        self.wait_idle()
        value = self.rd("FUSERDATA")
        if self.rd("FUSEADDR") != row:
            raise Poison("FUSEADDR reads 0x%08X after read of row %d" % (self.rd("FUSEADDR"), row))
        if saved_iff is not None:
            self.wr("IFF_RECORD", saved_iff)
        self.last_isolated = saved_iff is not None
        return value

    def read_rows(self, rows, isolate_iff=False):
        out = {}
        honoured = True
        for r in rows:
            out[r] = self.read_row(r, isolate_iff=isolate_iff)
            honoured = honoured and self.last_isolated
        # rows_isolated: no value came from the IFF RAM shadow - either the IFF
        # isolation was requested and took effect for every row, or there was
        # nothing to isolate (reads outside the IFF window, plain snapshot reads).
        self.rows_isolated = not isolate_iff or honoured
        return out

    # --------------------------------------------------- software overrides
    def enable_sw_override(self):
        self.wr_checked("EN_SW_OVERRIDE", 1, what="EN_SW_OVERRIDE")

    def override_option(self, name, value):
        """Write an option readout register through the SW override (needs DSOV == 0)."""
        self.wr_checked(name, value, what=name)

    def resense(self):
        """S: LatchFusesToOptRegs - SENSE_CTRL, then pulse PRIV2INTFC.START."""
        self.wr("EN_SW_OVERRIDE", 0)
        self.wr("FUSECTRL", kf.CMD["SENSE_CTRL"])
        self.wr("PRIV2INTFC", 1)
        self.sleep(0.000001)
        self.wr("PRIV2INTFC", 0)
        self.sleep(0.000004)
        self.wait_idle()

    # ------------------------------------------------------------- SW IFF
    def wait_iff_idle(self, timeout_s=None):
        polls = int((timeout_s or self.timeout_s) / self.poll_s)
        for _ in range(max(1, polls)):
            if self.rd("IFF_SW_FUSING") == 0:
                return
            self.sleep(self.poll_s)
        raise Timeout("IFF_SW_FUSING still 1")

    def sw_iff_write(self, row, word):
        """S: SetSwIffFuses - one shadow (non-permanent) write of an IFF row."""
        self.wr("FUSEADDR", row)
        self.wr("FUSEWDATA", word)
        self.wr("IFF_SW_FUSING", 1)
        self.wait_iff_idle()

    def flr(self):
        """Function level reset through sysfs (re-latches IFF; no bus reset)."""
        io = self.io
        if not hasattr(io, "write_file"):
            raise Bar0Error("%s cannot do an FLR" % type(io).__name__)
        io.write_file("reset", "1")
        self.sleep(0.2)
