"""Register backends.  Every backend exposes rd32(addr) / wr32(addr, value).

  SysfsBar0  - real card, PCI resource0 mmap'd O_RDWR (write permission is a
               separate, explicit decision: open_rw=True)
  ReplayBar0 - a saved snapshot (JSON {"registers": {"0x...": value}}) for offline
               analysis; reads only, never writes
  SimBar0    - the simulated card (sim.SimCard)

BAR0 reads/writes are the only hardware path in fix90: there is no driver, no
ioctl, no setpci.  PCI_COMMAND is never touched by this module.
"""
from __future__ import annotations

import json
import mmap
import os
import struct

from . import ga102kf as kf


class Bar0Error(Exception):
    pass


class Lost(Bar0Error):
    """BAR0 reads back all ones: the device is gone from the bus (or decode is off)."""


class Bar0:
    writable = False
    label = "abstract"

    def rd32(self, addr):
        raise NotImplementedError

    def wr32(self, addr, value):
        raise NotImplementedError

    def close(self):
        pass

    def lost(self):
        """Both the ID register and FUSECTRL read all ones."""
        try:
            return self._raw(0) == 0xFFFFFFFF and self._raw(kf.REG["FUSECTRL"]) == 0xFFFFFFFF
        except (Bar0Error, OSError):
            return True


def norm_bdf(bdf):
    """Canonical BDF as sysfs names it: 0000:03:00.0 (domain added when omitted)."""
    parts = bdf.strip().lower().split(":")
    if len(parts) == 2:
        parts = ["0000"] + parts
    if len(parts) != 3 or not parts[2][2:].startswith(".") or len(parts[0]) != 4:
        raise Bar0Error("bad PCI address: %r (expected 0000:03:00.0 or 03:00.0)" % bdf)
    return ":".join(parts)


def bdf_path(bdf):
    return "/sys/bus/pci/devices/" + norm_bdf(bdf)


class SysfsBar0(Bar0):
    """resource0 of a PCI function, accessed through sysfs."""

    def __init__(self, bdf, open_rw=False, bar_bytes=None):
        self.bdf = bdf
        self.path = bdf_path(bdf)
        if not os.path.isdir(self.path):
            raise Bar0Error("no such PCI device: %s" % bdf)
        with open(self.path + "/vendor", encoding="ascii") as f:
            self.vendor = int(f.read().strip(), 16)
        with open(self.path + "/device", encoding="ascii") as f:
            self.device = int(f.read().strip(), 16)
        res_path = self.path + "/resource0"
        size = bar_bytes or os.path.getsize(res_path)
        self._fd = os.open(res_path, os.O_RDWR | os.O_SYNC if open_rw else os.O_RDONLY | os.O_SYNC)
        self._mm = mmap.mmap(self._fd, size, mmap.MAP_SHARED,
                             prot=mmap.PROT_READ | mmap.PROT_WRITE if open_rw else mmap.PROT_READ)
        self.size = size
        self.writable = bool(open_rw)
        self.label = "sysfs " + bdf

    def _check(self, addr):
        if addr < 0 or addr + 4 > self.size:
            raise Bar0Error("address 0x%X outside BAR0 (%d bytes)" % (addr, self.size))

    def rd32(self, addr):
        return self._raw(addr)

    def _raw(self, addr):
        self._check(addr)
        return struct.unpack("<I", self._mm[addr:addr + 4])[0]

    def wr32(self, addr, value):
        if not self.writable:
            raise Bar0Error("BAR0 of %s is open read-only" % self.bdf)
        self._check(addr)
        self._mm[addr:addr + 4] = struct.pack("<I", value & 0xFFFFFFFF)

    def readlink(self, name):
        """Resolved symlink target below the device directory (driver, iommu_group, ...)."""
        return os.path.realpath(self.path + "/" + name)

    def read_file(self, name):
        with open(self.path + "/" + name, encoding="ascii") as f:
            return f.read().strip()

    def command(self):
        """PCI_COMMAND as is - this tool never writes it."""
        return int(self.read_file("command"), 16)

    def write_file(self, name, text):
        """Write a sysfs attribute (used for 'reset' = FLR, nothing else)."""
        with open(self.path + "/" + name, "w", encoding="ascii") as f:
            f.write(text)

    def close(self):
        if getattr(self, "_mm", None) is not None:
            self._mm.close()
            self._mm = None
        if getattr(self, "_fd", None) is not None:
            os.close(self._fd)
            self._fd = None


class SimBar0(Bar0):
    """The simulated card behind the same rd32/wr32 interface."""

    def __init__(self, card):
        self.card = card
        self.label = "sim " + card.profile
        self.writable = True
        self.sim = True
        self.sleep = card.sleep

    def rd32(self, addr):
        return self.card.rd32(addr)

    def wr32(self, addr, value):
        self.card.wr32(addr, value)

    def write_file(self, name, text):
        if name == "reset":
            self.card.flr()


def load_replay(path):
    with open(path, encoding="utf-8") as f:
        doc = json.load(f)
    regs = {}
    for k, v in doc.get("registers", {}).items():
        regs[int(k, 16) if isinstance(k, str) else int(k)] = int(v, 16) if isinstance(v, str) else int(v)
    rows = {}
    for i, v in enumerate(doc.get("fuse_rows", [])):
        rows[int(i)] = int(v, 16) if isinstance(v, str) else int(v)
    return regs, rows, doc


class ReplayBar0(Bar0):
    """Read-only view of a saved snapshot (offline classification / regression)."""

    def __init__(self, path=None, registers=None, fuse_rows=None):
        if path is not None:
            registers, fuse_rows, doc = load_replay(path)
            self.meta = {k: v for k, v in doc.items() if k not in ("registers", "fuse_rows")}
        else:
            self.meta = {}
        self.regs = dict(registers or {})
        self.rows = dict(fuse_rows or {})
        self.label = "replay"
        self.writes = []
        self._addr = 0

    def rd32(self, addr):
        if addr in self.regs:
            return self.regs[addr]
        if addr == kf.REG["FUSEADDR"]:
            return 0
        if addr == kf.REG["FUSECTRL"]:
            return kf.STATE["IDLE"] << 16
        if addr == kf.REG["FUSERDATA"]:
            # FuseRegs.read_row sets FUSEADDR then FUSECTRL; a snapshot taken with
            # fuse_rows lets the replay answer with the saved row.
            return self.rows.get(self._addr, 0)
        return 0

    def wr32(self, addr, value):
        if addr == kf.REG["FUSEADDR"]:
            self._addr = value
        self.writes.append((addr, value))
