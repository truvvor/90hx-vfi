"""Deterministic simulation of a CMP 90HX (GA102) for dry runs.

The simulator is a *model*, not the card.  It encodes what this project measured
(register semantics, row map, IFF program, stock boot state) and a simple,
seeded outcome model for the glitch: a planted "Goldilocks" band that the
planner has to find.  Its purpose is to exercise every code path of fix90 -
including refusals, lost devices and failed permanence checks - without
hardware.  It proves nothing about the real card.

Virtual time: FuseRegs sleeps through card.sleep(), so register polling works
exactly as on hardware but takes no wall time.
"""
from __future__ import annotations

import random
from dataclasses import dataclass, field, replace

from . import ga102kf as kf
from . import iff as iffmod
from .bar0 import SimBar0
from .fuseregs import FuseRegs
from .pico import RailParams, SimPico

BADF = 0xBADF0000
ID_REG = 0xB72000A1                     # M: PMC_BOOT_0 of the card on the stand (GA10x arch 0xB7, rev A1)

# option readout register -> (PRI row, bit); the RED copy is row + 1 (C)
OPTION_READOUTS = {
    kf.REG["DISABLE_SW_OVERRIDE_STATUS"]: (0, 2),          # DSOV - M: never overridable
    kf.REG["ENABLE_FUSE_PROGRAM_STATUS"]: (0, 0),          # AND bit 1, see _option()
    kf.OPT["opt_secured_burn_feature_enable"]: (0, 4),
    kf.OPT["opt_disable_nonfpf_fuse_programming"]: (0, 5),
    kf.OPT["opt_disable_fpf_fuse_programming"]: (0, 9),
    kf.OPT["opt_debug_sw_override_enable"]: (0, 26),
    kf.OPT["opt_secure_fuse_wdata_wr_secure"]: (18, 20),
    kf.OPT["opt_secure_fuse_clk_wr_secure"]: (16, 5),
    kf.OPT["opt_secure_ism_wr_secure"]: (16, 6),
    kf.OPT["opt_secure_pjtag_access_wr_secure"]: (2, 23),
}
SECURE_ONES = [kf.OPT["opt_secure_pmgr_i2c%d_wr_secure" % i] for i in range(7)]


@dataclass(frozen=True)
class BootState:
    """What one power cycle left in the fuse macro.

    blanked       (row, bit) sensed as 0 this boot; a re-sense (SENSE_CTRL) restores them
    sticky        (row, bit) latched as 0 for the whole boot (drives DSOV and the PLMs)
    crc           low byte of CRC_STATUS
    """
    blanked: frozenset = frozenset()
    sticky: frozenset = frozenset()
    crc: int = kf.CRC_OK
    plm_wdata: int = 0xFFFFFF8F      # M  stock: 0xFFFFFF8F; FFFFFFFF inside the window
    plm_ctrl: int = 0xFFFFFFFF       # M  stock reads FFFFFFFF
    plm_opt: int = 0xFFFFFFFF        # M
    plm_debug: int = 0xFFFFFF8F      # M
    alive: bool = True

    def with_more(self, blanked=(), sticky=(), **kw):
        return replace(self, blanked=self.blanked | frozenset(blanked),
                       sticky=self.sticky | frozenset(sticky), **kw)


STOCK = BootState()
DSOV_STICKY = ((0, 2),)
PROGRAM_EN_BLANKS = ((0, 0), (0, 1))


def state_for_strength(s, rng):
    """Planted outcome bands (see module doc).  rng adds cold-cycle jitter."""
    if s < 0.25:
        return STOCK
    if s < 0.45:
        return STOCK.with_more(blanked=PROGRAM_EN_BLANKS)
    if s < 0.60:
        return STOCK.with_more(blanked=PROGRAM_EN_BLANKS, sticky=DSOV_STICKY)
    if s < 0.78:
        return STOCK.with_more(blanked=PROGRAM_EN_BLANKS, sticky=DSOV_STICKY, plm_wdata=0xFFFFFFFF)
    if s < 1.00:
        junk = [0x00, 0x01, 0x54, 0x45, 0xAA][rng.randrange(5)]
        extra = tuple((r, b) for r in (0, 2, 16, 18) for b in range(0, 32, 7))
        return STOCK.with_more(blanked=PROGRAM_EN_BLANKS + extra, sticky=DSOV_STICKY + extra,
                               crc=junk, plm_wdata=0xFFFFFFFF)
    return STOCK.with_more(sticky=DSOV_STICKY, alive=False)


def strength(p: RailParams, rng, primary_rail=1):
    """Planted response: delay alignment around the second rail's ramp, a usable
    pulse-area band, weak effect on the non-primary rail and a dead zone."""
    rails = [0.45 if primary_rail == 1 else 1.0, 1.0 if primary_rail == 1 else 0.45]
    rail = rails[1 if p.mask & 2 else 0] if p.mask & 3 else 0.3
    if p.mask & 4:
        rail = 0.6
    area = min(1.6, p.count * p.width_us / 250.0)
    centre, sigma = (350.0, 220.0) if p.src == 1 else (120.0, 160.0)
    align = pow(2.718281828, -((p.delay_us - centre) / sigma) ** 2)
    s = 1.25 * rail * area * align * (1.0 + rng.uniform(-0.03, 0.03))
    return s


class SimCard:
    """Register-level model of the card.  Used through bar0.Sysfs-like API."""

    def __init__(self, profile="card2", seed=1, iff_reaches_fpf=True, primary_rail=1,
                 uuid=kf.CARD2_UUID):
        self.profile = profile
        self.uuid = uuid
        self.iff_reaches_fpf = iff_reaches_fpf
        self.primary_rail = primary_rail
        self.rng = random.Random(seed)
        self.now = 0.0
        rows = [0] * kf.NUM_ROWS
        rows[0] = rows[1] = kf.STOCK_ROWS_0_3[0]
        rows[2] = rows[3] = kf.STOCK_ROWS_0_3[2]
        rows[16] = rows[17] = (1 << 5) | (1 << 6)
        rows[18] = rows[19] = 1 << 20
        rows[2] |= 1 << 23                                   # pjtag wr_secure = 1 (M: stock)
        for i, w in enumerate(kf.IFF_FACTORY):
            rows[kf.IFF_START + i] = w
        for r in range(576, 580):
            rows[r] = 0xFFFFFFFF
        kr = random.Random(0x209048)
        for r in range(580, kf.NUM_ROWS):
            rows[r] = kr.getrandbits(32)                     # key rows: never touched
        if profile == "card2":
            for r, v in kf.CARD2_ROWS.items():
                rows[r] = v
        elif profile != "stock":
            raise ValueError("unknown profile %r" % profile)
        self.rows = rows
        self.otp_writes = []          # (row, wdata, burned, reason)
        self.violations = []          # refused register writes
        self.boots = []               # BootState per power cycle
        self.shadow = {}
        self.boot_state = STOCK
        self._power_on(STOCK)

    # ------------------------------------------------------------ time / life
    def sleep(self, seconds):
        self.now += max(0.0, seconds)

    def _power_on(self, state):
        self.boot_state = state
        self.boots.append(state)
        self.s = {}
        self.s["PS18"] = kf.PM["PS18_OFF"]                  # M
        self.s["GPIO19"] = kf.PM["GPIO19_LOW"]              # M
        self.overrides = {}
        self.shadow = {}
        self.busy_until = 0.0
        self.iff_busy_until = 0.0
        self.sense_done = state.alive
        self.relatch()

    def relatch(self):
        """(Re)run the IFF program and the FPF decode: boot and FLR."""
        self.fpf = kf.fpf_decode(self._rows_view())
        self.iff_image = {}
        start, last = self.iff_window()
        if last >= start and self.boot_state.alive:
            words = [self._sensed(r) for r in range(start, last + 1)]
            prog = iffmod.decode(words, start)
            self.iff_image, _ = iffmod.replay(prog.records)
            if self.iff_reaches_fpf:
                for a in self.iff_image:
                    if a in kf.FPF_REGS.values():
                        self.fpf[self.fpf_name(a)] = self.iff_image[a] & 0xFFFFFFFF

    @staticmethod
    def fpf_name(addr):
        for k, v in kf.FPF_REGS.items():
            if v == addr:
                return k
        raise KeyError(hex(addr))

    def iff_window(self):
        """(first, last) IFF row.  Set by software after SW-IFF; otherwise derived
        from the OTP: the window reaches left over non-blank rows placed before the
        first factory record (operator's finding), never left of row 343."""
        if "IFF_RECORD" in self.s:
            rec = self.s["IFF_RECORD"]
            return rec & 0x3FF, (rec >> 16) & 0x3FF
        r = kf.IFF_START - 1
        while r >= 343 and self.rows[r] != 0:
            r -= 1
        return r + 1, kf.IFF_LAST

    def cold_boot(self, state=STOCK):
        """Power cycle.  Shadow rows and the previous boot state are gone."""
        self._power_on(state)

    def flr(self):
        """Function level reset: volatile registers reload, latched state stays (assumption)."""
        for k in ("FUSECTRL", "FUSEADDR", "FUSEWDATA", "FUSERDATA", "EN_SW_OVERRIDE", "IFF_SW_FUSING"):
            self.s.pop(k, None)
        self.overrides = {}
        self.s.pop("IFF_RECORD", None)
        self.busy_until = 0.0
        self.relatch()

    # ------------------------------------------------------------------ rows
    def _rows_view(self):
        """OTP rows as the fuse controller sees them (IFF RAM rows inside the window)."""
        view = list(self.rows)
        start, last = self.iff_window()
        for r, w in self.shadow.items():
            if start <= r <= last:
                view[r] = w
        return view

    def _sensed(self, row):
        v = self._rows_view()[row] if 0 <= row < kf.NUM_ROWS else 0xFFFFFFFF
        for r, b in self.boot_state.blanked | self.boot_state.sticky:
            if r == row or (r ^ 1) == row:        # a field is both copies: PRI and RED blank together
                v &= ~(1 << b)
        return v & 0xFFFFFFFF

    def _bit(self, row, bit):
        return 1 if (self._sensed(row) | self._sensed(row + 1)) & (1 << bit) else 0

    # --------------------------------------------------------------- options
    def _dsov(self):
        return self._bit(0, 2)

    def _option(self, addr):
        row, bit = OPTION_READOUTS[addr]
        v = self._bit(row, bit)
        if addr == kf.REG["ENABLE_FUSE_PROGRAM_STATUS"]:
            v = v & self._bit(0, 1)
        return self.overrides.get(addr, v)

    def _sbfe(self):
        return self._option(kf.OPT["opt_secured_burn_feature_enable"])

    def _allowed(self, kind):
        """Is a host write accepted?  S/M/G: DSOV = 0 opens the door; SBFE and the
        privilege masks decide what goes through; WRITE also needs programming
        enabled (PROGRAM_EN, nonFPF programming not disabled)."""
        st = self.boot_state
        if not st.alive or self._dsov() != 0:
            return False
        if kind == "sense":
            return st.plm_ctrl == 0xFFFFFFFF
        if self._sbfe() != 0 or st.plm_wdata != 0xFFFFFFFF or st.plm_ctrl != 0xFFFFFFFF:
            return False
        if kind == "write":
            return (self._option(kf.OPT["opt_disable_nonfpf_fuse_programming"]) == 0
                    and self._option(kf.REG["ENABLE_FUSE_PROGRAM_STATUS"]) == 1)
        return True

    def _supply(self):
        ps18 = self.s.get("PS18", kf.PM["PS18_OFF"]) & 0x1F
        gpio = self.s.get("GPIO19", kf.PM["GPIO19_LOW"])
        return ps18 == 0x01 and bool(gpio & (1 << 10)) and bool(gpio & (1 << 8))

    def programmed(self, row):
        return any(w[0] == row and w[2] for w in self.otp_writes)

    # -------------------------------------------------------------- register
    def rd32(self, addr):
        st = self.boot_state
        if not st.alive:
            return 0xFFFFFFFF
        a = addr & 0xFFFFFFFF
        if a == 0:
            return ID_REG
        if a == kf.REG["FUSECTRL"]:
            busy = self.now < self.busy_until
            return (5 if busy else kf.STATE["IDLE"]) << 16
        if a == kf.REG["FUSEADDR"]:
            return self.s.get("FUSEADDR", 0)
        if a == kf.REG["FUSERDATA"]:
            return self.s.get("FUSERDATA", 0)
        if a == kf.REG["FUSEWDATA"]:
            return self.s.get("FUSEWDATA", 0)
        if a == kf.REG["IFF_RECORD"]:
            return self.s.get("IFF_RECORD") or kf.iff_record(*self.iff_window())
        if a == kf.REG["IFF_SW_FUSING"]:
            return 1 if self.now < self.iff_busy_until else 0
        if a == kf.REG["EN_SW_OVERRIDE"]:
            return self.s.get("EN_SW_OVERRIDE", 0)
        if a == kf.REG["CRC_STATUS"]:
            return ((st.crc ^ 0x10) << 8) | st.crc      # M: 0x4555 on a healthy boot
        if a in OPTION_READOUTS or a in SECURE_ONES:
            return self._option(a) if a in OPTION_READOUTS else self.overrides.get(a, 1)
        if a == kf.PLM["WDATA"]:
            return st.plm_wdata
        if a == kf.PLM["FUSECTRL"]:
            return st.plm_ctrl
        if a == kf.PLM["OPT"]:
            return st.plm_opt
        if a == kf.PLM["DEBUGCTRL"]:
            return st.plm_debug
        if a == kf.PLM["FUSETIME"]:
            return 0xFFFFFF8F
        if a in kf.FPF_REGS.values():
            return self.fpf.get(self.fpf_name(a), 0) & 0xFFFFFFFF
        if a == kf.PM["PS18"] or a == kf.PM["GPIO19"]:
            return self.s.get("PS18" if a == kf.PM["PS18"] else "GPIO19", 0)
        if a == kf.REG["PRIV2INTFC"] or a == kf.REG["DEBUGCTRL"]:
            return self.s.get("generic", {}).get(a, 0)
        return self.s.get("generic", {}).get(a, BADF)

    def _refuse(self, addr, value):
        self.violations.append((addr, value))

    def wr32(self, addr, value):
        st = self.boot_state
        if not st.alive:
            self._refuse(addr, value)
            return
        a = addr & 0xFFFFFFFF
        value &= 0xFFFFFFFF
        if a == kf.REG["FUSECTRL"]:
            self._fusectrl(value)
        elif a == kf.REG["FUSEADDR"]:
            self.s["FUSEADDR"] = value
        elif a == kf.REG["FUSEWDATA"]:
            if self._allowed("wdata"):
                self.s["FUSEWDATA"] = value
            else:
                self._refuse(a, value)
        elif a == kf.REG["IFF_RECORD"]:
            if self._dsov() == 0:                       # M: PLM_E0 lets the host write it
                self.s["IFF_RECORD"] = ((value >> 16) & 0x3FF) << 16 | (value & 0x3FF)
            else:
                self._refuse(a, value)
        elif a == kf.REG["IFF_SW_FUSING"]:
            if value and self._dsov() == 0 and self.s.get("EN_SW_OVERRIDE") == 1:
                self.shadow[self.s.get("FUSEADDR", 0)] = self.s.get("FUSEWDATA", 0)
                self.iff_busy_until = self.now + 2e-6
            elif value:
                self._refuse(a, value)
        elif a == kf.REG["EN_SW_OVERRIDE"]:
            if self._dsov() == 0:
                self.s["EN_SW_OVERRIDE"] = value & 1
            else:
                self._refuse(a, value)
        elif a in OPTION_READOUTS and a != kf.REG["DISABLE_SW_OVERRIDE_STATUS"]:
            if self.s.get("EN_SW_OVERRIDE") == 1 and self._dsov() == 0:
                self.overrides[a] = value
            else:
                self._refuse(a, value)
        elif a in kf.PLM.values() or a in kf.FPF_REGS.values() or a == kf.REG["CRC_STATUS"]:
            self._refuse(a, value)
        elif a == kf.PM["PS18"] or a == kf.PM["GPIO19"]:
            if self._dsov() == 0:                       # G: PS18/GPIO19 only inside the window
                self.s["PS18" if a == kf.PM["PS18"] else "GPIO19"] = value
            else:
                self._refuse(a, value)
        elif a == kf.REG["PRIV2INTFC"] or a == kf.REG["DEBUGCTRL"]:
            self.s["generic"] = self.s.get("generic", {})
        else:
            self.s.setdefault("generic", {})[a] = value

    def _fusectrl(self, value):
        cmd = value & 0x3                              # M: command bits [1:0]
        row = self.s.get("FUSEADDR", 0)
        if cmd == kf.CMD["IDLE"]:
            self.busy_until = self.now
        elif cmd == kf.CMD["READ"]:
            self.s["FUSERDATA"] = self._sensed(row)
            self.busy_until = self.now + 3e-6
        elif cmd == kf.CMD["SENSE_CTRL"]:
            if not self._allowed("sense"):
                self._refuse(kf.REG["FUSECTRL"], value)
                return
            self.boot_state = replace(self.boot_state, blanked=frozenset())
            self.relatch()
            self.busy_until = self.now + 20e-6
        else:
            if not self._allowed("write") or not 0 <= row < 580:
                self._refuse(kf.REG["FUSECTRL"], value)
                return
            wdata = self.s.get("FUSEWDATA", 0)
            if self._supply():
                self.rows[row] |= wdata
                self.otp_writes.append((row, wdata, True, "burned"))
            else:
                self.otp_writes.append((row, wdata, False, "no supply"))
            self.busy_until = self.now + 20e-6


class SimWorld:
    """Dry-run world: card, Pico and a virtual power supply.

    The Pico holds a stored stock CCR, as after the operator's 'w'.  An armed
    Pico fires on *every* power-on, whatever the caller intended: that is what
    "armed" means.  power_cycle(glitch) is the operator's hunt cycle;
    power_cycle(None) is a clean cold boot (recovery, permanence check) only
    with a disarmed Pico."""

    sim = True

    def __init__(self, seed=1, profile="card2", iff_reaches_fpf=True, primary_rail=1, pd="gate"):
        self.card = SimCard(profile, seed, iff_reaches_fpf, primary_rail)
        self.pico = SimPico(pd=pd)     # wiring of the emulated firmware: pd= in 'v'
        self.pico.flash = "valid"
        self.late_fire = False        # test hook: the crossing is seen too late to fire
        self.no_fire = False          # test hook: the rail never crosses thr_mv
        self.cycles = 0
        self.last = None
        self.bar = SimBar0(self.card)
        self.fuse = FuseRegs(self.bar, sleeper=self.card.sleep)
        self.uuid = self.card.uuid
        self.bdf = "sim"
        self.power_on()                 # the card is up and idle when a session starts

    def bar0(self):
        return SimBar0(self.card)

    def power_off(self):
        """The operator removes the card's power: the rails fall, and only now
        can the trigger be armed (the firmware refuses while the rail is high)."""
        self.pico.rail_high = False
        self.pico.now = 0

    def power_on(self):
        """The rails are back: about 0.8 V on the NVVDD sense, 990 ADC counts."""
        self.pico.rail_high = True
        self.pico.now = 990

    def power_cycle(self, glitch=None):
        self.cycles += 1
        self.power_off()
        if glitch is not None:
            self.pico.arm(glitch)        # armed during the off phase, like the operator does
        self.power_on()
        if self.pico.armed and not self.no_fire:
            cfg = self.pico.cfg                    # an armed Pico fires on any power-on
            late = self.late_fire
            s = 0.0 if late else strength(cfg, self.card.rng, self.card.primary_rail)
            state = state_for_strength(s, self.card.rng)
            self.card.cold_boot(state)
            self.pico.armed, self.pico.fired = False, True
            self.pico.now = 990
            self.pico.result = (
                "src=%d thr=%d delay=%d width=%d count=%d gap=%d post=%d mask=%d trig=%d lat_us=%d "
                "late_us=%d pex0=0 pexrel_us=%d trace=%s skipped=%d" % (
                    cfg.src, cfg.thr_mv, cfg.delay_us, cfg.width_us, cfg.count, cfg.gap_us,
                    cfg.post_us, cfg.mask, cfg.thr_mv * 4095 // 3300, 4, 900 if late else 4,
                    cfg.delay_us + 180, "ok", 1 if late else 0))
            self.pico.trace_data = self._trace(cfg, alive=state.alive, late=late)
            self.last = dict(cycle=self.cycles, strength=round(s, 4), state=_name(state))
            return self.last
        self.card.cold_boot(STOCK)
        self.last = dict(cycle=self.cycles, strength=0.0,
                         state="clean" if not self.pico.armed else "clean-armed")
        return self.last

    @staticmethod
    def _trace(cfg, alive=True, late=False):
        """ADC capture like 'y' prints it: 1500 samples (3 ms) before t0, then
        min(8192, post_us / 2 + 2000) samples, 2 us each."""
        thr = cfg.thr_mv * 4095 // 3300
        top = 900
        pre = [thr * i // 1500 for i in range(1500)]
        post = []
        for i in range(min(8192, cfg.post_us // 2 + 2000)):
            us = i * 2
            v = min(top, thr + (top - thr) * i // 400) if alive else 0
            if not late:
                for k in range(cfg.count):
                    start = cfg.delay_us + k * (cfg.width_us + cfg.gap_us)
                    if start <= us < start + cfg.width_us:
                        v //= 3
            post.append(v)
        samples = pre + post
        lines = ["trace n=%d first=%d t0=%d ns_per=2000 over=0 ring=16384" % (len(samples), 0, 1500)]
        for i in range(0, len(samples), 8):
            lines.append(" ".join("%03X" % x for x in samples[i:i + 8]))
        return lines


def _name(state):
    if not state.alive:
        return "lost"
    if state.sticky and state.crc != kf.CRC_OK:
        return "over"
    if state.sticky and state.plm_wdata == 0xFFFFFFFF:
        return "golden"
    if state.sticky:
        return "hit"
    if state.blanked:
        return "under"
    return "stock"
