"""Post-shot classification.  Only register reads are evidence.

Vocabulary (carried over from the GA100 cmp-unlock work, M = measured here):
  stock  DSOV=1, CRC low byte 0x55                - normal boot, nothing open
  under  DSOV=1 (window closed) with other flips  - dip too shallow
  hit    DSOV=0, CRC 0x55, PLM_FUSECTRL/PLM_OPT open, but not every gate
  golden DSOV=0, CRC 0x55, state IDLE, PLM_FUSECTRL = PLM_OPT = PLM_WDATA = FFFFFFFF
  over   DSOV=0 but CRC != 0x55                   - dip too deep
  warm   CRC one bit away from 0x55               - dip on the edge of the window
  lost   BAR0 reads all ones
  poison FUSECTRL state 0xBADF
"""
from __future__ import annotations

from dataclasses import dataclass, field

from . import ga102kf as kf

SNAPSHOT_REGS = [
    "PCIE_ID", "FUSECTRL", "CRC_STATUS", "DISABLE_SW_OVERRIDE_STATUS",
    "ENABLE_FUSE_PROGRAM_STATUS", "PLM_FUSECTRL", "PLM_OPT", "PLM_WDATA", "PLM_DEBUGCTRL",
    "opt_secured_burn_feature_enable", "opt_disable_nonfpf_fuse_programming",
    "opt_disable_fpf_fuse_programming", "opt_secure_fuse_wdata_wr_secure",
    "opt_debug_sw_override_enable", "IFF_RECORD", "IFF_SW_FUSING", "EN_SW_OVERRIDE",
    "DEBUGCTRL", "SPARE_FUSES_4", "SPARE_FUSES_0", "SPARE_FUSES_1", "SPARE_FUSES_2",
    "SPARE_FUSES_3", "OVERLOCK_INFO", "SKU_CONVERSION", "TPC_ENABLED_COUNT0",
    "TPC_ENABLED_COUNT1", "FC_24", "PS18", "GPIO19",
]
PLAN_ROWS = {p: sorted(kf.PLANS[p]["rows"]) for p in kf.PLANS}


def snapshot(fuse, rows=(), iff_window=False):
    """Read every classification register; rows are optional (slower)."""
    reads = {}
    for name in SNAPSHOT_REGS:
        reads[name] = fuse.rd(name)
    if iff_window:
        rows = tuple(rows) + tuple(range(kf.IFF_START, kf.IFF_LAST + 1))
    for r in sorted(set(rows)):
        reads["row%d" % r] = fuse.read_row(r, isolate_iff=True)
    return reads


def popcount(v):
    return bin(v).count("1")


@dataclass
class Verdict:
    state: str
    gates: dict = field(default_factory=dict)
    notes: list = field(default_factory=list)
    spare4: int = None
    reads: dict = field(default_factory=dict)

    def golden_for(self, plan=None):
        """The five golden reads plus the plan's preconditions.  SBFE and
        WDATA_WR_SECURE are not preconditions: arm() overrides them once DSOV reads 0."""
        if self.state != "golden":
            return False
        for gate, need in (kf.PLANS[plan]["needs"].items() if plan else ()):
            if gate in ("sbfe_off", "pretest"):
                continue
            if need and not self.gates.get(gate):
                return False
        return True

    @property
    def booter_ok(self):
        return self.spare4 is not None and kf.booter_gate_ok(self.spare4)

    def summary(self):
        g = ",".join("%s=%s" % (k, "open" if v else "CLOSED") for k, v in self.gates.items())
        s = "%s  %s" % (self.state, g)
        if self.spare4 is not None:
            s += "  SPARE_4=0x%X%s" % (self.spare4, "" if self.booter_ok else " (booter gate closed)")
        return s


def classify(reads):
    v = Verdict("stock", reads=dict(reads))
    if not kf.link_ok(reads.get("PCIE_ID", 0xFFFFFFFF)):  # all ones / 0xbadf5040 / 0xbadf1020: other arch byte
        v.state = "lost"
        v.notes.append("BAR0 unreadable: PCI ID reads 0x%08X" % (reads.get("PCIE_ID") or 0))
        return v
    ctrl = reads["FUSECTRL"]
    if state_of(ctrl) == 0xBADF:
        v.state = "poison"
        v.notes.append("FUSECTRL poisoned")
        return v
    crc = reads["CRC_STATUS"] & 0xFF
    dsov = reads["DISABLE_SW_OVERRIDE_STATUS"]
    v.spare4 = reads.get("SPARE_FUSES_4")
    g = v.gates
    g["dsov"] = dsov == 0
    g["crc"] = crc == kf.CRC_OK
    g["plm_fusectrl"] = reads["PLM_FUSECTRL"] == 0xFFFFFFFF
    g["plm_opt"] = reads["PLM_OPT"] == 0xFFFFFFFF
    g["plm_wdata"] = reads["PLM_WDATA"] == 0xFFFFFFFF
    g["idle"] = state_of(ctrl) == kf.STATE["IDLE"]
    g["program_en"] = reads["ENABLE_FUSE_PROGRAM_STATUS"] == 1
    g["sbfe_off"] = reads["opt_secured_burn_feature_enable"] == 0
    g["nonfpf_programming"] = reads["opt_disable_nonfpf_fuse_programming"] == 0
    g["fpf_programming"] = reads["opt_disable_fpf_fuse_programming"] == 0
    if reads.get("row199") is not None and "row200" in reads and reads["row200"] != 0:
        v.notes.append("row 200 already programmed (0x%08X)" % reads["row200"])
    five = g["dsov"] and g["crc"] and g["plm_fusectrl"] and g["plm_opt"] and g["plm_wdata"] and g["idle"]
    if g["dsov"] and not g["crc"]:
        v.state = "over"
        v.notes.append("CRC 0x%02X" % crc)
    elif not g["dsov"] and not g["crc"]:
        v.state = "under"
        v.notes.append("CRC 0x%02X" % crc)
    elif not g["dsov"]:
        v.state = "stock" if dsov == 1 else "under"
        if not g["program_en"]:
            v.state = "under"
            v.notes.append("PROGRAM_EN = 0")
        if popcount(crc ^ kf.CRC_OK) == 1:
            v.state = "warm"
    elif five:
        v.state = "golden"
        if not g["program_en"]:
            v.notes.append("PROGRAM_EN = 0: re-sense (SENSE_CTRL) before burning")
        if not g["sbfe_off"]:
            v.notes.append("SBFE = 1: must be overridden (plan iff516) / irrelevant for row200")
    else:
        v.state = "hit"
        if not g["plm_wdata"]:
            v.notes.append("PLM_WDATA closed: cannot program")
        if not g["plm_fusectrl"] or not g["plm_opt"]:
            v.notes.append("PLM FUSECTRL/OPT not fully open")
        if not g["idle"]:
            v.notes.append("FUSECTRL state %d" % state_of(ctrl))
    return v


def state_of(ctrl):
    return (ctrl >> 16) & 0x1F


def decode_rows(reads, first=187, last=202):
    rows = [0] * (last + 1)
    for r in range(first, last + 1):
        if "row%d" % r in reads:
            rows[r] = reads["row%d" % r]
    return rows
