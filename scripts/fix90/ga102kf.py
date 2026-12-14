"""Verified GA102 fuse knowledge for the CMP 90HX repair tool.

Evidence tag on every fact:
  H  vendor header vendor/hwref/ampere/ga102/dev_fuse.h (addresses, field widths)
  M  measured on live hardware in this project (reads unless stated otherwise)
  S  NVIDIA MODS source, diag/mods/gpu/fuse/hwaccess/{ga10x,ampere,gpu}fuseaccessor.cpp
     (the factory programming procedure for GA10x)
  C  candidate fuse map ga102_f.candidate-457 (data/ga102_f_options457.json);
     hints only, reconciled against 4 card dumps with 0 mismatches in 195 options
  G  GA100 cmp-unlock practice, NOT verified on GA102
Nothing in this module performs I/O.
"""
from __future__ import annotations

import json
from pathlib import Path

BAR_BYTES = 16 << 20                      # M  resource0 window on the 90HX host
DEVID = (0x10DE, 0x220D)                  # M  CMP 90HX
CARD2_UUID = "GPU-b4244fad-f240-69bd-ff7c-67fc70459104"        # M  broken card, 01:00.0
GOOD_UUID = "GPU-ad7f1d50-5d83-50c4-c1d9-358f9a0b8053"         # M  reference card, never written
NUM_ROWS = 768                            # M  dumps are 768 rows; 580+ hold keys

# ---------------------------------------------------------------- main fuse block
REG = {                                    # H
    "FUSECTRL": 0x820000, "FUSEADDR": 0x820004, "FUSERDATA": 0x820008,
    "FUSEWDATA": 0x82000C, "FUSETIME_RD1": 0x820010, "FUSETIME_RD2": 0x820014,
    "FUSETIME_PGM1": 0x820018, "FUSETIME_PGM2": 0x82001C, "PRIV2INTFC": 0x820028,
    "EN_SW_OVERRIDE": 0x820040, "IFF_RECORD": 0x820050, "FUSETESTRDATA": 0x82005C,
    "DEBUGCTRL": 0x820060, "SPARE_ADDR_START": 0x820068,
    "SPARE_ENDIS_ADDR_START": 0x82006C, "CRC_STATUS": 0x820070,
    "ENABLE_FUSE_PROGRAM_STATUS": 0x820078, "DISABLE_SW_OVERRIDE_STATUS": 0x820084,
    "IFF_SW_FUSING": 0x820088,
}
PLM = {                                    # H  privilege-level masks (FFFFFFFF = every level may write)
    "DEBUGCTRL": 0x8200E0, "FUSETIME": 0x8200E4, "WDATA": 0x8200F4,
    "FUSECTRL": 0x8200F8, "OPT": 0x8200FC,
}
OPT = {                                    # H  option readout registers
    "opt_debug_feature_sw_override_enable": 0x820148,
    "opt_secure_pjtag_access_wr_secure": 0x820170,
    "opt_secure_fuse_clk_wr_secure": 0x820310,
    "opt_secured_burn_feature_enable": 0x820314,       # "SBFE"
    "opt_secure_ism_wr_secure": 0x820318,
    "opt_disable_nonfpf_fuse_programming": 0x82031C,
    "opt_disable_fpf_fuse_programming": 0x820358,
    "opt_priv_sec_en": 0x820434,
    "opt_secure_fuse_wdata_wr_secure": 0x82048C,
    "opt_debug_sw_override_enable": 0x820E20,
}
for _i in range(7):                           # H  i2c0..i2c6, stride 8 (0x820104 .. 0x820134)
    OPT["opt_secure_pmgr_i2c%d_wr_secure" % _i] = 0x820104 + 8 * _i
FPF_BASE = 0x82426C                        # H  OPT_FPF_FIELD_FEATURE_CONTROL_0
FPF = {                                    # H
    "FC": {n: FPF_BASE + 4 * n for n in range(32)},
    "SKU_CONVERSION": 0x8242EC, "TPC_ENABLED_COUNT0": 0x8242F0,
    "TPC_ENABLED_COUNT1": 0x8242F4, "OVERLOCK_INFO": 0x8242F8,
    "SPARE_FUSES_0": 0x8242FC, "SPARE_FUSES_1": 0x824304, "SPARE_FUSES_2": 0x824308,
    "SPARE_FUSES_3": 0x82430C, "SPARE_FUSES_4": 0x824310,
    "SPARE_FUSES_5": 0x824314, "SPARE_FUSES_6": 0x824318, "SPARE_FUSES_7": 0x82431C,
}
PM = {                                     # M  power sequencing for programming
    "PS18": 0x11802C, "PS18_ON": 0x00000001, "PS18_OFF": 0x00000010,   # S/M SET=1,RESET=0 / SET=0,RESET=1
    "GPIO19": 0x1188EC, "GPIO19_HIGH": 0x00044500, "GPIO19_LOW": 0x00040400,  # FUSE_EN
    "PS18_SETTLE_US": 100,                                            # S  PS18_RESET_DELAY_US
}
CMD = {"IDLE": 0, "READ": 1, "WRITE": 2, "SENSE_CTRL": 3}                 # H
STATE = {"RESET": 0, "POST_RESET": 1, "LOAD_ROW0": 2, "LOAD_ROW1": 3, "IDLE": 4,
         "READ_SETUP": 5, "READ_STROBE": 6, "SAMPLE_FUSES": 7, "READ_HOLD": 8,
         "FUSE_SRC_SETUP": 9, "WRITE_SETUP": 0xA, "WRITE_ADDR_SETUP": 0xB,
         "WRITE_PROGRAM": 0xC, "WRITE_ADDR_HOLD": 0xD, "FUSE_SRC_HOLD": 0xE}  # H
CRC_OK = 0x55                             # M  low byte of CRC_STATUS on a healthy boot
PCI_ID = (DEVID[0] << 16) | DEVID[1]       # sysfs vendor:device; NOT what BAR0 + 0 holds
PMC_ARCH = 0xB7                            # M  PMC_BOOT_0[31:24]: GA10x family (GA100 = 0x17)


def link_ok(value):
    """BAR0 + 0 answered on a readable link: arch byte GA10x.  All ones,
    0xBADF5040 and 0xBADF1020 carry another arch byte.  (First stand run,
    14.12.2026: a healthy card read 0xB72000A1 and was called "lost".)"""
    return (value >> 24) & 0xFF == PMC_ARCH

# ---------------------------------------------------------------- raw-row facts
STOCK_ROWS_0_3 = [0x09AABD17, 0x09AABD17, 0xA5CE954C, 0xA5CE954C]       # M  identical on both cards
# M  rows 192..199 as they are on the broken card today (historical burns; the
#    reference card and both factory dumps have 0 there)
CARD2_ROWS = {192: 0xFFFFFFFF, 193: 0x00000003, 196: 0x000156BF, 197: 0x00000011,
              198: 0x082014BD, 199: 0x08000000}
IFF_START, IFF_LAST = 518, 575            # M  IFF_RECORD = 0x023F0206 on every 90HX seen
IFF_FACTORY = [                           # M  factory IFF program, identical on two cards
    0x01373A3D, 0x00000008, 0x000C847D, 0x00000040, 0x000C803D, 0x00000000, 0x000C80BD, 0x08000000,
    0x000C803D, 0x8210F08F, 0x000C807D, 0x00000002, 0x000C803D, 0x8238F08F, 0x000C807D, 0x00000000,
    0x000C803D, 0x00000000, 0x000C80BD, 0x00000000, 0x000C847D, 0x00000021, 0x000C84BD, 0x00040B8F,
    0x0122673D, 0x00000000, 0x011838BD, 0x00044B8F, 0x011839FD, 0x00000000, 0x011838FD, 0x00048B8F,
    0x01183A3D, 0x00000000, 0x000E20BD, 0x00002001, 0x002106BD, 0x0000EF8F, 0x013709BC, 0x077FFFFF,
    0x70000000, 0x01370BFD, 0x00000006, 0x013709BC, 0xFEFFFFFF, 0x01000000, 0x008C2C3C, 0xFF7FDFFB,
    0x00802004, 0x000020FC, 0xDFFFFFF3, 0x2000000C, 0x013709BD, 0x71000000, 0x012267FD, 0x00000040,
    0x00012E3D, 0x00000001,
]

# Option bits that gate the repair.  (row, bit) are PRI positions; the RED copy is
# row+1 at the same bit.  C for row/bit, H for the readout register.
OPTION_BITS = {
    "enable_fuse_program": (0, 0, "ENABLE_FUSE_PROGRAM_STATUS"),
    "disable_fuse_program": (0, 1, None),
    "disable_sw_override": (0, 2, "DISABLE_SW_OVERRIDE_STATUS"),            # "DSOV"
    "opt_secured_burn_feature_enable": (0, 4, "OPT.secured_burn"),
    "opt_disable_nonfpf_fuse_programming": (0, 5, "OPT.nonfpf_disable"),
    "opt_debug_sw_override_enable": (0, 26, "OPT.debug_swo"),
    "opt_secure_fuse_wdata_wr_secure": (18, 20, "OPT.wdata_wr_secure"),
}

def _fpf_regs():
    d = {}
    for n, a in FPF["FC"].items():
        d["FC_%d" % n] = a
    for k in ("SKU_CONVERSION", "TPC_ENABLED_COUNT0", "TPC_ENABLED_COUNT1", "OVERLOCK_INFO",
              "SPARE_FUSES_0", "SPARE_FUSES_1", "SPARE_FUSES_2", "SPARE_FUSES_3", "SPARE_FUSES_4"):
        d[k] = FPF[k]
    return d

FPF_REGS = _fpf_regs()

# M  row -> register slices, verified by reading all 14 non-zero fields on the broken
#    card.  (register, PRI row, RED row, lo, hi).  The FPF data pairs are PRI = odd,
#    RED = even (H: FC_16 PRI_ALIAS 0xBF / RED_ALIAS 0xC0, SPARE_4 0xC7/0xC8).
FPF_FIELDS = []
for _n in range(32):                                   # FEATURE_CONTROL 0..31, 4 bits each
    _pri = 187 + 2 * (_n // 8)                          # FC0-7 <- 187, FC8-15 <- 189, ...
    _red = _pri + 1
    FPF_FIELDS.append(("FC_%d" % _n, _pri, _red, 4 * (_n % 8), 4 * (_n % 8) + 3))
FPF_FIELDS += [
    ("SKU_CONVERSION", 195, 196, 0, 15), ("TPC_ENABLED_COUNT0", 195, 196, 16, 23),
    ("TPC_ENABLED_COUNT1", 195, 196, 24, 31),
    ("OVERLOCK_INFO", 197, 198, 0, 3), ("SPARE_FUSES_0", 197, 198, 4, 6),
    ("SPARE_FUSES_1", 197, 198, 7, 14), ("SPARE_FUSES_2", 197, 198, 15, 22),
    ("SPARE_FUSES_3", 197, 198, 23, 31),
    ("SPARE_FUSES_4", 199, 200, 23, 31),                # M  bit 27 -> 0x10; H width 9
]

def fpf_decode(rows):
    """Decode the FPF readout registers from raw OTP rows (M, RED-priority rule).
    `rows` is indexed by row number; a sequence of 16 values stands for rows 187..202."""
    base = 0 if len(rows) > 202 else -187
    out = {}
    for name, pri, red, lo, hi in FPF_FIELDS:
        sel = rows[base + red] if rows[base + red] != 0 else rows[base + pri]
        out[name] = (sel >> lo) & ((1 << (hi - lo + 1)) - 1)
    return out

def booter_gate_ok(spares4):
    """M  booter gate: (0x824310 & 0xFF).bit_length() <= 1, i.e. SPARE_4 low byte in (0, 1)."""
    return (spares4 & 0xFF).bit_length() <= 1

def iff_record(start, last):
    """H  IFF_RECORD = LAST << 16 | START."""
    return ((last & 0x3FF) << 16) | (start & 0x3FF)

# ---------------------------------------------------------------- repair plans
# Each plan is an irreversible OTP write, executed only inside a golden window.
#  rows    : raw row -> final value (only 0->1 bits are ever programmed)
#  why     : one-line mechanism
#  needs   : gates that must read open in addition to the five golden reads
#  verify  : registers that must show the fix after the next cold boot
PLANS = {
    "row200": {
        "rows": {200: 0x00800000},
        "order": [200],
        "why": "RED copy of SPARE_FUSES_4[31:23] := 1; decoder switches to the non-zero RED row "
               "(rule measured on 5 fields), SPARE_4 becomes 0x001 = stock value.",
        "needs": {"nonfpf_programming": True},
        "verify": {"SPARE_FUSES_4": 1},
        "risk": "low: single bit, no new IFF record; if the RED rule does not hold for this pair "
                "SPARE_4 stays 0x10 (nothing gets worse).",
    },
    "iff516": {
        "rows": {516: 0x0824313D, 517: 0x00000001},
        # data word first: an instruction without its data word would read 0xFFFFFFFF
        # (blank) and write it to SPARE_4; a lone data word is never executed
        "order": [517, 516],
        "why": "IFF WRITE_DW(0x824310, 1) placed before the first factory record; the IFF "
               "window auto-expands left (IFF_RECORD 0x023F0206 -> 0x023F0204).",
        "needs": {"nonfpf_programming": True, "sbfe_off": True, "pretest": "iff516"},
        "verify": {"SPARE_FUSES_4": 1, "IFF_RECORD_START": 516},
        "risk": "medium: depends on the IFF engine reaching the FPF readout register - run the "
                "SW-IFF pretest first (non-permanent) and fall back to row200 if it fails.",
    },
}
FORBIDDEN_ROWS = set(range(192, 200)) | set(range(518, 580))   # M  payload rows / factory IFF
VOLATILE_REGS = set(REG.values()) | set(PLM.values()) | set(OPT.values()) | set(PM.values())

def plan_targets(plan):
    """Rows of a plan in programming order, as [(row, final_value)]."""
    p = PLANS[plan]
    order = p.get("order") or sorted(p["rows"])
    return [(r, p["rows"][r]) for r in order]

def options():
    """C  the 457-option candidate map: list of dicts."""
    p = Path(__file__).with_name("data") / "ga102_f_options457.json"
    raw = json.loads(p.read_text(encoding="utf-8"))
    keys = ("name", "type", "bits", "pri_row", "pri_c0", "pri_c1", "red_row", "red_c0", "red_c1", "reg")
    return [dict(zip(keys, o)) for o in raw]

def option_by_name(name):
    for o in options():
        if o["name"] == name:
            return o
    raise KeyError(name)
