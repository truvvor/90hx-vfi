"""Liveness check of BAR0: the register at offset 0 is PMC_BOOT_0 (arch byte 0xB7
on GA10x), not the PCI vendor:device.  Learned on the stand, 14.12.2026."""
from fix90 import ga102kf as kf
from fix90.classify import classify


def test_link_ok_by_arch_byte():
    assert kf.link_ok(0xB72000A1)                      # measured on the stand
    for value in (0xFFFFFFFF, 0, 0xBADF5040, 0xBADF1020, kf.PCI_ID, 0x17000000):
        assert not kf.link_ok(value)


def test_classify_uses_it():
    reads = {name: 0 for name in ("PCIE_ID", "FUSECTRL", "CRC_STATUS", "DISABLE_SW_OVERRIDE_STATUS",
                                   "ENABLE_FUSE_PROGRAM_STATUS", "PLM_FUSECTRL", "PLM_OPT", "PLM_WDATA",
                                   "opt_secured_burn_feature_enable", "opt_disable_nonfpf_fuse_programming",
                                   "opt_disable_fpf_fuse_programming")}
    reads.update(PCIE_ID=0xB72000A1, CRC_STATUS=0x4555, DISABLE_SW_OVERRIDE_STATUS=1, ENABLE_FUSE_PROGRAM_STATUS=1,
                 PLM_FUSECTRL=0xFFFFFFFF, PLM_OPT=0xFFFFFFFF, PLM_WDATA=0xFFFFFFFF, FUSECTRL=0x00040000)
    assert classify(reads).state == "stock"
    reads["PCIE_ID"] = 0xBADF5040
    assert classify(reads).state == "lost"
