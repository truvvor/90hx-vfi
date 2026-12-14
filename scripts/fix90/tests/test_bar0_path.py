"""sysfs path of a PCI function: the first real-hardware run (14.12.2026, stand)
failed with "no such PCI device" because the colons were stripped from the BDF."""
from fix90 import bar0


def test_bdf_path_keeps_colons():
    assert bar0.bdf_path("0000:03:00.0") == "/sys/bus/pci/devices/0000:03:00.0"
    assert bar0.bdf_path("0000:01:00.0") == "/sys/bus/pci/devices/0000:01:00.0"


def test_bdf_path_adds_domain_and_lowercases():
    assert bar0.bdf_path("03:00.0") == "/sys/bus/pci/devices/0000:03:00.0"
    assert bar0.bdf_path(" 0000:0B:00.0 ") == "/sys/bus/pci/devices/0000:0b:00.0"


def test_bdf_path_rejects_garbage():
    for bad in ("00000300.0", "3:0", "0000:03", "0000:03:00", "0000:003:0.0", "00000:03:00.0"):
        try:
            bar0.norm_bdf(bad)
        except bar0.Bar0Error:
            continue
        raise AssertionError("accepted %r" % bad)
