"""Static contract of firmware/90hx: the REFIN pull-down actuator."""
import re
from pathlib import Path

FW = Path(__file__).resolve().parents[3] / "firmware" / "90hx"


def _body(src, name):
    m = re.search(r"\nstatic (?:inline )?void %s\(uint pin[^)]*\) \{\n(.*?)\n\}\n" % name, src, re.S)
    assert m, name
    return m.group(1)


def _branches(body):
    m = re.search(r"#if PD_DIRECT\n(.*?)#else\n(.*?)#endif", body, re.S)
    assert m, "no PD_DIRECT switch"
    return m.group(1), m.group(2)


def test_direct_wiring_pad_is_interlocked():
    src = (FW / "pwmvid.c").read_text(encoding="utf-8")
    init_direct, _ = _branches(_body(src, "pd_init"))
    assert "gpio_set_outover(pin, GPIO_OVERRIDE_LOW)" in init_direct
    assert "gpio_set_oeover(pin, GPIO_OVERRIDE_LOW)" in init_direct
    set_direct, set_gate = _branches(_body(src, "pd_set"))
    assert "gpio_set_oeover(pin, on ? GPIO_OVERRIDE_HIGH : GPIO_OVERRIDE_LOW)" in set_direct
    # the pad can never be driven high in the direct wiring
    for chunk in (init_direct, set_direct):
        assert "gpio_put(pin, 1)" not in chunk and "GPIO_OUT" not in chunk
    # the gate wiring is the stock one: high = on, high-Z = off
    assert "gpio_put(pin, 1)" in set_gate and "gpio_set_dir(pin, GPIO_OUT)" in set_gate


def test_wiring_default_and_status_field():
    board = (FW / "board.h").read_text(encoding="utf-8")
    assert re.search(r"#ifndef PD_DIRECT\n#define PD_DIRECT 0\n", board)
    assert '#define PD_WIRING "direct"' in board and '#define PD_WIRING "gate"' in board
    src = (FW / "pwmvid.c").read_text(encoding="utf-8")
    assert 'printf(" pd=%s\\n", PD_WIRING);' in src
    cmake = (FW / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "PD_DIRECT=${FIX90_PD_DIRECT}" in cmake and "set(FIX90_PD_DIRECT 0 CACHE" in cmake
