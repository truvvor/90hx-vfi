#!/usr/bin/env python3
"""Host client and calibration flow for the 90HX Pico 2 PWMVID injector.

The firmware is firmware/90hx/pwmvid.c; wiring is docs/90hx-pico2-injector.md.
Every command is a line and ends with `ok` or `err <reason>`.

Calibration is the ADC servo, not a duty measurement:

  1. record-v0           before R972 removal, stock boot + idle
  2. calibrate --v0 N    calib-mode servo, release PEX_RST, idle recheck
  3. persist             only after the idle recheck agrees

`calibrate --persist` refuses to write the flash slot when the idle reading
is more than 5 counts off; run `servo` again in the idle state (or pass
`--refine`) first.

`calibrate` also refuses to start while a stock slot is stored
(`flash != none`), because `p` pulls the running card into reset: run
`erase-stock` first.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from typing import Any

CCR_MIN = 2
CCR_MAX = 219
IDLE_TOLERANCE_COUNTS = 5
PREPARE_MIN_DROP = 20

# Mirrors the dispatch table in firmware/90hx/pwmvid.c.  The contract test
# keeps the two sides from drifting.
# a q Q: rail-edge trigger (firmware/90hx/pwmvid.c, "rail-edge trigger").
PROTOCOL_COMMANDS = frozenset("v d s c j J r g w y b p e z k m x n i a A q Q".split())   # A: fix90 deferred arm

# Fields of the `glitch done` echo; they are the values the firmware used
# after clamping (pw/gap >= 5, pulses 1..16, delay 0..5000, post 0..100000).
GLITCH_ECHO_KEYS = ("dip", "pw", "gap", "pulses", "delay", "post",
                    "steps", "trace")

# Fields of the `runt done` echo, i.e. the widths after clamping
# (a/b/c 0..100000000 ns, n 0..16) plus the firmware's own measurement.
RUNT_ECHO_KEYS = ("a", "b", "c", "n", "ameas", "bmeas", "cmeas", "rst")

SYSFS_PCI = "/sys/bus/pci/devices"
# Commands that change the card, the rail, PEX_RST or the stored slot.
STATE_CHANGING = frozenset({
    "set", "servo", "hold", "release", "pulse", "persist", "prepare",
    "erase-stock", "glitch", "runt", "fb-inject", "rst-inj", "crowbar", "pex-inj", "rst-test", "record-v0",
    "calibrate",
})


HARD_DRIVERLESS = frozenset({"record-v0", "calibrate"})


def driver_gate(cmd: str, driver: str | None, allow_bound: bool = False) -> bool:
    """True when `cmd` may run with `driver` bound (None means no driver).

    The bench escape hatch covers Pico-only commands only: V0 and calibration
    always need the card driverless, otherwise their readings are invalid.
    """
    if cmd not in STATE_CHANGING or not driver:
        return True
    return allow_bound and cmd not in HARD_DRIVERLESS


def bound_driver(sysfs_root: str = SYSFS_PCI) -> str | None:
    """Name of the driver bound to a 10de:220d card, or None.

    The experiments require the card to have no driver: nvidia owns the same
    BAR0 and re-locks the VRM.  Unreadable sysfs entries are ignored.
    """
    try:
        entries = os.listdir(sysfs_root)
    except OSError:
        return None
    for name in entries:
        base = os.path.join(sysfs_root, name)
        try:
            with open(os.path.join(base, "vendor")) as fh:
                vendor = fh.read().strip()
            with open(os.path.join(base, "device")) as fh:
                device = fh.read().strip()
        except OSError:
            continue
        if vendor != "0x10de" or device != "0x220d":
            continue
        link = os.path.join(base, "driver")
        if os.path.islink(link):
            return os.path.basename(os.path.realpath(link))
    return None


class CardError(RuntimeError):
    pass


class SerialLink:
    """pyserial wrapper; imported lazily so tests do not need pyserial."""

    def __init__(self, port: str, baud: int = 115200, read_timeout: float = 0.2):
        try:
            import serial  # noqa: PLC0415 - optional hardware dependency
        except ImportError as exc:
            raise RuntimeError(
                "pyserial is required for hardware access: "
                "python3 -m pip install --user pyserial") from exc
        self._ser = serial.Serial(port, baud, timeout=read_timeout)

    def write_line(self, line: str) -> None:
        self._ser.write((line + "\n").encode())

    def read_line(self) -> str | None:
        raw = self._ser.readline()
        if not raw:
            return None
        return raw.decode(errors="replace").rstrip("\r\n")

    def close(self) -> None:
        self._ser.close()


def parse_kv(line: str) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for token in line.split():
        if "=" not in token:
            continue
        key, value = token.split("=", 1)
        if value.endswith("%"):
            value = value[:-1]
        elif value.endswith("MHz"):
            value = value[:-3]
        try:
            out[key] = int(value)
        except ValueError:
            try:
                out[key] = float(value)
            except ValueError:
                out[key] = value
    return out


def parse_status(line: str) -> dict[str, Any]:
    parsed = parse_kv(line)
    for key in ("clk", "wrap", "ccr", "adc", "mv", "stock"):
        if key in parsed and not isinstance(parsed[key], int):
            raise CardError(f"status: bad {key} in {line!r}")
    return parsed


def parse_adc(line: str) -> dict[str, int]:
    parsed = parse_kv(line)
    try:
        return {"avg": int(parsed["avg"]), "n": int(parsed["n"]),
                "mv": int(parsed["mv"])}
    except (KeyError, TypeError, ValueError) as exc:
        raise CardError(f"adc: bad line {line!r}") from exc


def parse_servo(lines: list[str]) -> dict[str, Any]:
    summary: dict[str, Any] = {"follow_delta": None, "steps": [], "done": None}
    for line in lines:
        if line.startswith("servo follow"):
            summary["follow_delta"] = int(parse_kv(line)["delta"])
        elif line.startswith("servo step"):
            parsed = parse_kv(line)
            summary["steps"].append({"ccr": int(parsed["ccr"]),
                                     "adc": int(parsed["adc"])})
        elif line.startswith("servo done"):
            parsed = parse_kv(line)
            summary["done"] = {
                "ccr": int(parsed["ccr"]),
                "adc": int(parsed["adc"]),
                "target": int(parsed["target"]),
                "status": str(parsed["status"]),
            }
    if summary["done"] is None:
        raise CardError(f"servo: missing done line in {lines!r}")
    return summary


def trace_times(header: dict[str, Any], count: int) -> list[float] | None:
    """Time of each sample relative to t0 (PEX_RST release), in us."""
    t0 = header.get("t0")
    ns_per = header.get("ns_per")
    first = header.get("first")
    if not all(isinstance(v, int) for v in (t0, ns_per, first)):
        return None
    return [round((first + i - t0) * ns_per / 1000.0, 3) for i in range(count)]


def choose_closest(prev_adc: int, cur_adc: int, target: int) -> int:
    """The firmware's closest-CCR rule: keep prev only if strictly closer."""
    return prev_adc if abs(prev_adc - target) < abs(cur_adc - target) else cur_adc


def servo_report(summary: dict[str, Any]) -> dict[str, Any]:
    """Cross-check the firmware's final CCR against every observed step."""
    done = summary["done"]
    observations = [(step["ccr"], step["adc"]) for step in summary["steps"]]
    observations.append((done["ccr"], done["adc"]))
    best_ccr, best_adc = observations[0]
    for ccr, adc in observations[1:]:
        if choose_closest(best_adc, adc, done["target"]) == adc:
            best_ccr, best_adc = ccr, adc
    summary["best_observed"] = {
        "ccr": best_ccr,
        "adc": best_adc,
        "agrees": best_ccr == done["ccr"],
    }
    return summary


class Card:
    def __init__(self, link: Any, timeout: float = 2.0):
        self.link = link
        self.timeout = timeout

    def close(self) -> None:
        close = getattr(self.link, "close", None)
        if close:
            close()

    def drain(self) -> None:
        while self.link.read_line() is not None:
            pass

    def _cmd(self, line: str, timeout: float | None = None) -> list[str]:
        self.link.write_line(line)
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        out: list[str] = []
        while time.monotonic() < deadline:
            reply = self.link.read_line()
            if reply is None:
                continue
            if reply == "ok":
                return out
            if reply.startswith("err"):
                raise CardError(f"{line}: {reply}")
            out.append(reply)
        raise CardError(f"{line}: timeout")

    def status(self) -> dict[str, Any]:
        lines = self._cmd("v")
        if not lines:
            raise CardError("v: empty response")
        return parse_status(lines[0])

    def adc(self) -> dict[str, int]:
        lines = self._cmd("s")
        if not lines:
            raise CardError("s: empty response")
        return parse_adc(lines[0])

    def set_ccr(self, ccr: int) -> dict[str, Any]:
        if not CCR_MIN <= ccr <= CCR_MAX:
            raise ValueError(f"ccr {ccr} outside {CCR_MIN}..{CCR_MAX}")
        lines = self._cmd(f"d {ccr}")
        return parse_kv(lines[0]) if lines else {}

    def servo(self, target: int) -> dict[str, Any]:
        if not 0 <= target <= 4095:
            raise ValueError("target counts outside 0..4095")
        lines = self._cmd(f"c {target}", timeout=180.0)
        return servo_report(parse_servo(lines))

    def hold(self) -> list[str]:
        return self._cmd("j")

    def release(self) -> list[str]:
        return self._cmd("J")

    def pulse(self) -> list[str]:
        return self._cmd("r")

    def persist(self) -> list[str]:
        return self._cmd("w")

    def prepare(self) -> list[str]:
        return self._cmd("p")

    def erase_stock(self) -> list[str]:
        return self._cmd("e")

    def glitch(self, dip_ccr: int, pw: int = 50, gap: int = 50,
               pulses: int = 3, delay: int = 117,
               post: int = 200) -> dict[str, Any]:
        """Run one dip train; the returned dip/pw/gap/pulses/delay/post are
        the values the firmware actually used after clamping."""
        if not CCR_MIN <= dip_ccr <= CCR_MAX:
            raise ValueError(f"dip_ccr {dip_ccr} outside {CCR_MIN}..{CCR_MAX}")
        lines = self._cmd(
            f"g {dip_ccr} {pw} {gap} {pulses} {delay} {post}", timeout=15.0)
        if not lines:
            raise CardError("g: empty response")
        summary = parse_kv(lines[0])
        missing = [key for key in GLITCH_ECHO_KEYS if key not in summary]
        if missing:
            raise CardError(
                f"g: missing {'/'.join(missing)} in {lines[0]!r}")
        return summary

    def runt(self, a_ns: int, b_ns: int, c_ns: int,
             n: int = 1) -> dict[str, Any]:
        """Run one ns-scale PEX_RST pulse train.

        The firmware shapes a low for a_ns, then repeats n times [high for
        b_ns, low for c_ns], and releases reset.  The returned a/b/c/n are
        the values it used after clamping; ameas/bmeas/cmeas are its
        cycle-counter measurements of the first segment of each kind.
        """
        lines = self._cmd(f"z {a_ns} {b_ns} {c_ns} {n}", timeout=10.0)
        if not lines:
            raise CardError("z: empty response")
        summary = parse_kv(lines[0])
        missing = [key for key in RUNT_ECHO_KEYS if key not in summary]
        if missing:
            raise CardError(
                f"z: missing {'/'.join(missing)} in {lines[0]!r}")
        return summary

    def trace(self) -> tuple[dict[str, Any], list[str]]:
        lines = self._cmd("y", timeout=30.0)
        header = parse_kv(lines[0]) if lines else {}
        return header, lines[1:]

    def i2c_scan(self) -> list[int]:
        """Addresses that ACK on the VRM bus, 0x08..0x77."""
        lines = self._cmd("i s", timeout=10.0)
        prefix = "i2c scan:"
        for line in lines:
            if line.startswith(prefix):
                return [int(tok, 16) for tok in line[len(prefix):].split()]
        raise CardError(f"i s: missing scan header in {lines!r}")

    def i2c_read(self, addr: int, reg: int, n: int = 1) -> list[int]:
        """Read n bytes from a register: register byte, repeated START, read."""
        if not 0x08 <= addr <= 0x77:
            raise ValueError(f"i2c addr {addr:#x} outside 0x08..0x77")
        if not 0 <= reg <= 0xFF:
            raise ValueError(f"i2c reg {reg:#x} outside 0x00..0xff")
        if not 1 <= n <= 32:
            raise ValueError(f"i2c n {n} outside 1..32")
        lines = self._cmd(f"i r {addr:02x} {reg:02x} {n}", timeout=5.0)
        if not lines or not lines[0].startswith("i2c ok"):
            raise CardError(f"i r: bad response {lines!r}")
        return [int(tok, 16) for tok in lines[0].split()[2:]]

    def i2c_baud(self, hz: int) -> int:
        if hz not in (100000, 400000, 1000000):
            raise ValueError("i2c baud must be 100000, 400000 or 1000000")
        lines = self._cmd(f"i f {hz}")
        parts = lines[0].split() if lines else []
        if len(parts) != 3 or parts[:2] != ["i2c", "baud"]:
            raise CardError(f"i f: bad response {lines!r}")
        return int(parts[2])

    def i2c_release(self) -> list[str]:
        return self._cmd("i q")

    def fb_inject(self, pre_us: int, post_us: int = 0) -> list[str]:
        """Hold the 1V8 FB injection for pre_us, then (post_us > 0) release
        PEX_RST and keep injecting for post_us across the sense window."""
        if not 0 <= pre_us <= 30_000_000:
            raise ValueError("pre_us outside 0..30000000")
        if not 0 <= post_us <= 30_000_000:
            raise ValueError("post_us outside 0..30000000")
        # The firmware replies only after pre + post have elapsed.
        timeout = (pre_us + post_us) / 1e6 + 2.0
        return self._cmd(f"k {pre_us} {post_us}", timeout=timeout)

    def pex_inj(self, hold_us: int) -> list[str]:
        """Hold the PEX_DVDD injection (GP5) without touching PEX_RST.
        Current into TP514 lowers the U4 setpoint (475 ohm -> ~1.58 V)."""
        if not 0 <= hold_us <= 30_000_000:
            raise ValueError("hold_us outside 0..30000000")
        return self._cmd(f"n {hold_us}", timeout=hold_us / 1e6 + 2.0)

    def crowbar(self, delay_us: int, width_us: int, hold_us: int = 0) -> list[str]:
        """Release PEX_RST, wait delay_us, crowbar PEX_DVDD for width_us, then
        optionally hold the 1V8 droop for hold_us."""
        if not 0 <= delay_us <= 30_000_000:
            raise ValueError("delay_us outside 0..30000000")
        if not 1 <= width_us <= 100_000:
            raise ValueError("width_us outside 1..100000")
        if not 0 <= hold_us <= 30_000_000:
            raise ValueError("hold_us outside 0..30000000")
        timeout = (delay_us + width_us + hold_us) / 1e6 + 2.0
        return self._cmd(f"x {delay_us} {width_us} {hold_us}", timeout=timeout)

    def rst_inj(self, delay_us: int, hold_us: int) -> list[str]:
        """Release PEX_RST at nominal 1.8 V, then droop 1V8 after delay_us for
        hold_us.  Places the falling edge at a known time after release."""
        if not 0 <= delay_us <= 30_000_000:
            raise ValueError("delay_us outside 0..30000000")
        if not 0 <= hold_us <= 30_000_000:
            raise ValueError("hold_us outside 0..30000000")
        timeout = (delay_us + hold_us) / 1e6 + 2.0
        return self._cmd(f"m {delay_us} {hold_us}", timeout=timeout)

    def bootsel(self) -> None:
        self._cmd("b")


def open_card(port: str, baud: int = 115200, timeout: float = 2.0) -> Card:
    card = Card(SerialLink(port, baud), timeout)
    card.drain()
    return card


def record_v0(card: Card, samples: int = 20, interval: float = 0.25,
              max_spread: int = 3) -> dict[str, Any]:
    """Sample the stock rail with the Pico not driving PEX_RST.

    R972 must still be fitted, so `J` is the only way to get a booting card
    with no stock slot.  The spread check rejects a rail that is still
    moving (GPU still booting, load-line settling).
    """
    status = card.status()
    if status.get("mode") not in ("calib", "normal"):
        raise CardError(f"unexpected mode {status.get('mode')!r}")
    if status.get("rst") != "hz":
        raise CardError("PEX_RST is held low; send J before record-v0")
    if status.get("mode") == "normal" or status.get("flash") != "none":
        raise CardError("stock slot already valid; erase-stock first, then J")
    values = []
    for i in range(samples):
        values.append(card.adc()["avg"])
        if i + 1 < samples and interval:
            time.sleep(interval)
    spread = max(values) - min(values)
    if spread > max_spread:
        raise CardError(f"rail not stable: spread {spread} counts > "
                        f"{max_spread}; wait for idle and retry")
    mean = sum(values) / len(values)
    return {
        "samples": values,
        "spread": spread,
        "mean": mean,
        "target": int(round(mean)),
        "mv": int(round(mean * 3300 / 4095)),
    }


def wait_stable_idle(card: Card, settle: float = 30.0, interval: float = 0.5,
                     need: int = 4, max_spread: int = 2) -> dict[str, Any]:
    """Poll `s` until the rail stops moving (GPU boot settles) or settle ends."""
    deadline = time.monotonic() + settle
    window: list[int] = []
    value = card.adc()
    while True:
        window.append(value["avg"])
        if len(window) >= need:
            recent = window[-need:]
            if max(recent) - min(recent) <= max_spread:
                return {"stable": True, "samples": recent, "adc": value}
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return {"stable": False,
                    "samples": window[-need:] if window else [],
                    "adc": value}
        time.sleep(min(interval, remaining))
        value = card.adc()


def wait_below(card: Card, ceiling: int, timeout: float = 10.0,
               interval: float = 0.25) -> dict[str, Any]:
    """Poll `s` until the rail is below `ceiling` counts or the deadline."""
    deadline = time.monotonic() + timeout
    value = card.adc()
    while value["avg"] >= ceiling:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return {"ok": False, "adc": value, "ceiling": ceiling}
        time.sleep(min(interval, remaining))
        value = card.adc()
    return {"ok": True, "adc": value, "ceiling": ceiling}


def calibrate(card: Card, v0: int, persist: bool = False,
              refine: bool = False, settle: float = 30.0,
              release_first: bool = False,
              boot_settle: float = 2.0,
              prepare_timeout: float = 10.0) -> dict[str, Any]:
    """Servo the rail to V0.

    Default path keeps PEX_RST low: the rail must follow PWMVID while the GPU
    is held in reset.  If the board's VRM stays in boot mode until the GPU
    runs, the servo reports NOT_FOLLOWING; `release_first` then releases reset
    at the 30 % starting duty (one undervolt boot attempt), servos with the
    VID path active, and pulses reset so the card reboots at V0.

    `p` pulls a running card into reset, so a stored stock slot is refused
    before any command that changes the hardware state is sent.  After `p`
    the rail must fall below `v0 - 20` counts before the servo: the 30 % duty
    is the proof that the VID path follows and that the output caps have
    discharged.  Otherwise this raises without persisting.
    """
    status = card.status()
    if status.get("flash") != "none":
        raise CardError(
            f"stock slot is stored (flash={status.get('flash')!r}); "
            "run erase-stock first")
    out: dict[str, Any] = {"v0": v0, "prepare": card.prepare()}
    ceiling = v0 - PREPARE_MIN_DROP
    if release_first:
        out["release"] = card.release()
        time.sleep(boot_settle)
        out["prepare_wait"] = wait_below(card, ceiling, prepare_timeout)
    else:
        out["prepare_wait"] = wait_below(card, ceiling, prepare_timeout)
    if not out["prepare_wait"]["ok"]:
        raise CardError(
            f"rail did not drop below {ceiling} counts after 30% "
            f"(last {out['prepare_wait']['adc']['avg']}); check ① / VID "
            "path, or use --release-first or a longer --prepare-timeout")
    if release_first:
        out["servo"] = card.servo(v0)
        out["pulse"] = card.pulse()
    else:
        out["servo"] = card.servo(v0)
        out["release"] = card.release()
    out["idle_wait"] = wait_stable_idle(card, settle)
    idle = out["idle_wait"]["adc"]
    delta = idle["avg"] - v0
    if refine and out["idle_wait"]["stable"] and abs(delta) > IDLE_TOLERANCE_COUNTS:
        out["refine"] = card.servo(v0)
        out["idle_wait"] = wait_stable_idle(card, settle)
        idle = out["idle_wait"]["adc"]
        delta = idle["avg"] - v0
    out.update({"idle": idle, "delta": delta, "persisted": False})
    if not out["idle_wait"]["stable"]:
        out["reason"] = ("idle rail did not settle; not persisting "
                         "(GPU may still be booting)")
    elif persist:
        if abs(delta) <= IDLE_TOLERANCE_COUNTS:
            out["persist"] = card.persist()
            out["persisted"] = True
        else:
            out["reason"] = (f"idle delta {delta} counts > "
                             f"{IDLE_TOLERANCE_COUNTS}; re-servo in the idle state")
    return out


def _print(value: Any) -> None:
    print(json.dumps(value, ensure_ascii=False, indent=2, default=str))


def _int0(text: str) -> int:
    """argparse type: decimal or 0x-prefixed integer."""
    return int(text, 0)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=2.0)
    ap.add_argument("--allow-driver-bound", action="store_true",
                    help="only for a Pico-only bench (①/② disconnected); "
                         "record-v0/calibrate still require no driver")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status")
    sub.add_parser("adc")
    p = sub.add_parser("set")
    p.add_argument("ccr", type=int)
    p = sub.add_parser("servo")
    p.add_argument("target", type=int)
    sub.add_parser("hold")
    sub.add_parser("release")
    sub.add_parser("pulse")
    sub.add_parser("persist")
    sub.add_parser("prepare")
    sub.add_parser("erase-stock")
    p = sub.add_parser("glitch")
    p.add_argument("--dip", type=int, required=True)
    p.add_argument("--pw", type=int, default=50)
    p.add_argument("--gap", type=int, default=50)
    p.add_argument("--pulses", type=int, default=3)
    p.add_argument("--delay", type=int, default=117)
    p.add_argument("--post", type=int, default=200)
    p = sub.add_parser("runt")
    p.add_argument("--a-ns", type=int, required=True)
    p.add_argument("--b-ns", type=int, required=True)
    p.add_argument("--c-ns", type=int, required=True)
    p.add_argument("--n", type=int, default=1)
    p = sub.add_parser("fb-inject", help="hold the 1V8 FB injection (k)")
    p.add_argument("--pre-us", type=int, required=True,
                   help="injection time before the PEX_RST release (0..30000000 us)")
    p.add_argument("--post-us", type=int, default=0,
                   help="with >0: release PEX_RST and keep injecting this long "
                        "across the sense window, then restore")
    p = sub.add_parser("rst-inj",
                       help="release PEX_RST, then droop 1V8 after a delay (m)")
    p.add_argument("--delay-us", type=int, required=True,
                   help="time from release to the start of the droop (0..30000000)")
    p.add_argument("--hold-us", type=int, required=True,
                   help="droop hold time (0..30000000)")
    p = sub.add_parser("crowbar",
                       help="release PEX_RST, then crowbar PEX_DVDD (x)")
    p.add_argument("--delay-us", type=int, required=True,
                   help="time from release to the crowbar (0..30000000)")
    p.add_argument("--width-us", type=int, required=True,
                   help="crowbar width (1..100000)")
    p.add_argument("--hold-us", type=int, default=0,
                   help="optional 1V8 droop hold after the crowbar")
    p = sub.add_parser("pex-inj",
                       help="hold the PEX_DVDD injection (n); lowers U4 setpoint")
    p.add_argument("--hold-us", type=int, required=True)
    p = sub.add_parser("rst-test",
                       help="verify PEX_RST reaches the card: hold -> config "
                            "all-ones, release+rescan -> card back")
    p.add_argument("--bdf", default=None,
                   help="default: scan for the 10de:220d card that answers")
    p.add_argument("--settle", type=float, default=1.2)
    p = sub.add_parser("trace")
    p.add_argument("--out", help="write header + samples as JSON")
    p = sub.add_parser("i2c-scan", help="scan the VRM bus (read-only)")
    p = sub.add_parser("i2c-read", help="read VRM registers (read-only)")
    p.add_argument("--addr", type=_int0, required=True,
                   help="7-bit address, e.g. 0x25")
    p.add_argument("--reg", type=_int0, required=True,
                   help="register byte, e.g. 0x00")
    p.add_argument("--n", type=int, default=1, help="bytes 1..32")
    p = sub.add_parser("i2c-baud", help="set the Pico's I2C clock")
    p.add_argument("--hz", type=int, default=100000,
                   choices=(100000, 400000, 1000000))
    p = sub.add_parser("i2c-release", help="release the I2C pins")
    sub.add_parser("bootsel")
    p = sub.add_parser("record-v0")
    p.add_argument("--samples", type=int, default=20)
    p.add_argument("--interval", type=float, default=0.25)
    p.add_argument("--max-spread", type=int, default=3)
    p.add_argument("--out")
    p = sub.add_parser("calibrate")
    p.add_argument("--v0", type=int, required=True)
    p.add_argument("--persist", action="store_true")
    p.add_argument("--refine", action="store_true")
    p.add_argument("--release-first", action="store_true",
                   help="servo with PEX_RST released (VRM stays in boot mode "
                        "while held); one undervolt boot attempt")
    p.add_argument("--settle", type=float, default=30.0)
    p.add_argument("--prepare-timeout", type=float, default=10.0,
                   help="seconds to wait for the 30 percent rail to fall "
                        "below v0-20 counts before the servo")

    args = ap.parse_args(argv)
    if args.cmd in STATE_CHANGING:
        driver = bound_driver()
        if driver and not driver_gate(args.cmd, driver, args.allow_driver_bound):
            print(f"error: 10de:220d is bound to {driver}; unload it first "
                  "(modprobe -r nvidia_uvm nvidia) and keep it unloaded; "
                  "--allow-driver-bound is only for a Pico-only bench with "
                  "①/② disconnected", file=sys.stderr)
            return 1
    try:
        card = open_card(args.port, args.baud, args.timeout)
    except Exception as exc:  # serial import/open failure
        print(f"error: cannot open {args.port}: {exc}", file=sys.stderr)
        return 1
    try:
        if args.cmd == "status":
            _print(card.status())
        elif args.cmd == "adc":
            _print(card.adc())
        elif args.cmd == "set":
            _print(card.set_ccr(args.ccr))
        elif args.cmd == "servo":
            _print(card.servo(args.target))
        elif args.cmd == "hold":
            _print(card.hold())
        elif args.cmd == "release":
            _print(card.release())
        elif args.cmd == "pulse":
            _print(card.pulse())
        elif args.cmd == "persist":
            _print(card.persist())
        elif args.cmd == "prepare":
            _print(card.prepare())
        elif args.cmd == "erase-stock":
            _print(card.erase_stock())
        elif args.cmd == "glitch":
            _print(card.glitch(args.dip, args.pw, args.gap, args.pulses,
                               args.delay, args.post))
        elif args.cmd == "runt":
            _print(card.runt(args.a_ns, args.b_ns, args.c_ns, args.n))
        elif args.cmd == "fb-inject":
            _print(card.fb_inject(args.pre_us, args.post_us))
        elif args.cmd == "pex-inj":
            _print(card.pex_inj(args.hold_us))
        elif args.cmd == "crowbar":
            _print(card.crowbar(args.delay_us, args.width_us, args.hold_us))
        elif args.cmd == "rst-inj":
            _print(card.rst_inj(args.delay_us, args.hold_us))
        elif args.cmd == "rst-test":
            bdf = args.bdf
            if bdf is None:
                import glob
                for cfgp in sorted(glob.glob("/sys/bus/pci/devices/*/config")):
                    cand = cfgp.split("/")[-2]
                    try:
                        with open(cfgp, "rb", buffering=0) as fh:
                            h = fh.read(4)
                        with open(f"/sys/bus/pci/devices/{cand}/vendor") as fh:
                            ven = fh.read().strip()
                        with open(f"/sys/bus/pci/devices/{cand}/device") as fh:
                            dev = fh.read().strip()
                    except OSError:
                        continue
                    if h not in (b"", b"\xff\xff\xff\xff") and \
                            ven == "0x10de" and dev == "0x220d":
                        bdf = cand
                        break
            if bdf is None:
                _print({"error": "no answering 10de:220d card", "pass": False})
                return 1
            cfg = f"/sys/bus/pci/devices/{bdf}/config"
            def cfg_head():
                try:
                    with open(cfg, "rb", buffering=0) as fh:
                        return fh.read(4)
                except OSError:
                    return b""
            pre = cfg_head()
            if len(pre) != 4 or pre == b"\xff\xff\xff\xff":
                _print({"precheck": "config space unreadable before the test; "
                                    "PCIe link is already down",
                        "vendor_device": pre[:4].hex() or None,
                        "pass": False})
                return 1
            card.hold()
            time.sleep(0.3)
            dead = cfg_head() == b"\xff\xff\xff\xff"
            card.release()
            head = b""
            for _ in range(4):
                time.sleep(0.8)
                try:
                    with open("/sys/bus/pci/rescan", "w") as fh:
                        fh.write("1")
                except OSError:
                    pass
                time.sleep(1.2)
                head = cfg_head()
                if len(head) == 4 and head != b"\xff\xff\xff\xff":
                    break
            back = len(head) == 4 and head != b"\xff\xff\xff\xff"
            ok = dead and back
            _print({"hold_cfg_all_ones": dead,
                    "card_back": back,
                    "vendor_device": head[:4].hex() if back else None,
                    "pass": ok})
            return 0 if ok else 1
        elif args.cmd == "trace":
            header, rows = card.trace()
            samples = [int(tok, 16) for row in rows for tok in row.split()]
            times = trace_times(header, len(samples))
            if args.out:
                payload = dict(header)
                if times is not None:
                    payload["time_us"] = times
                with open(args.out, "w", encoding="utf-8") as fh:
                    json.dump({"header": payload, "samples": samples}, fh)
                _print({"out": args.out, "samples": len(samples),
                        **{k: v for k, v in header.items() if k != "time_us"}})
            else:
                _print(header)
                for i in range(0, len(samples), 8):
                    print(" ".join(f"{v:03X}" for v in samples[i:i + 8]))
        elif args.cmd == "i2c-scan":
            _print({"addresses": card.i2c_scan()})
        elif args.cmd == "i2c-read":
            _print({"addr": args.addr, "reg": args.reg,
                    "bytes": card.i2c_read(args.addr, args.reg, args.n)})
        elif args.cmd == "i2c-baud":
            _print({"baud": card.i2c_baud(args.hz)})
        elif args.cmd == "i2c-release":
            _print(card.i2c_release())
        elif args.cmd == "bootsel":
            card.bootsel()
            _print({"reboot": "bootsel"})
        elif args.cmd == "record-v0":
            value = record_v0(card, args.samples, args.interval,
                              args.max_spread)
            if args.out:
                with open(args.out, "w", encoding="utf-8") as fh:
                    json.dump(value, fh, indent=2)
            _print(value)
        elif args.cmd == "calibrate":
            _print(calibrate(card, args.v0, args.persist, args.refine,
                             args.settle, args.release_first,
                             prepare_timeout=args.prepare_timeout))
    except CardError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    finally:
        card.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())