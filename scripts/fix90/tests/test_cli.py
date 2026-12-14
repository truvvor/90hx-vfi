"""Command line: the campaign --rails option (single-channel boards)."""
import argparse

import pytest

from fix90.campaign import Campaign, Planner
from fix90.cli import build_parser, parse_rails
from fix90.sim import SimWorld


def quiet(*a, **k):
    pass


def test_parse_rails_accepts_masks_in_order_without_duplicates():
    assert parse_rails("1") == (1,)
    assert parse_rails("2, 1") == (2, 1)
    assert parse_rails("1,1") == (1,)
    assert parse_rails("3") == (3,)


@pytest.mark.parametrize("bad", ["", "0", "4", "x", "1,7", ","])
def test_parse_rails_rejects_anything_else(bad):
    with pytest.raises(argparse.ArgumentTypeError):
        parse_rails(bad)


def test_campaign_argument_is_optional_and_typed():
    ap = build_parser()
    assert ap.parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9"]).rails is None
    args = ap.parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9", "--rails", "1"])
    assert args.rails == (1,)


def test_single_rail_campaign_sweeps_that_rail_only():
    camp = Campaign(SimWorld(seed=1), "row200", execute=True, budget=40, log=quiet,
                    planner=Planner(rails=(1,)))
    rep = camp.run()
    assert rep.outcome == "fixed" and rep.sim is True
    assert {key[0] for key in camp.planner.seen} == {1}


def test_campaign_pd_argument():
    ap = build_parser()
    args = ap.parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9",
                          "--rails", "1", "--pd", "direct"])
    assert args.pd == "direct" and args.rails == (1,)
    assert ap.parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9"]).pd is None
    with pytest.raises(SystemExit):
        ap.parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9", "--pd", "both"])


def test_campaign_stops_on_other_firmware_wiring():
    rep = Campaign(SimWorld(seed=1), "row200", execute=False, budget=40, log=quiet, pd="direct").run()
    assert rep.outcome == "wrong-firmware" and "pd='gate'" in rep.baseline
    # a firmware that does not report the field is refused as well
    rep = Campaign(SimWorld(seed=1, pd=None), execute=False, log=quiet, pd="gate").run()
    assert rep.outcome == "wrong-firmware"


def test_campaign_runs_when_wiring_matches():
    w = SimWorld(seed=1, pd="direct")
    camp = Campaign(w, "row200", execute=True, budget=40, log=quiet,
                    planner=Planner(rails=(1,)), pd="direct")
    assert camp.run().outcome == "fixed"
    assert w.pico.status()["pd"] == "direct"


def test_iff_command_survives_erased_rows(tmp_path, capsys):
    """The card on the stand (14.12.2026) has skipped rows in its IFF window."""
    import json
    from fix90 import cli, iff, ga102kf as kf
    words = [0xFFFFFFFF] + iff.encode_write_dw(0x824310, 1) + [0xFFFFFFFF, 0xFFFFFFFF]
    snap = tmp_path / "s.json"
    snap.write_text(json.dumps({"rows": {str(kf.IFF_START + i): w for i, w in enumerate(words)}}), encoding="utf-8")
    assert cli.main(["iff", "--snapshot", str(snap)]) == 0
    out = capsys.readouterr().out
    assert "WRITE_DW  0x00824310 <- 0x00000001" in out
    assert "INVALID" in out and "опкод" not in out

def test_campaign_cycle_argument():
    ap = build_parser()
    args = ap.parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9"])
    assert (args.cycle, args.dwell, args.stop_file, args.hunt_only) == ("operator", 90, None, False)
    args = ap.parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9", "--cycle", "s3",
                          "--dwell", "60", "--stop-file", "/run/fix90/STOP"])
    assert (args.cycle, args.dwell, args.stop_file) == ("s3", 60, "/run/fix90/STOP")
    with pytest.raises(SystemExit):
        ap.parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9", "--cycle", "reboot"])


def test_campaign_s3_cycle_runs_unattended_and_releases_the_pico(monkeypatch):
    """--cycle s3 builds the S3World, never waits for the operator and clears the Pico
    (trigger and flash slot) whatever the campaign ended with."""
    from fix90 import cli
    real_release = cli.S3World.release
    seen = {}

    class FakeS3(SimWorld):
        from fix90.campaign import RealWorld
        _pico = RealWorld._pico                               # what release() needs from the real world
        log = staticmethod(quiet)

        def __init__(self, *a, **k):
            super().__init__(seed=1, pd="direct")
            self.pico.auto, self.pico.left = True, 1            # a slot left by an earlier session
            seen.update(args=a, kwargs=k, released=0)

        def release(self):
            seen["released"] += 1
            real_release(self)                                 # the real cleanup on the simulator Pico
            seen["slot"] = self.pico.status()["auto"]

    monkeypatch.setattr(cli, "S3World", FakeS3)
    rc = cli.main(["campaign", "--bdf", "0000:03:00.0", "--port", "/dev/ttyACM0", "--rails", "1", "--pd", "direct",
                   "--cycle", "s3", "--dwell", "60", "--budget", "3"])
    assert rc == 1                                             # three shots fix nothing
    assert seen["args"][0] == "0000:03:00.0" and seen["kwargs"]["dwell_s"] == 60
    assert seen["released"] == 1 and seen["slot"] == 0
    with pytest.raises(RuntimeError, match="prompt"):
        seen["kwargs"]["prompt"]("ВЫКЛЮЧИТЕ питание карты")     # a prompt would hang a detached campaign

def test_campaign_hunt_only_argument():
    args = build_parser().parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9", "--hunt-only"])
    assert args.hunt_only is True

def test_campaign_tuning_arguments_and_until():
    import time
    from fix90 import cli
    args = build_parser().parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9", "--cycle", "s3",
                                      "--until", "07:15", "--pause", "30", "--width", "20", "--count", "1",
                                      "--thr", "500"])
    assert (args.until, args.pause, args.width, args.count, args.thr) == ("07:15", 30, 20, 1, 500)
    plain = build_parser().parse_args(["campaign", "--bdf", "0000:01:00.0", "--port", "COM9"])
    assert (plain.until, plain.pause, plain.width, plain.count, plain.thr) == (None, 20, None, None, None)
    now = time.mktime((2026, 12, 14, 23, 50, 0, 0, 0, -1))                 # a run started before midnight
    assert cli.until_epoch("07:15", now) == time.mktime((2026, 12, 15, 7, 15, 0, 0, 0, -1))
    now = time.mktime((2026, 12, 15, 0, 10, 0, 0, 0, -1))
    assert cli.until_epoch("07:15", now) == time.mktime((2026, 12, 15, 7, 15, 0, 0, 0, -1))
    with pytest.raises(ValueError):
        cli.until_epoch("7 och 15", now)


def test_campaign_tuning_reaches_the_planner(monkeypatch):
    from fix90 import cli
    seen = {}

    class FakeS3(SimWorld):
        from fix90.campaign import RealWorld
        _pico = RealWorld._pico
        log = staticmethod(quiet)

        def __init__(self, *a, **k):
            super().__init__(seed=1, pd="direct")
            seen.update(kwargs=k)
            self.pico.auto, self.pico.left = True, 1

        def release(self):
            cli.S3World.__mro__  # the real class is patched away; nothing to call

    monkeypatch.setattr(cli, "S3World", FakeS3)
    original = cli.Campaign

    def spy(world, **kw):
        seen["planner"] = kw.get("planner")
        seen["world"] = world
        return original(world, **kw)

    monkeypatch.setattr(cli, "Campaign", spy)
    cli.main(["campaign", "--bdf", "0000:03:00.0", "--port", "/dev/ttyACM0", "--pd", "direct",
              "--cycle", "s3", "--rails", "1", "--width", "20", "--count", "1", "--thr", "500", "--budget", "1"])
    pl = seen["planner"]
    assert (pl.rails, pl.thr_mv) == ((1,), 500) and pl.levels[1] == [(20, 1)]
    assert seen["kwargs"]["pause_s"] == 20 and seen["kwargs"]["until"] is None
