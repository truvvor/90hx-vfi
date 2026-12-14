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
