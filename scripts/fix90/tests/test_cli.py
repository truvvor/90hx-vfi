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
