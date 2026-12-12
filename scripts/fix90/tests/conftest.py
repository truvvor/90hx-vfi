import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))      # scripts/

from fix90.sim import SimCard, SimWorld                            # noqa: E402


@pytest.fixture
def sim():
    return SimWorld(seed=1)


@pytest.fixture
def card2():
    return SimCard()
