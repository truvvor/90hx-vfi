"""`snapshot --out F` must write F.  On the stand (14.12.2026) it printed "written"
but never opened the file: the baseline had to be taken a third time."""
import json

from fix90 import cli, ga102kf as kf


class FakeBar0:
    writable, label = True, "fake"

    def __init__(self):
        self.s = {}

    def rd32(self, addr):                                  # writes read back (FUSEADDR must echo the row)
        if addr == kf.REG["FUSECTRL"]:                          # a command completes at once
            return kf.STATE["IDLE"] << 16
        return self.s.get(addr, 0)

    def wr32(self, addr, value):
        self.s[addr] = value & 0xFFFFFFFF

    def close(self):
        pass


def test_snapshot_writes_the_file(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(cli, "SysfsBar0", lambda bdf, open_rw=False: FakeBar0())
    out = tmp_path / "card.json"
    assert cli.main(["snapshot", "--bdf", "0000:01:00.0", "--rows", "--out", str(out)]) == 0
    snap = json.loads(out.read_text(encoding="utf-8"))
    assert sorted(map(int, snap["rows"])) == list(range(580))    # rows 580+ (keys) are never dumped
    assert snap["bdf"] == "0000:01:00.0" and "записано" in capsys.readouterr().out


def test_snapshot_without_out_prints_json(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(cli, "SysfsBar0", lambda bdf, open_rw=False: FakeBar0())
    assert cli.main(["snapshot", "--bdf", "0000:01:00.0"]) == 0
    assert json.loads(capsys.readouterr().out)["reads"]["FUSECTRL"] == kf.STATE["IDLE"] << 16
    assert list(tmp_path.iterdir()) == []
