# 90hx-vfi — CMP 90HX (GA102) unlock research

**Not unlocked.** The goldilocks window was never hit and no fuse bit was burned; the card is still stock. Grading of what is and is not established: `docs/90hx-goldilocks.md` §3.

Why `90hx-vfi`: GA102 ships on far too many cards, with different board layouts and different NVVDD controllers. Everything here was attempted only on a Manli CMP 90HX (`10de:220d`) — the results do not transfer to other GA102 cards without re-testing.

Goal: VFI/glitch window opening on the 90HX → FF fuse burn path; current progress in `docs/90hx-ga102-fuse-rescan.md`.

## Contents

```
LICENSE                    MIT license text; third-party exceptions in "License"
firmware/
  90hx/                   RP2350B PWMVID injection firmware (board.h / pwmvid.c / boards/ / CMakeLists.txt);
                          the same binary carries the rail-trigger commands (a / q / Q) used by scripts/fix90
  90hx/dist/             ready UF2 images (RP2350B vendor board, Pico 2) + SHA256SUMS + README
scripts/
  glitch/pico_vid.py      serial client and calibration flow (record-v0 / calibrate / servo / glitch / runt / fb-inject …)
  glitch/ga102_classify.py read-only goldilocks window decision (DSOV / CRC / PLM / link)
  glitch/campaign.py      grid campaign (dry-run by default; hardware only with --execute)
  glitch/fb_sweep.py      1V8 FB injection sweep (pilot / coarse / postfine / prefine)
  glitch/dl_probe.py      root port DLActive observation (hold / k / m)
  glitch/open_drain_check.py DLActive acceptance during 1V8 droop (needs a multimeter)
  glitch/pex_check.py     PEX_DVDD (GP5) static injection check
  fix90/                  OTP repair tool: glitch bootstrap -> golden window -> pretest -> verified burn
                          -> cold-boot permanence check; CLI `python -m fix90.cli` (plans / classify / dry-run / campaign)
  scan/ga102_row_dump.py  read-only fuse dump of a GA102; other GA10x dies are refused by PTOP topology (768 rows + 72 shadow + full fuse window + gate/PLM/topology)
  scan/ga102_capability.py human-readable defective / disabled / fuse-max report, per unit and whole card
  fuse/ga102_fuse_map.py  parse dev_fuse.h → register/PLM/alias table (offline)
  probe/ff_burn_probe.py  ⚠ the only script that writes fuses: single-row write probe (FUSEWDATA / row 0x14D)
artifacts/
  90hx/                   scan data and experiment logs of one stock 90HX (sweep / runt_sweep / fb_sweep / attempts)
  ga102_ref/              reference card data (3080×2 with different floorsweep, 3090, 3080Ti; plus one shadow-only 3080Ti)
  maps/                   dev_fuse.h parse output
docs/                     analysis docs, field map, FF decode table, glitch points, injector (90hx-pico2-injector), goldilocks
                          experiments (90hx-goldilocks), fix90 operator manual (fix90-ru.md, RU), images (img/)
tools/                    vendor RM register read/write tools (rm_reg / rm_batch2)
vendor/
  hwref/ampere/ga102/    NVIDIA driver header file (dev_fuse.h: registers, field widths, OTP alias table)
```

## Usage

```sh
# read-only dump of any GA102 (including 90HX); output goes to artifacts/ga102_ref/ or artifacts/90hx/
sudo python3 scripts/scan/ga102_row_dump.py -o artifacts/90hx/rows.json
# goldilocks window decision: four hard gates (default) or including burn-ready items (16 aliases / WDATA_WR_SECURE / SBFE)
python3 scripts/glitch/ga102_classify.py --bdf <bdf> --burn-ready --compact
# renting a card: copy only this file over
sudo python3 ga102_row_dump.py <bdf> -o 3080ti_x.json
# container without write access: read-only shadow snapshot (no fuse rows, no sysfs rom writes)
sudo python3 ga102_row_dump.py --readonly -o shadows.json
# capability chart: enabled / disabled / defective per unit plus a written /
# empty / keep-to-reserve table for the FF and IFF row bands; without arguments
# every GA102 on the bus is scanned (non-GA102 dies are skipped); --full adds
# lanes, raw registers and is the only mode that keeps the scan JSON; --json
# prints the report itself as JSON
sudo python3 scripts/scan/ga102_capability.py
sudo python3 scripts/scan/ga102_capability.py --full --keep-dump rows.json
python3 scripts/scan/ga102_capability.py artifacts/90hx/rescan_90hx.json
python3 scripts/scan/ga102_capability.py artifacts/ga102_ref/suanlix_3080_a.json --full
# multi-card: card line + SM line + blank per card, sorted by PCI slot
sudo python3 scripts/scan/ga102_capability.py --sm
sudo python3 scripts/scan/ga102_capability.py --bdf 0000:01:00.0 --bdf 0000:05:00.0 --sm
python3 scripts/scan/ga102_capability.py rows_a.json rows_b.json --sm

# re-parse the header: dev_fuse.h ships with the repo at vendor/hwref/ampere/ga102/dev_fuse.h
python3 scripts/fuse/ga102_fuse_map.py

# Pico 2 calibration/injection (wiring in docs/90hx-pico2-injector.md)
python3 -m pip install --user pyserial
python3 scripts/glitch/pico_vid.py record-v0 --out v0.json
python3 scripts/glitch/pico_vid.py calibrate --v0 <counts> --persist
python3 scripts/glitch/campaign.py --stock-ccr <ccr> --log attempts.jsonl   # dry-run by default
python3 -m unittest discover -s scripts/glitch/tests -v
```

## fix90: repair a 90HX whose SPARE_4 fuse field is poisoned

`scripts/fix90` (operator manual: `docs/fix90-ru.md`, RU) is a separate tool for cards that no
longer boot because earlier burns left `SPARE_FUSES_4` with a non-stock value. It carries over
the practices of the GA100 `cmp-unlocker` work and uses the rail-trigger glitcher of
`firmware/90hx` (commands `a` / `q` / `Q`; REFIN pull-down through an external transistor —
no R972 removal, PWMVID not wired):

```sh
cd scripts
python -m fix90.cli plans                                   # burn plans, rows, prohibitions
python -m fix90.cli dry-run --plan row200                   # whole flow on the simulator, no hardware
sudo python3 -m fix90.cli classify --bdf 0000:01:00.0       # read-only register classification
sudo python3 -m fix90.cli campaign --plan row200 --bdf 0000:01:00.0 --port /dev/ttyACM0 \
     --uuid GPU-... --execute                               # hunt -> golden -> pretest -> burn -> permanence
```

Without `--execute` nothing is programmed and BAR0 stays read-only. The tool is tested on the
simulator only (62 tests); no shot has been fired on real hardware with this build.

## Hazard warning

`scripts/probe/ff_burn_probe.py` is the **only script that writes fuses**, and it requires explicit
`--row/--word` (no payload guessing); a word with `data==0` is refused by default, because such
rows always read back 0 and the write cannot be verified — pass `--allow-zero-data` explicitly
and check the shadow register after a cold boot instead.
`PLM` (including `PLM_FUSEWDATA`=0x8200F4) is RW1C: writing 1 clears the enable bit, writing the
original value back has no effect, and only `PEX_RST`/cold boot restores it; no flow therefore
writes PLM — the live value of `PLM_FUSEWDATA` is read once from `0x8200F4` after each driverless
power-up. All other scripts are read-only.

## Status

**Done**

- The GA102 FF fuse bit map is decoded and cross-confirmed against five reference cards (44 fields); data in `docs/ga102_ff_field_map.json` and `docs/90hx-ff-ga10x-decode.csv`, method and per-field evidence in `docs/90hx-ga102-fuse-rescan.md` §4.
- Read-only scan and goldilocks window decision tools are ready: `scripts/scan/ga102_row_dump.py` (768 rows + 72 shadow), `scripts/scan/ga102_capability.py` (defective / disabled / fuse-max report) and `scripts/glitch/ga102_classify.py` (four hard gates + `--burn-ready`); criteria in `docs/90hx-ga102-fuse-rescan.md` §3.
- The three-stage burn plan is written (82 SM → conditional dual NVDEC → TPC3 probe to 84 SM after adding capacitors), see `docs/90hx-ga102-fuse-rescan.md` §5; items that cannot be enabled are in §7.
- The Pico 2 injector is built: PWMVID / `PEX_RST` / 1V8 FB injection firmware in `firmware/90hx/`; the host tool `scripts/glitch/pico_vid.py` has 25 subcommands; the whole offline suite (154 tests) passes; build outputs and commands in `docs/90hx-pico2-injector.md` §10.
- Glitch experiments are complete and recorded: 5000 shots on NVVDD, 276 shots of PERST# shaping, 150 shots of 1V8 FB injection, PEX_DVDD injection and software surface probing; facts in `docs/90hx-goldilocks.md` §2, logs in `artifacts/90hx/` (`sweep.jsonl`, `runt_sweep.jsonl`, `fb_sweep.jsonl`, `attempts.jsonl`).

**Not done**

- Goldilocks window not hit: `DSOV` is always 1 and CRC always `0x4555`; the GA102 goldilocks parameters are undetermined (`docs/90hx-goldilocks.md` §3).
- No fuse bit is burned and the card is still stock: a single-row write probe to row `0x14D` did not take effect (reads back 0, no change in the fuse row or shadow, `artifacts/90hx/ff_burn_probe_result.json`); burn plan in `docs/90hx-ga102-fuse-rescan.md` §5.
- "PERST# release re-runs INIT sense" is unverified; it is only a strong inference (`docs/90hx-goldilocks.md` §3 H1).
- The open-drain modification of ② is not done; GP22 is directly connected to `PEX_RST*` throughout (`docs/90hx-goldilocks.md` §1).
- The actual PEX_DVDD voltage and whether R93 is fitted are undetermined; TP514 reads 0.955 V / 0.991 V (`docs/90hx-goldilocks.md` §3 S4).
- The NVDEC and TPC3 bits are not disambiguated: both `NVDEC_DISABLE` (1@82) and `TPC_GPC3_DISABLE` (1@144) are only inferred (`docs/90hx-ga102-fuse-rescan.md` §4.2).

## License

The code and documentation authored in this repository are released under the MIT License; see [LICENSE](LICENSE).

Exceptions, not covered by the MIT License:

- `vendor/hwref/ampere/ga102/dev_fuse.h` is a copyrighted header file from NVIDIA.
- The MSI boardview files under `docs/` (`.cad` / `.pdf`) and their screenshots are material from Micro-Star International.

Acknowledgement: the PWMVID injection firmware approach is inspired by https://github.com/dalzyu/pico-ga100vfi (MIT licensed). The implementation in this repository is independent; only some lines are similar at the SDK call level.