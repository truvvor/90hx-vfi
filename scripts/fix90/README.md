# fix90

OTP repair tool for a CMP 90HX (GA102) that fails its booter check because `SPARE_FUSES_4`
reads non-stock: glitch bootstrap (one cold power cycle) -> golden window decided from five
register reads -> pretest -> verified OTP burn -> cold boot without glitch -> permanence check.

Run from this directory (`scripts/`): `python -m fix90.cli --help`.
`dry-run` performs the whole flow on the simulator and never touches hardware; every hardware
command is read-only unless `--execute` is given.

Operator manual, soldering and campaign order (RU): `docs/fix90-ru.md`.
Tests: `python -m pytest fix90/tests -q`.
