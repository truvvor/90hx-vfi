"""fix90 command line.

    python -m fix90.cli plans
    python -m fix90.cli decode-rows --snapshot F
    python -m fix90.cli iff --snapshot F          # IFF window of a card (or --factory)
    python -m fix90.cli classify [--bdf 0000:01:00.0 | --snapshot F] [--rows]  # reads only
    python -m fix90.cli snapshot --bdf 0000:01:00.0 --rows --out card2.json      # reads only
    python -m fix90.cli dry-run [--plan row200|iff516] [--seed N] [--iff-reaches-fpf 0|1]
    python -m fix90.cli pretest --plan P --bdf BDF [--uuid U]
    python -m fix90.cli burn --plan P --bdf BDF --uuid U --execute
    python -m fix90.cli campaign --plan P --bdf BDF --port COMx --uuid U --execute [--rails 1] [--pd direct]\
           [--cycle s3 [--dwell 90] [--stop-file F]]     # who removes the card's power
    python -m fix90.cli pico --port COMx status | store | arm <8 args> | disarm | result | shot | trace
    python -m fix90.cli pico --port COMx auto [N] | autooff     # auto-arm for the next N Pico boots

Without --execute nothing irreversible is ever attempted; "dry-run" uses the
simulator and performs the whole flow on the model, never on hardware.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fix90 import __version__                                  # noqa: E402
from fix90 import classify as cl                               # noqa: E402
from fix90 import ga102kf as kf                                # noqa: E402
from fix90 import iff as iffmod                                # noqa: E402
from fix90.bar0 import Bar0Error, ReplayBar0, SysfsBar0        # noqa: E402
from fix90.burn import Burner, Journal                         # noqa: E402
from fix90.campaign import Campaign, Planner, RealWorld, S3World       # noqa: E402
from fix90.fuseregs import FuseRegs                            # noqa: E402
from fix90.pico import Pico, PicoError, RailParams             # noqa: E402
from fix90.sim import SimWorld                                 # noqa: E402

ALL_ROWS = tuple(range(0, kf.NUM_ROWS))
PUBLIC_ROWS = tuple(r for r in ALL_ROWS if r < 580)    # 580+ hold key rows: never dumped


def _load(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def _dump(obj, path):
    text = json.dumps(obj, ensure_ascii=False, indent=1, sort_keys=True)
    if path:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write(text + "\n")
    return text


def _reads_of(snapshot):
    reads = dict(snapshot.get("reads", {}))
    for k, v in snapshot.get("rows", {}).items():
        reads["row%d" % int(k)] = v
    return reads


def cmd_plans(args):
    for name, p in kf.PLANS.items():
        print("== %s (%s)" % (name, p.get("risk")))
        print("   строки:", ", ".join("%d <- 0x%08X" % (r, v) for r, v in kf.plan_targets(name)))
        print("   что даёт:", p.get("effect"))
        print("   нужно:", "; ".join(p.get("needs", [])))
        print("   риск:", p.get("why"))
    print("запрещено прожигать:", ", ".join(str(r) for r in sorted(kf.FORBIDDEN_ROWS)),
          "и строки >= 580 (ключи)")
    return 0


def cmd_decode_rows(args):
    rows = _load(args.snapshot).get("rows", {})
    view = {int(k): v for k, v in rows.items()}
    fields = kf.fpf_decode([view.get(r, 0) for r in range(187, 203)])
    for name, value in fields.items():
        print("%-22s 0x%X" % (name, value))
    s4 = fields.get("SPARE_FUSES_4", 0)
    print("SPARE_4 = 0x%X -> booter %s" % (s4, "ОТКРЫТ" if kf.booter_gate_ok(s4) else "закрыт"))
    return 0


def cmd_iff(args):
    if args.factory:
        words = list(kf.IFF_FACTORY)
        first = kf.IFF_START
    else:
        rows = _load(args.snapshot).get("rows", {})
        first, last = kf.IFF_START, kf.IFF_LAST
        words = [int(rows.get(str(r), rows.get(r, 0))) for r in range(first, last + 1)]
    prog = iffmod.decode(words, first)
    print("IFF окно %d..%d: %d команд, ошибок %d" % (first, first + len(words) - 1, len(prog.records), len(prog.errors)))
    for e in prog.errors:
        print("  ошибка:", e)
    for rec in prog.records:
        if rec.op == "WRITE_DW":                         # Record.op is a name, not the opcode
            print("  строка %3d  WRITE_DW  0x%08X <- 0x%08X" % (rec.row, rec.addr, rec.args[0]))
        elif rec.op == "MODIFY_DW":
            print("  строка %3d  MODIFY_DW 0x%08X &= 0x%08X |= 0x%08X" % (rec.row, rec.addr, rec.args[0], rec.args[1]))
        else:
            print("  строка %3d  %s: стёртая строка, пропущена" % (rec.row, rec.op))
    return 0


def cmd_classify(args):
    if args.snapshot:
        reads = _reads_of(_load(args.snapshot))
    else:
        if not args.bdf:
            print("нужен --bdf или --snapshot", file=sys.stderr)
            return 2
        # --rows issues fuse READ commands (FUSEADDR / FUSECTRL): those two
        # registers need a writable BAR0; nothing is programmed or armed.
        fuse = FuseRegs(SysfsBar0(args.bdf, open_rw=bool(args.rows)))
        reads = cl.snapshot(fuse, rows=range(187, 203) if args.rows else (), iff_window=args.rows)
    v = cl.classify(reads)
    print(v.summary())
    for n in v.notes:
        print("  ", n)
    for name, value in sorted(reads.items()):
        if name.startswith("row"):
            print("   %s = 0x%08X" % (name, value))
    return 0 if v.state not in ("lost", "poison") else 1


def cmd_snapshot(args):
    fuse = FuseRegs(SysfsBar0(args.bdf, open_rw=bool(args.rows)))   # READ commands only, see classify
    rows = PUBLIC_ROWS if args.rows else ()
    reads = cl.snapshot(fuse, rows=rows, iff_window=args.rows)
    regs = {k: v for k, v in reads.items() if not k.startswith("row")}
    snap = {"bdf": args.bdf, "t": __import__("time").strftime("%Y-%m-%dT%H:%M:%S"), "reads": regs,
            "rows": {str(k[3:]): v for k, v in reads.items() if k.startswith("row")}}
    if args.out:
        _dump(snap, args.out)                     # the first stand run (14.12.2026) printed "written" without writing
        print("записано %s (%d строк)" % (args.out, len(snap["rows"])))
    else:
        print(_dump(snap, None))
    return 0


def cmd_dry_run(args):
    reach = args.iff_reaches_fpf != 0
    world = SimWorld(seed=args.seed, iff_reaches_fpf=reach)
    camp = Campaign(world, plan=args.plan, journal=Journal(args.journal), execute=True, budget=args.budget)
    rep = camp.run()
    text = _dump(rep.as_dict(), args.json)
    print("\nИТОГ (симулятор, железо не тронуто): %s" % rep.outcome)
    if rep.permanence:
        print("  постоянство после холодного старта без глича:", rep.permanence)
    if args.json:
        print("  отчёт:", args.json)
    if args.journal:
        print("  журнал:", args.journal)
    return 0 if rep.outcome in ("fixed", "already-fixed") else 1


def cmd_pretest(args):
    burner = Burner(SysfsBar0(args.bdf, open_rw=True), args.plan, Journal(args.journal),
                    uuid=args.uuid, bdf=args.bdf, execute=False)
    out = burner.pretest()
    print(json.dumps(out, ensure_ascii=False, indent=1))
    return 0 if out.get("ok") else 1


def cmd_burn(args):
    burner = Burner(SysfsBar0(args.bdf, open_rw=True), args.plan, Journal(args.journal),
                    uuid=args.uuid, bdf=args.bdf, execute=args.execute,
                    pretest_ok=args.pretest_ok,
                    confirm=(lambda: input("НЕОБРАТИМО: прожечь %s? введите ДА: " % args.plan).strip() == "ДА")
                    if args.execute else None)
    rep = burner.run()
    print(json.dumps(rep.as_dict(), ensure_ascii=False, indent=1))
    print("статус:", rep.status)
    return 0 if rep.status in ("programmed+verified", "validated") else 1


def parse_rails(text):
    """--rails: actuator masks to sweep.  1 = NVVDD, 2 = MSVDD, 3 = both at once.
    An NVVDD-only board takes '1'; the default sweeps MSVDD first, then NVVDD."""
    out = []
    for part in str(text).replace(" ", "").split(","):
        if not part:
            continue
        if part not in ("1", "2", "3"):
            raise argparse.ArgumentTypeError(
                "rails: expected a subset of 1 (NVVDD), 2 (MSVDD), 3 (both), got %r" % text)
        if int(part) not in out:
            out.append(int(part))
    if not out:
        raise argparse.ArgumentTypeError("rails: empty list")
    return tuple(out)


def _no_operator(text):
    """The s3 cycle never needs the operator; a prompt there is a bug that must
    not hang a detached campaign on stdin."""
    raise RuntimeError("prompt in --cycle s3: " + text)


def until_epoch(text, now=None):
    """"--until HH:MM" on the stand's own clock.  A time that has passed today means
    tomorrow: a campaign started at 23:50 with --until 07:15 must run past midnight."""
    h, m = text.split(":")
    lt = time.localtime(time.time() if now is None else now)
    until = time.mktime((lt.tm_year, lt.tm_mon, lt.tm_mday, int(h), int(m), 0, 0, 0, -1))
    return until + 86400 if until <= (time.time() if now is None else now) else until


def _campaign_world(args):
    if args.cycle == "s3":
        return S3World(args.bdf, args.port, args.uuid, open_rw=args.execute,
                       restore_decode=not args.no_restore_decode, dwell_s=args.dwell,
                       pause_s=args.pause, until=(until_epoch(args.until) if args.until else None),
                       stop_file=args.stop_file, prompt=_no_operator)
    return RealWorld(args.bdf, args.port, args.uuid, open_rw=args.execute,
                     restore_decode=not args.no_restore_decode)


def cmd_campaign(args):
    world = _campaign_world(args)
    tune = args.rails or args.width or args.count or args.thr
    camp = Campaign(world, plan=args.plan, journal=Journal(args.journal), execute=args.execute,
                    budget=args.budget,
                    planner=(Planner(rails=args.rails or (2, 1), width=args.width or 100,
                                     count=args.count or 3, thr_mv=args.thr or 300) if tune else None),
                    pd=args.pd, hunt_only=args.hunt_only,
                    confirm=(lambda: input("НЕОБРАТИМО: прожечь %s? введите ДА: " % args.plan).strip() == "ДА")
                    if args.execute else None)
    try:
        rep = camp.run()
    finally:
        if args.cycle == "s3":
            world.release()                  # nothing armed, nothing in the flash slot
    print(_dump(rep.as_dict(), args.json))
    return 0 if rep.outcome in ("fixed", "already-fixed") else 1


def cmd_pico(args):
    p = Pico(args.port)
    try:
        if args.action == "status":
            print(json.dumps(p.status(), ensure_ascii=False, indent=1))
        elif args.action == "arm":
            print(p.arm(RailParams.parse("a " + " ".join(args.args))))
        elif args.action == "darm":
            print(p.deferred_arm(RailParams.parse("a " + " ".join(args.args))))
        elif args.action == "disarm":
            print(p.disarm())
        elif args.action == "store":
            print(p.store_stock())            # 'w': leave the calibration mode, unlock arm/auto
        elif args.action == "result":
            print(p.rail_result())
        elif args.action == "shot":
            print(p.shot_result())
        elif args.action == "auto":
            rail = RailParams.parse("a " + " ".join(args.args[1:])) if len(args.args) > 1 else None
            print(p.auto_arm(int(args.args[0]) if args.args else None, rail))
        elif args.action == "autooff":
            print(p.auto_arm_off())
        else:
            t = p.trace()
            print(t.header, t.summary())
    finally:
        p.close()
    return 0


def build_parser():
    ap = argparse.ArgumentParser(prog="fix90", description="CMP 90HX (GA102): карта фьюзов, планы, dry run, прожиг")
    ap.add_argument("--version", action="version", version="fix90 " + __version__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("plans").set_defaults(fn=cmd_plans)
    p = sub.add_parser("decode-rows"); p.add_argument("--snapshot", required=True); p.set_defaults(fn=cmd_decode_rows)
    p = sub.add_parser("iff"); p.add_argument("--snapshot"); p.add_argument("--factory", action="store_true")
    p.set_defaults(fn=cmd_iff)
    p = sub.add_parser("classify"); p.add_argument("--bdf"); p.add_argument("--snapshot")
    p.add_argument("--rows", action="store_true"); p.set_defaults(fn=cmd_classify)
    p = sub.add_parser("snapshot"); p.add_argument("--bdf", required=True)
    p.add_argument("--rows", action="store_true"); p.add_argument("--out"); p.set_defaults(fn=cmd_snapshot)
    p = sub.add_parser("dry-run"); p.add_argument("--plan", default="row200", choices=sorted(kf.PLANS))
    p.add_argument("--seed", type=int, default=1); p.add_argument("--budget", type=int, default=40)
    p.add_argument("--iff-reaches-fpf", type=int, default=1); p.add_argument("--journal"); p.add_argument("--json")
    p.set_defaults(fn=cmd_dry_run)
    p = sub.add_parser("pretest"); p.add_argument("--plan", required=True, choices=sorted(kf.PLANS))
    p.add_argument("--bdf", required=True); p.add_argument("--uuid"); p.add_argument("--journal")
    p.set_defaults(fn=cmd_pretest)
    p = sub.add_parser("burn"); p.add_argument("--plan", required=True, choices=sorted(kf.PLANS))
    p.add_argument("--bdf", required=True); p.add_argument("--uuid"); p.add_argument("--journal")
    p.add_argument("--execute", action="store_true"); p.add_argument("--pretest-ok", action="store_true")
    p.set_defaults(fn=cmd_burn)
    p = sub.add_parser("campaign"); p.add_argument("--plan", default="row200", choices=sorted(kf.PLANS))
    p.add_argument("--bdf", required=True); p.add_argument("--port", required=True); p.add_argument("--uuid")
    p.add_argument("--execute", action="store_true"); p.add_argument("--budget", type=int, default=40)
    p.add_argument("--journal"); p.add_argument("--json")
    p.add_argument("--rails", type=parse_rails,
                   help="актуаторы для перебора: 1 = NVVDD, 2 = MSVDD, 3 = обе сразу; по умолчанию 2,1 "
                        "(сначала MSVDD, потом NVVDD); для платы с одним каналом укажите 1")
    p.add_argument("--pd", choices=("gate", "direct"),
                   help="как собрана плата: gate = через транзистор, direct = ножка Pico -> R_pd -> REFIN; "
                        "кампания останавливается, если прошивка Pico сообщает другое")
    p.add_argument("--no-restore-decode", action="store_true",
                   help="do not call the upstream restore_config when BAR0 is dead after a power cycle")
    p.add_argument("--cycle", choices=("operator", "s3"), default="operator",
                   help="кто снимает питание карты: operator = человек по подсказкам (по умолчанию); "
                        "s3 = стенд уходит в suspend-to-RAM и просыпается по будильнику RTC: карта "
                        "обесточена, хост и Pico сохраняют питание, вопросов никому не задаётся")
    p.add_argument("--dwell", type=int, default=90,
                   help="для --cycle s3: сколько секунд карта остаётся без питания (10..3600, по умолчанию 90)")
    p.add_argument("--hunt-only", action="store_true",
                   help="только искать окно: открытый booter не считается «уже починено», на golden "
                        "кампания останавливается; прожига не будет даже с --execute")
    p.add_argument("--pause", type=int, default=20,
                   help="для --cycle s3: сколько секунд стенд бодрствует перед каждым следующим циклом "
                        "(окно, в котором его можно остановить), по умолчанию 20")
    p.add_argument("--until",
                   help="для --cycle s3: остановиться перед следующим выстрелом в ЧЧ:ММ по часам стенда "
                        "(время, уже прошедшее сегодня, значит завтра)")
    p.add_argument("--width", type=int, help="стартовая длительность импульса, мкс (по умолчанию 100)")
    p.add_argument("--count", type=int, help="импульсов в пачке (по умолчанию 3)")
    p.add_argument("--thr", type=int, help="порог триггера по шине, мВ (по умолчанию 300)")
    p.add_argument("--stop-file",
                   help="для --cycle s3: кампания останавливается перед следующим выстрелом, если файл существует")
    p.set_defaults(fn=cmd_campaign)
    p = sub.add_parser("pico"); p.add_argument("--port", required=True)
    p.add_argument("action", choices=["status", "arm", "darm", "disarm", "result", "shot", "trace", "store", "auto", "autooff"])
    p.add_argument("args", nargs="*")
    p.set_defaults(fn=cmd_pico)
    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        return args.fn(args)
    except PicoError as e:
        print("Pico:", e, file=sys.stderr)
        return 3
    except (Bar0Error, OSError) as e:
        print("BAR0:", e, file=sys.stderr)
        return 4


if __name__ == "__main__":
    sys.exit(main())
