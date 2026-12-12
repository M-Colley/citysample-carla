"""Check that recycled MassTraffic vehicles missing from their lane's links are relocated.

Each drop runs `carla.MassBridge.TestDropFromLaneLinks <m>` on the server: it
recycles one MassTraffic vehicle at least `m` metres from the observer and
removes it from its lane's next-vehicle links. `CarlaMassRecycle` should then
relocate the vehicle within about 2 s and log it. The script reads the log that
`Run-CarlaCity.ps1` writes (`logs/run-carlacity.log`) and needs the server
started with `carla.MassBridge.Enable 1`:

    python tools/carla_mass_relink.py --drops 6
"""

from __future__ import annotations

import argparse
import datetime
import pathlib
import re
import sys
import time

import carla_console

LOG = pathlib.Path(__file__).resolve().parent.parent / "logs" / "run-carlacity.log"
STAMP = r"\[([\d.\-:]+)\]\[\s*\d+\]"
DROP = re.compile(
    STAMP
    + r"LogCarlaCitySample: TestDropFromLaneLinks: recycled vehicle (\d+) on lane (\S+), (\d+) m"
)
REFUSED = re.compile(
    STAMP + r"LogCarlaCitySample: Warning: TestDropFromLaneLinks: (.*)"
)
RELINK = re.compile(
    STAMP
    + r"LogCarlaCitySample: Recycled MassTraffic vehicle (\d+) was missing from the "
    r"next-vehicle links of lane (\S+); relocated it to lane (\S+)"
)


def when(stamp: str) -> datetime.datetime:
    return datetime.datetime.strptime(stamp, "%Y.%m.%d-%H.%M.%S:%f")


def evaluate(text: str) -> tuple[list[str], bool]:
    """Report lines and the verdict for the log written during the drops."""
    relinks = [(when(m[1]), m[2], m[3], m[4]) for m in RELINK.finditer(text)]
    lines, dropped, relocated = [], 0, 0
    for m in DROP.finditer(text):
        dropped += 1
        t, entity, lane, metres = when(m[1]), m[2], m[3], m[4]
        hit = next(
            (r for r in relinks if r[1] == entity and r[2] == lane and r[0] >= t), None
        )
        if hit is None:
            lines.append(
                f"  vehicle {entity} on lane {lane} ({metres} m): NOT relocated"
            )
            continue
        relocated += 1
        lines.append(
            f"  vehicle {entity} on lane {lane} ({metres} m): relocated to lane {hit[3]} "
            f"after {(hit[0] - t).total_seconds():.1f} s"
        )
    lines += [f"  refused: {m[2]}" for m in REFUSED.finditer(text)]
    lines.append(
        f"dropped {dropped}, relocated {relocated}; LogMassTraffic errors "
        f"{text.count('LogMassTraffic: Error')}, malformed-link warnings "
        f"{text.count('links are malformed')} in the window"
    )
    ok = dropped > 0 and relocated == dropped
    lines.append("PASS" if ok else "FAIL")
    return lines, ok


def selftest() -> None:
    drop = "LogCarlaCitySample: TestDropFromLaneLinks: recycled vehicle {} on lane {}, {} m from the observer"
    relink = (
        "LogCarlaCitySample: Recycled MassTraffic vehicle {} was missing from the next-vehicle links "
        "of lane {}; relocated it to lane {}"
    )
    entries = (
        "[2026.12.12-04.16.10:120][ 1]" + drop.format(5384, "[0/898]", 1061),
        "[2026.12.12-04.16.11:920][ 2]" + relink.format(5384, "[0/898]", "[0/509]"),
        "[2026.12.12-04.16.20:000][ 3]" + drop.format(5805, "[0/900]", 1070),
        "[2026.12.12-04.16.21:000][ 4]LogMassTraffic: Error: lane [0/900]",
    )
    log = "\n".join(entries)
    lines, ok = evaluate(log)
    assert not ok and lines[0].endswith("relocated to lane [0/509] after 1.8 s"), lines
    assert (
        lines[1].endswith("NOT relocated") and "LogMassTraffic errors 1" in lines[2]
    ), lines
    lines, ok = evaluate(log.rsplit("\n", 2)[0])
    assert ok and lines[-1] == "PASS", lines
    assert not evaluate("")[1]
    print("carla_mass_relink selftest: OK")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--drops", type=int, default=6, help="vehicles to drop (default 6)"
    )
    parser.add_argument(
        "--distance",
        type=float,
        default=300.0,
        help="metres from the observer for the first drop",
    )
    parser.add_argument(
        "--step", type=float, default=50.0, help="metres added for each further drop"
    )
    parser.add_argument(
        "--interval", type=float, default=10.0, help="seconds between drops"
    )
    parser.add_argument(
        "--log",
        type=pathlib.Path,
        default=LOG,
        help="server log that Run-CarlaCity.ps1 writes",
    )
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--selftest", action="store_true")
    args = parser.parse_args()
    if args.selftest:
        selftest()
        return 0

    start = args.log.stat().st_size
    for k in range(args.drops):
        cmd = f"carla.MassBridge.TestDropFromLaneLinks {args.distance + args.step * k:.0f}"
        ok = carla_console.send(cmd, args.host, args.port)
        print(
            f"drop {k + 1}: console command {'accepted' if ok else 'FAILED'}",
            flush=True,
        )
        time.sleep(args.interval)
    time.sleep(5)
    with args.log.open("rb") as f:
        f.seek(start)
        text = f.read().decode("utf-8", "replace")
    lines, ok = evaluate(text)
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
