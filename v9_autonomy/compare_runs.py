"""Compare complete, isolated supervisor runs against a previous set."""
import argparse
import csv
from pathlib import Path
import sys

from audit_route import measure
from verify_matches import HERE, WORLDS, EXTRA_WORLDS


def collect(roots, check_bundle=False):
    results = {}
    for root in roots:
        for folder in root.glob("v9_match_*"):
            name = folder.name[9:]
            if name in results:
                raise ValueError(f"Duplicate run for {name}")
            if not (folder/"match.log").read_text().splitlines()[-1].startswith("FINISH "):
                raise ValueError(f"Unfinished run for {name}")
            if check_bundle:
                code = (folder/"game/controllers/robot0Controller/robot0Controller.py").read_text()
                logging = "\nsys.stdout=sys.stderr=open('../../../robot.log','w',buffering=1)"
                if code.replace(logging, "") != (HERE/"robot0Controller.py").read_text():
                    raise ValueError(f"Different controller on {name}")
            result = measure(folder, folder/"game/worlds"/(name+".wbt"))
            del result["extra"]
            results[name] = result
    return results


def regressions(before, after):
    for key in ("tiles", "checks", "curves", "score", "home", "rings", "faces"):
        if after[key] < before[key]:
            yield key
    for key in ("errors", "relocations"):
        if after[key] > before[key]:
            yield key
    for key in ("sent", "exited"):
        if not after[key]:
            yield key


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", nargs="+", required=True, type=Path)
    parser.add_argument("--current", nargs="+", required=True, type=Path)
    args = parser.parse_args()
    base = collect(args.baseline)
    current = collect(args.current, True)
    failed = False
    writer = csv.writer(sys.stdout, lineterminator="\n")
    fields = [key for key in next(iter(current.values())) if key != "missed"]
    writer.writerow(["world","run",*fields,"lost_tiles","new_tiles","regressions"])
    for name in WORLDS + EXTRA_WORLDS:
        changes = list(regressions(base[name], current[name]))
        failed |= bool(changes)
        old = set(base[name]["missed"])
        new = set(current[name]["missed"])
        writer.writerow([name,"before",*(base[name][k] for k in fields),"","",""])
        writer.writerow([name,"after",*(current[name][k] for k in fields),
                         sorted(new-old),sorted(old-new)," ".join(changes)])
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
