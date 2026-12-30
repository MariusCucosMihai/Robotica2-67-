"""Compare complete, isolated supervisor runs against a previous set."""
import argparse
import ast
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


def baseline_csv(path):
    """Use the last recorded run per world, including documented retests."""
    results = {}
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            name = row.pop("world")
            if row.pop("run")=="before":
                continue
            for key in ("lost_tiles","new_tiles","regressions"):
                row.pop(key)
            for key, value in row.items():
                if key!="accuracy":
                    row[key] = ast.literal_eval(value)
            results[name] = row
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", nargs="+", required=True, type=Path)
    parser.add_argument("--current", nargs="+", required=True, type=Path)
    parser.add_argument("--repeat", action="append", type=Path, default=[],
                        help="Include an additional set of matches, preserving the original results")
    args = parser.parse_args()
    base = (baseline_csv(args.baseline[0]) if len(args.baseline)==1 and args.baseline[0].is_file()
            else collect(args.baseline))
    current = collect(args.current, True)
    batches = [("after", current)]
    batches.extend((folder.name, collect([folder], True)) for folder in args.repeat)
    failed = False
    writer = csv.writer(sys.stdout, lineterminator="\n")
    fields = list(next(iter(current.values())))
    writer.writerow(["world","run",*fields,"lost_tiles","new_tiles","regressions"])
    for name in WORLDS + EXTRA_WORLDS:
        old = set(base[name]["missed"]) if "missed" in base[name] else None
        writer.writerow([name,"before",*(base[name].get(k,"") for k in fields),"","",""])
        for label, results in batches:
            if name not in results and results is not current:
                continue
            result = results[name]
            changes = list(regressions(base[name], result))
            failed |= bool(changes)
            new = set(result["missed"])
            writer.writerow([name,label,*(result[k] for k in fields),
                             sorted(new-old) if old is not None else "",
                             sorted(old-new) if old is not None else ""," ".join(changes)])
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
