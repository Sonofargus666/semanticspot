"""Create a local RGB-D world from the installed Webots R2025a Spot example."""

import argparse
from pathlib import Path


HERE = Path(__file__).resolve().parent
DEFAULT_OUTPUT = HERE.parent / "build" / "semanticspot_rgbd.wbt"


def build_world(stock):
    marker = "\nSpot {\n"
    if not stock.startswith("#VRML_SIM R2025a ") or stock.count(marker) != 1:
        raise ValueError("Expected the Webots R2025a Spot example with a single Spot node")
    before, _, after = stock.partition(marker)
    robot_fields, _, rest = after.partition("\n}")
    if not rest or "controller " in robot_fields or "frontExtension" in robot_fields:
        raise ValueError("Start from the unmodified Webots Spot sample world")
    mount = (HERE / "rgbd_mount.wbt.inc").read_text(encoding="utf-8").rstrip()
    return f'{before}{marker}  controller "<extern>"\n{robot_fields}\n{mount}\n}}{rest}'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stock_world", type=Path)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()
    if args.stock_world.resolve() == args.output.resolve():
        parser.error("Choose an output path separate from the installed example")
    try:
        contents = build_world(args.stock_world.read_text(encoding="utf-8"))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        try:
            with args.output.open("x", encoding="utf-8") as output:
                output.write(contents)
        except FileExistsError:
            if args.output.read_text(encoding="utf-8") != contents:
                parser.error(f"{args.output} already contains a different world. Choose another --output.")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(args.output.resolve())


if __name__ == "__main__":
    main()
