#!/usr/bin/env python3
"""
Turns the firmware's OLED screens into PNG files.

Builds and runs tests/screens, which contains the real drawing code from src/fw, so the pictures always match the
firmware. To see another state, add it to tests/screens/screens.c.

Examples:
    tools/render_display.py -o /tmp/screens     # all screens
    tools/render_display.py --manual            # update the pictures in docs/pics/screens
"""

import argparse
import pathlib
import subprocess
import sys

try:
    from PIL import Image
except ImportError:
    sys.exit("error: Pillow is required (pip install pillow)")

ROOT = pathlib.Path(__file__).resolve().parent.parent
SCREENS = ROOT / "tests" / "screens"

# Pictures in the manual, and the screens they show
MANUAL = {
    "idle": "idle-usb",
    "recording": "recording",
    "gps_searching": "gps-searching",
    "gps_ok": "gps-ready",
    "server_on": "wifi",
    "msc_mode": "usb-drive",
    "sleep": "sleep",
}


def render(source, target, scale, bezel):
    screen = Image.open(source).convert("L").point(lambda value: 255 - value).convert("RGB")
    screen = screen.resize((screen.width * scale, screen.height * scale), Image.NEAREST)
    framed = Image.new("RGB", (screen.width + 2 * bezel, screen.height + 2 * bezel), (30, 30, 32))
    framed.paste(screen, (bezel, bezel))
    framed.save(target)
    print(target)


def main():
    parser = argparse.ArgumentParser(description="Turn the firmware's OLED screens into PNG files.")
    where = parser.add_mutually_exclusive_group(required=True)
    where.add_argument("-o", "--output", type=pathlib.Path, help="write all screens to this directory")
    where.add_argument("--manual", action="store_true", help="update the pictures in the manual")
    parser.add_argument("--scale", type=int, default=8, help="size of a display pixel (default: 8)")
    parser.add_argument("--bezel", type=int, default=24, help="width of the frame (default: 24)")
    args = parser.parse_args()

    subprocess.run(["make", "-s", "-C", SCREENS], check=True)
    if args.manual:
        for picture, screen in MANUAL.items():
            render(SCREENS / "out" / f"{screen}.pbm", ROOT / "docs/pics/screens" / f"{picture}.png", args.scale, args.bezel)
    else:
        args.output.mkdir(parents=True, exist_ok=True)
        for screen in sorted((SCREENS / "out").glob("*.pbm")):
            render(screen, args.output / f"{screen.stem}.png", args.scale, args.bezel)


if __name__ == "__main__":
    main()
