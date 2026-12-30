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
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    sys.exit("error: Pillow 10.1 or newer is required (pip install pillow)")

ROOT = pathlib.Path(__file__).resolve().parent.parent
SCREENS = ROOT / "tests" / "screens"

# Pictures in the manual, and the screens they show
MANUAL = {
    "gps_ok": "gps-ready",
    "msc_mode": "usb-drive",
    "sleep": "sleep",
    "cal_comp": "cal-compress",
    "imu_level": "cal-level",
    "imu_tilt": "cal-tilt",
}

# Pictures with labels: the screen, and for each label the marked area in display pixels (left, top, right, bottom),
# the side the label is on, and its text. Labels on the same side are listed from left to right or top to bottom.
ANNOTATED = {
    "idle": ("idle-gps", [
        ((0, 0, 28, 7), "top", "Ready to record"),
        ((45, 0, 61, 7), "top", "GPS: module found?"),
        ((90, 0, 127, 7), "top", "Battery level, or a plug\non USB power"),
        ((14, 14, 114, 46), "right", "Time of day\n(--:-- if not set)"),
        ((0, 55, 31, 63), "bottom", "Fork sensor"),
        ((36, 55, 73, 63), "bottom", "Shock sensor"),
        ((78, 55, 104, 63), "bottom", "Motion sensors\n(IMUs)"),
    ]),
    "recording": ("recording-gps", [
        ((0, 0, 28, 7), "top", "Recording\n(dot blinks)"),
        ((36, 0, 52, 7), "top", "GPS: position\nfix?"),
        ((63, 0, 78, 7), "top", "Battery,\nor a plug"),
        ((88, 0, 127, 7), "top", "File number on\nthe SD card"),
        ((14, 14, 114, 46), "right", "Recording time"),
        ((0, 55, 104, 63), "bottom", "Sensors being recorded"),
    ]),
    "gps_searching": ("gps-searching", [
        ((22, 25, 105, 34), "right", "Satellites"),
        ((16, 36, 111, 45), "right", "Estimated accuracy"),
        ((22, 55, 105, 63), "bottom", "What the left button does now"),
    ]),
    "server_on": ("wifi", [
        ((30, 12, 98, 30), "right", "Wi-Fi server is on"),
        ((36, 39, 91, 47), "bottom", "Status: connected, app connected or live preview"),
    ]),
    "cal_exp": ("cal-extend", [
        ((0, 0, 65, 7), "top", "Calibration is running"),
        ((109, 0, 127, 7), "top", "Step 1 of 4"),
        ((1, 12, 126, 40), "right", "What to do"),
        ((24, 42, 103, 51), "right", "Sensors that answer"),
        ((33, 55, 94, 63), "bottom", "Press Left when the bike is in position"),
    ]),
    "cal_problem": ("cal-not-moved", [
        ((11, 0, 116, 16), "top", "What went wrong"),
        ((2, 19, 125, 38), "right", "Details"),
        ((0, 45, 120, 63), "right", "What the buttons\ndo now"),
    ]),
    "error": ("error-recording", [
        ((3, 0, 124, 16), "top", "What went wrong"),
        ((0, 21, 127, 41), "right", "Likely cause"),
        ((21, 55, 106, 63), "bottom", "What to do next"),
    ]),
}
MARK = (224, 108, 0)
TEXT = (32, 32, 36)


def render(source, target, scale, bezel):
    screen = Image.open(source).convert("L").point(lambda value: 255 - value).convert("RGB")
    screen = screen.resize((screen.width * scale, screen.height * scale), Image.NEAREST)
    framed = Image.new("RGB", (screen.width + 2 * bezel, screen.height + 2 * bezel), (30, 30, 32))
    framed.paste(screen, (bezel, bezel))
    framed.save(target)
    print(target)



def annotate(source, target, labels, scale=5):
    bezel, gap, right, bottom = 12, 40, 240, 104
    top = 116 if any(side == "top" for _, side, _ in labels) else 20
    font = ImageFont.load_default(size=22)
    screen = Image.open(source).convert("L").point(lambda value: 255 - value).convert("RGB")
    width, height = screen.width * scale, screen.height * scale
    left = 20 + bezel
    picture = Image.new("RGB", (left + width + bezel + right, top + height + 2 * bezel + bottom), "white")
    draw = ImageDraw.Draw(picture)
    x0, y0 = left, top + bezel
    draw.rounded_rectangle((x0 - bezel, y0 - bezel, x0 + width + bezel, y0 + height + bezel), 8, fill=(30, 30, 32))
    picture.paste(screen.resize((width, height), Image.NEAREST), (x0, y0))

    for side in ("top", "right", "bottom"):
        group = [(area, text) for area, where, text in labels if where == side]
        sizes = [draw.multiline_textbbox((0, 0), text, font=font) for _, text in group]
        edge = 4  # labels move right until they no longer overlap
        for (area, text), size in zip(group, sizes):
            box = (x0 + area[0] * scale - 4, y0 + area[1] * scale - 4,
                   x0 + (area[2] + 1) * scale + 3, y0 + (area[3] + 1) * scale + 3)
            draw.rounded_rectangle(box, 5, outline=MARK, width=3)
            middle = ((box[0] + box[2]) // 2, (box[1] + box[3]) // 2)
            if side == "right":
                end = (x0 + width + bezel + 18, middle[1])
                draw.line(((box[2], middle[1]), end), fill=MARK, width=3)
                draw.multiline_text((end[0] + 8, end[1]), text, font=font, fill=TEXT, anchor="lm")
                continue
            x = max(edge, middle[0] - size[2] // 2)
            edge = x + size[2] + 22
            label = x + size[2] // 2
            if side == "top":
                end, start, anchor = (label, y0 - bezel - gap + 6), (middle[0], box[1]), "md"
                place = (label, end[1] - 6)
            else:
                end, start, anchor = (label, y0 + height + bezel + gap - 6), (middle[0], box[3]), "ma"
                place = (label, end[1] + 4)
            draw.line((start, end), fill=MARK, width=3)
            draw.multiline_text(place, text, font=font, fill=TEXT, anchor=anchor, align="center")
    picture.save(target)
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
        for picture, (screen, labels) in ANNOTATED.items():
            annotate(SCREENS / "out" / f"{screen}.pbm", ROOT / "docs/pics/screens" / f"{picture}.png", labels)
    else:
        args.output.mkdir(parents=True, exist_ok=True)
        for screen in sorted((SCREENS / "out").glob("*.pbm")):
            render(screen, args.output / f"{screen.stem}.png", args.scale, args.bezel)


if __name__ == "__main__":
    main()
