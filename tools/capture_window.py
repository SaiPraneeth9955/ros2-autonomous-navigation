#!/usr/bin/env python3
"""Capture one visible X11 application as a PNG or a short animated GIF."""
import argparse
from pathlib import Path
import time

from PIL import Image
from Xlib import X, display, error


def visible_windows(root):
    for window in root.query_tree().children:
        try:
            if window.get_attributes().map_state != X.IsViewable:
                continue
            name = window.get_wm_name()
            if name:
                if isinstance(name, bytes):
                    name = name.decode("utf-8", errors="replace")
                yield name, window
            yield from visible_windows(window)
        except error.BadWindow:
            continue


def snapshot(window):
    size = window.get_geometry()
    raw = window.get_image(0, 0, size.width, size.height, X.ZPixmap, 0xFFFFFFFF)
    if raw is None or len(raw.data) != size.width * size.height * 4:
        raise RuntimeError("X11 capture requires a 32-bpp viewable window")
    return Image.frombytes("RGB", (size.width, size.height), raw.data, "raw", "BGRX")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--title", choices=("gazebo", "rviz"))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--seconds", type=int, choices=range(1, 16), default=5)
    args = parser.parse_args()
    connection = display.Display()
    windows = list(visible_windows(connection.screen().root))
    if args.title is None and args.output is None:
        for title, window in windows:
            print(f"{window.id:#x} {title}")
        return
    if not args.title or not args.output or args.output.suffix.lower() not in (".png", ".gif"):
        parser.error("provide --title and a PNG or GIF output path")
    selected = [window for title, window in windows if args.title in title.casefold()]
    if len(selected) != 1:
        raise SystemExit(f"Expected one visible {args.title} window, found {len(selected)}")
    window, = selected
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.output.suffix.lower() == ".png":
        snapshot(window).save(args.output)
        return
    frames, captured = [], []
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        captured.append(time.monotonic())
        frame = snapshot(window)
        frame.thumbnail((800, 600))
        frames.append(frame)
        time.sleep(.18)
    intervals = [max(20, round(1000 * (b - a))) for a, b in zip(captured, captured[1:])]
    intervals.append(intervals[-1] if intervals else 200)
    frames[0].save(args.output, save_all=True, append_images=frames[1:], duration=intervals, loop=0)


if __name__ == "__main__":
    main()
