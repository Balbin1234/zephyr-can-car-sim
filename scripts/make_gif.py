#!/usr/bin/env python3
"""Turn the frames of `car_sim --record` into an animated GIF.

The frames are named frame-<index>-<ms>ms.png, <ms> being the time since the
first one. Each GIF frame is shown until the next one's time, so the GIF plays
at the pace it was recorded even where the sim skipped a slot.

Usage (scripts/record-gif.sh runs it for you):
    make_gif.py build/record docs/media/demo.gif [--width 800] [--colors 64]
                [--from 2.0] [--to 10.0]
"""

import argparse
import re
import sys
from pathlib import Path

from PIL import Image

FRAME_NAME = re.compile(r"frame-\d+-(\d+)ms\.png$")


def load_frames(folder: Path, start: float, end: float | None) -> list[tuple[float, Path]]:
    frames = []
    for path in folder.iterdir():
        match = FRAME_NAME.search(path.name)
        if match:
            t = int(match.group(1)) / 1000.0
            if t >= start and (end is None or t < end):
                frames.append((t, path))
    return sorted(frames)


def durations_ms(times: list[float]) -> list[int]:
    """Per-frame display times in whole 10 ms (GIF's unit), without drift:
    round the frame times themselves, then take the differences."""
    ticks = [round((t - times[0]) * 100) for t in times]
    steps = [b - a for a, b in zip(ticks, ticks[1:])]
    steps.append(sorted(steps)[len(steps) // 2] if steps else 7)  # last: the median
    return [max(step, 2) * 10 for step in steps]  # browsers treat < 20 ms as 100 ms


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("frames", type=Path, help="folder with the recorded PNGs")
    parser.add_argument("output", type=Path, help="the GIF to write")
    parser.add_argument("--width", type=int, default=800, help="GIF width in pixels")
    parser.add_argument("--colors", type=int, default=64, help="palette size, at most 256")
    parser.add_argument("--from", dest="start", type=float, default=0.0,
                        help="skip frames before this time [s]")
    parser.add_argument("--to", dest="end", type=float, default=None,
                        help="skip frames from this time on [s]")
    args = parser.parse_args()

    frames = load_frames(args.frames, args.start, args.end)
    if len(frames) < 2:
        print(f"make_gif.py: fewer than 2 frames in {args.frames}", file=sys.stderr)
        return 1

    images = []
    for _, path in frames:
        with Image.open(path) as image:
            rgb = image.convert("RGB")
        height = round(rgb.height * args.width / rgb.width)
        images.append(rgb.resize((args.width, height), Image.Resampling.LANCZOS))

    # One palette for the whole GIF, from a sample of frames side by side:
    # per-frame palettes make flat areas flicker. Octree keeps the small
    # orange car and the plot colours; median cut spends the palette on the
    # large green and grey areas and turns them olive. No dithering: the
    # scene is flat colours, and dither noise changes every frame, which
    # costs size.
    sample = images[:: max(1, len(images) // 8)]
    sheet = Image.new("RGB", (args.width * len(sample), images[0].height))
    for i, image in enumerate(sample):
        sheet.paste(image, (i * args.width, 0))
    palette = sheet.quantize(colors=args.colors, method=Image.Quantize.FASTOCTREE)
    gif = [image.quantize(palette=palette, dither=Image.Dither.NONE) for image in images]

    args.output.parent.mkdir(parents=True, exist_ok=True)
    gif[0].save(args.output, save_all=True, append_images=gif[1:],
                duration=durations_ms([t for t, _ in frames]), loop=0)

    seconds = frames[-1][0] - frames[0][0]
    size_mb = args.output.stat().st_size / 1e6
    print(f"{args.output}: {len(gif)} frames, {seconds:.1f} s, "
          f"{args.width}x{gif[0].height}, {size_mb:.1f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
