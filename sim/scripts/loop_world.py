#!/usr/bin/env python3
"""Write the loop world of sim/worlds/sim_eval_yard_loop.sdf (600 s, 13 laps) for another length (docs/sim_eval.md,
"Long run (memory)"; issue 80): the same models and plugin, the lap repeated as often as it fits, the rest of the time
added to the final hold, so that SIM_DURATION=<seconds> runs the whole script.

  loop_world.py <base.sdf> <out.sdf> --name <world name> --duration <seconds>

A lap is the 8 segments (straight, turn, straight, turn, straight, turn, straight, turn) that start at the first
short straight; the two segments before (hold, acceleration) and the two after (deceleration, hold) are kept.
Standard library only; the base file is not changed (it stays the 600 s world).
"""
import argparse
import re
import sys

LAP_SEGMENTS = 8
HEAD_SEGMENTS = 2
TAIL_SEGMENTS = 2
SEGMENT = re.compile(r'^\s*<segment duration="([0-9.]+)"')


def generate(text, name, duration):
    lines = text.split("\n")
    index = [i for i, line in enumerate(lines) if SEGMENT.match(line)]
    if len(index) < HEAD_SEGMENTS + LAP_SEGMENTS + TAIL_SEGMENTS or index != list(range(index[0], index[0] + len(index))):
        raise ValueError("the base world does not have one block of segments with at least one lap")
    segments = [lines[i] for i in index]
    seconds = [float(SEGMENT.match(line).group(1)) for line in segments]
    head, tail = segments[:HEAD_SEGMENTS], segments[-TAIL_SEGMENTS:]
    lap = segments[HEAD_SEGMENTS:HEAD_SEGMENTS + LAP_SEGMENTS]
    lap_s = sum(seconds[HEAD_SEGMENTS:HEAD_SEGMENTS + LAP_SEGMENTS])
    fixed_s = sum(seconds[:HEAD_SEGMENTS]) + sum(seconds[-TAIL_SEGMENTS:])
    laps = int((duration - fixed_s) // lap_s)
    if laps < 1:
        raise ValueError("a run of %g s does not fit one lap" % duration)
    spare = round(duration - fixed_s - laps * lap_s, 6)
    last = re.sub(r'duration="[0-9.]+"', 'duration="%s"' % ("%.6f" % (seconds[-1] + spare)).rstrip("0").rstrip("."), tail[-1], count=1)
    body = head + lap * laps + tail[:-1] + [last]
    out = lines[:index[0]] + body + lines[index[-1] + 1:]
    text = "\n".join(out)
    renamed = re.sub(r'<world name="[^"]*">', '<world name="%s">' % name, text, count=1)
    if renamed == text and '<world name="%s">' % name not in text:
        raise ValueError("no <world name=...> in the base world")
    return renamed, laps


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("base")
    parser.add_argument("out")
    parser.add_argument("--name", required=True)
    parser.add_argument("--duration", type=float, required=True)
    args = parser.parse_args(argv)
    text, laps = generate(open(args.base).read(), args.name, args.duration)
    with open(args.out, "w") as handle:
        handle.write(text)
    print("%s: %d laps, %g s" % (args.out, laps, args.duration))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
