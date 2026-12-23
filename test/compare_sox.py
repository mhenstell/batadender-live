#!/usr/bin/env python3
"""Check batadender-fx against sox, byte for byte.

    test/compare_sox.py path/to/batadender-fx

Needs sox on the PATH (sox 14.4.2, as batadender uses). For each effect chain it runs batadender's
sox command and batadender-fx on the same inputs, and compares:

  -D        sox without dither             vs  --no-dither --threads 1   (must match exactly)
  -R        sox's dither, repeatable seed  vs  --sox-seed                (must match exactly)
  threads   sox -D                         vs  --no-dither, all threads  (bytes that differ)

The inputs are random bytes (every u-law code, lots of clipping) and a synthetic 24-bit BMP.
"""
import json
import os
import random
import struct
import subprocess
import sys
import tempfile

# (name, chain as batadender saves it, the effect arguments batadender passes to sox)
CASES = [
    ("echo default", [{"Echo": {"gain_in": 0.5, "gain_out": 1.0, "delay": 60.0, "decay": 0.5}}],
     "echo 0.5 1 60 0.5"),
    ("echo short", [{"Echo": {"gain_in": 0.8, "gain_out": 0.9, "delay": 1.0, "decay": 0.7}}],
     "echo 0.8 0.9 1 0.7"),
    ("echo loud", [{"Echo": {"gain_in": 1.0, "gain_out": 1.0, "delay": 999.9, "decay": 1.0}}],
     "echo 1 1 999.9 1"),
    ("flanger", ["Flanger"], "flanger"),
    ("overdrive default", [{"Overdrive": {"gain": 20.0, "colour": 20.0}}], "overdrive 20 20"),
    ("overdrive max", [{"Overdrive": {"gain": 100.0, "colour": 100.0}}], "overdrive 100 100"),
    ("overdrive 0 dB", [{"Overdrive": {"gain": 0.0, "colour": 50.0}}], "overdrive 0 50"),
    ("phaser default", [{"Phaser": {"gain_in": 0.3, "gain_out": 0.9, "delay": 1.0, "decay": 0.5, "speed": 0.2}}],
     "phaser 0.3 0.9 1 0.5 0.2 -t"),
    ("phaser long", [{"Phaser": {"gain_in": 0.9, "gain_out": 1.0, "delay": 5.0, "decay": 0.99, "speed": 2.0}}],
     "phaser 0.9 1 5 0.99 2 -t"),
    ("phaser short", [{"Phaser": {"gain_in": 0.1, "gain_out": 0.5, "delay": 0.02, "decay": 0.3, "speed": 0.1}}],
     "phaser 0.1 0.5 0.02 0.3 0.1 -t"),
    ("reverse", ["Reverse"], "reverse"),
    ("tremolo default", [{"Tremolo": {"speed": 5.0, "depth": 0.8}}], "tremolo 5 0.8"),
    ("tremolo deep", [{"Tremolo": {"speed": 0.37, "depth": 100.0}}], "tremolo 0.37 100"),
    ("tremolo fast", [{"Tremolo": {"speed": 20.0, "depth": 50.0}}], "tremolo 20 50"),
    ("echo, reverse", [{"Echo": {"gain_in": 0.5, "gain_out": 1.0, "delay": 60.0, "decay": 0.5}}, "Reverse"],
     "echo 0.5 1 60 0.5 reverse"),
    ("reverse, echo", ["Reverse", {"Echo": {"gain_in": 0.5, "gain_out": 1.0, "delay": 60.0, "decay": 0.5}}],
     "reverse echo 0.5 1 60 0.5"),
    ("tremolo, reverse", [{"Tremolo": {"speed": 3.0, "depth": 60.0}}, "Reverse"], "tremolo 3 60 reverse"),
    ("tremolo, echo", [{"Tremolo": {"speed": 3.0, "depth": 60.0}},
                       {"Echo": {"gain_in": 0.7, "gain_out": 0.8, "delay": 10.0, "decay": 0.6}}],
     "tremolo 3 60 echo 0.7 0.8 10 0.6"),
    ("echo, echo", [{"Echo": {"gain_in": 0.5, "gain_out": 1.0, "delay": 60.0, "decay": 0.5}},
                    {"Echo": {"gain_in": 0.6, "gain_out": 0.9, "delay": 7.0, "decay": 0.4}}],
     "echo 0.5 1 60 0.5 echo 0.6 0.9 7 0.4"),
    ("phaser, tremolo, flanger", [{"Phaser": {"gain_in": 0.3, "gain_out": 0.9, "delay": 1.0, "decay": 0.5, "speed": 0.2}},
                                  {"Tremolo": {"speed": 5.0, "depth": 30.0}}, "Flanger"],
     "phaser 0.3 0.9 1 0.5 0.2 -t tremolo 5 30 flanger"),
    ("all six", [{"Echo": {"gain_in": 0.5, "gain_out": 1.0, "delay": 60.0, "decay": 0.5}}, "Flanger",
                 {"Overdrive": {"gain": 20.0, "colour": 20.0}},
                 {"Phaser": {"gain_in": 0.3, "gain_out": 0.9, "delay": 1.0, "decay": 0.5, "speed": 0.2}},
                 "Reverse", {"Tremolo": {"speed": 5.0, "depth": 0.8}}],
     "echo 0.5 1 60 0.5 flanger overdrive 20 20 phaser 0.3 0.9 1 0.5 0.2 -t reverse tremolo 5 0.8"),
]


def bmp(w, h):
    """A 24-bit BMP with gradients and a few solid blocks, like a typical image"""
    row = (w * 3 + 3) & ~3
    data = bytearray()
    for y in range(h):
        r = bytearray()
        for x in range(w):
            if (x // 64 + y // 64) % 5 == 0:
                r += bytes((40, 200, 90))
            else:
                r += bytes(((x * 255 // w) & 255, (y * 255 // h) & 255, ((x + y) * 3) & 255))
        data += r + bytes(row - w * 3)
    header = b"BM" + struct.pack("<IHHI", 54 + len(data), 0, 0, 54)
    header += struct.pack("<IiiHHIIiiII", 40, w, h, 1, 24, 0, len(data), 2835, 2835, 0, 0)
    return header + data


def run(cmd):
    r = subprocess.run(cmd, capture_output=True)
    if r.returncode not in (0,):
        raise RuntimeError(f"{' '.join(cmd)} failed ({r.returncode}): {r.stderr.decode(errors='replace')}")


def diff(a, b):
    """Bytes that differ, plus the length difference"""
    with open(a, "rb") as f:
        x = f.read()
    with open(b, "rb") as f:
        y = f.read()
    return sum(1 for i, j in zip(x, y) if i != j) + abs(len(x) - len(y)), len(x), len(y)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    tool = os.path.abspath(sys.argv[1])
    tmp = tempfile.mkdtemp(prefix="batadender-test-")
    rnd = random.Random(1)
    inputs = {
        "random": bytes(rnd.getrandbits(8) for _ in range(300_000)),
        "image": bmp(480, 270),
    }
    for name, data in inputs.items():
        with open(os.path.join(tmp, name), "wb") as f:
            f.write(data)

    failures = 0
    print(f"{'chain':28} {'input':7} {'-D':>8} {'-R':>8} {'threads':>8}")
    for name, chain, soxfx in CASES:
        cj = os.path.join(tmp, "chain.json")
        with open(cj, "w") as f:
            json.dump(chain, f)
        for inp in inputs:
            src = os.path.join(tmp, inp)
            res = []
            for sox_opt, tool_opts in (("-D", ["--no-dither", "--threads", "1"]), ("-R", ["--sox-seed"]),
                                       ("-D", ["--no-dither"])):
                a, b = os.path.join(tmp, "sox.out"), os.path.join(tmp, "fx.out")
                run(["sox", sox_opt, "-t", "ul", "-c", "1", "-r", "48k", src, "-t", "ul", a, "trim", "0", "100s", ":"]
                    + soxfx.split())
                run([tool] + tool_opts + [cj, src, b])
                res.append(diff(a, b))
            exact = res[0][0] == 0 and res[1][0] == 0
            failures += not exact
            cell = lambda r: "same" if r[0] == 0 else f"{r[0]} B"
            lens = "" if res[0][1] == res[0][2] else f"  (length sox {res[0][1]}, fx {res[0][2]})"
            print(f"{name:28} {inp:7} {cell(res[0]):>8} {cell(res[1]):>8} {cell(res[2]):>8}{lens}"
                  + ("" if exact else "   <-- MISMATCH"))
    print("all exact" if not failures else f"{failures} mismatches")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
