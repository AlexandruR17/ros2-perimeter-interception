"""Writes the base alarm, sounds/siren.wav, from nothing but arithmetic.

A two-tone air raid wail: the pitch slides up and back down once a cycle, with a
second voice a fifth above it so that it carries, and a slow tremolo on top. It is
generated instead of downloaded so that the sound in the archive is the project's
own, with nobody's licence attached to it.

  python3 -m perimeter_defense_sim.make_siren [path]
"""

from __future__ import annotations

import array
import math
import os
import sys
import wave

RATE = 16000          # Hz, plenty for a siren and small enough to keep in the repository
CYCLE_S = 4.0         # s, one full up-and-down wail
LOW_HZ = 440.0        # the bottom of the wail
HIGH_HZ = 880.0       # the top of it
FIFTH = 1.5           # the second voice, a fifth above
TREMOLO_HZ = 6.0      # the beat that makes it sound mechanical rather than electronic


def samples(cycles: int = 2) -> array.array:
    """The waveform of `cycles` wails, as 16 bit signed samples."""
    out = array.array('h')
    n = int(RATE * CYCLE_S * cycles)
    phase = phase5 = 0.0
    for i in range(n):
        t = (i / RATE) % CYCLE_S
        # Up for the first half of the cycle, down for the second, smoothly at the turns.
        k = t / CYCLE_S * 2.0
        ramp = k if k <= 1.0 else 2.0 - k
        ramp = 0.5 - 0.5 * math.cos(math.pi * ramp)          # ease in and out
        f = LOW_HZ + (HIGH_HZ - LOW_HZ) * ramp
        phase += 2.0 * math.pi * f / RATE
        phase5 += 2.0 * math.pi * f * FIFTH / RATE
        wave_ = 0.62 * math.sin(phase) + 0.30 * math.sin(phase5)
        wave_ += 0.08 * math.sin(3.0 * phase)                 # a little edge
        tremolo = 0.82 + 0.18 * math.sin(2.0 * math.pi * TREMOLO_HZ * i / RATE)
        # Fade the very start and end so that a repeat does not click.
        edge = min(1.0, i / (0.02 * RATE), (n - 1 - i) / (0.02 * RATE))
        out.append(int(max(-1.0, min(1.0, wave_ * tremolo * edge)) * 26000))
    return out


def write(path: str, cycles: int = 2) -> str:
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    with wave.open(path, 'wb') as f:
        f.setnchannels(1)
        f.setsampwidth(2)
        f.setframerate(RATE)
        f.writeframes(samples(cycles).tobytes())
    return path


def main(argv=None) -> None:
    argv = sys.argv[1:] if argv is None else argv
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    path = argv[0] if argv else os.path.join(here, 'sounds', 'siren.wav')
    print(f'{write(path)} ({os.path.getsize(path) / 1024:.0f} KiB)')


if __name__ == '__main__':
    main()
