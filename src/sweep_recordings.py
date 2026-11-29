"""sweep_recordings.py - the fast comb tier against the five recordings in
test/audio, at a ladder of thresholds.

For each clip and each threshold it reports how many 32 ms frames have a comb
score above the band threshold, and how many alert events the tracker raises.
Wind clips are the negatives, rig clips the positives. The detector is built
from data/device_config.json, so it is the one on the board.

This is a per-frame count on 62 s of wind and three short rig clips. It shows
how far apart the two score distributions are at each threshold. It is not a
false-alarm rate: frames are not independent, and an alert needs a run of them.

Run from the repository root:
    python src/sweep_recordings.py
"""
import dataclasses
import json
import sys
from pathlib import Path

import numpy as np
from scipy.io import wavfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
from detector import CombDetector, Config, band_threshold, track  # noqa: E402

CLIPS = [
    ("wind 1", "Wind_recording_16k.wav", "neg"),
    ("wind 2", "Wind_recording_2_16k.wav", "neg"),
    ("rig steady, close", "two_propellers_stable_16k.wav", "pos"),
    ("rig punches, close", "two_propellers_punch_out_16k.wav", "pos"),
    ("rig at 14 m in wind", "two_propellers_with_wind_14m_distance_16k.wav", "pos"),
]
THRS = [1.20, 1.30, 1.40, 1.50, 1.60, 1.70, 1.80, 2.00]


def main():
    # The committed device configuration, not the dataclass defaults: the
    # firmware is built from this file, so this is the detector on the board.
    dev = json.loads((ROOT / "data" / "device_config.json").read_text())
    known = {f.name for f in dataclasses.fields(Config)}
    cfg = Config(**{k: v for k, v in dev["detector"].items() if k in known})
    det = CombDetector(cfg)
    rows = []
    for name, fn, kind in CLIPS:
        sr, x = wavfile.read(ROOT / "test" / "audio" / fn)
        assert sr == cfg.fs, sr
        x = np.asarray(x, dtype=np.float64)
        tr = det.analyze(x)
        n = len(tr["t"])
        out = []
        for thr in THRS:
            bt = np.array([band_threshold(float(f), thr, cfg) for f in tr["f0"]])
            k = int(np.sum(np.asarray(tr["score"]) > bt))
            ev = track(tr, thr, cfg)
            out.append((thr, k, len(ev)))
        rows.append((name, kind, n, len(x) / sr, out))
    neg = [r for r in rows if r[1] == "neg"]
    pooled = [(t, sum(r[4][i][1] for r in neg), sum(r[4][i][2] for r in neg))
              for i, t in enumerate(THRS)]
    rows.insert(2, ("wind, both clips", "neg", sum(r[2] for r in neg),
                    sum(r[3] for r in neg), pooled))
    print("frames with the comb score above the threshold: count (share), "
          "then alert events")
    print("clip".ljust(20), "frames", "  sec", *[f"{t:>15.2f}" for t in THRS])
    for name, kind, n, sec, out in rows:
        print(name.ljust(20), f"{n:6d}", f"{sec:5.1f}",
              *[f"{k:4d} ({100.0 * k / n:4.1f}%) {e:d}" .rjust(15)
                for _, k, e in out])


if __name__ == "__main__":
    main()
