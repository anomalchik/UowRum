"""Measure a periodic depth component at a pitch fixed from a photograph.

Input CSV (no header): transverse position, longitudinal position, depth.
Positions use the reference image's pixels. Depth is positive away from
the camera. The amplitude is in depth units, not peak-to-peak height.
Requires NumPy. Use only visible samples on the same surface.
"""
import argparse
import json

import numpy as np


def measure(samples, pitch, start, cycles):
    """Fit two periods per block, then compare phase between blocks."""
    data = np.asarray(samples, dtype=float)
    if data.ndim != 2 or data.shape[1] != 3 or not np.isfinite(data).all():
        raise ValueError("Expected finite three-column samples")
    if not np.isfinite([pitch, start]).all() or pitch <= 0 or cycles < 4 or cycles % 2:
        raise ValueError("Expected positive pitch and an even number of cycles >= 4")
    u, v, z = data.T
    phase = (v-start)/pitch
    coefficients = []
    indices = []
    for i in range(0, cycles, 2):
        keep = (phase >= i) & (phase < i+2)
        y = phase[keep]-i-1
        if len(y) < 40 or np.count_nonzero(np.histogram(y, 12, (-1,1))[0]) < 10:
            continue
        x = u[keep]
        x = (x-x.mean())/max(np.std(x), 1e-10)
        design = np.column_stack([np.ones(len(y)), x, y, x*x, x*y, y*y,
                                  np.cos(2*np.pi*y), np.sin(2*np.pi*y)])
        if np.linalg.cond(design) > 100:
            continue
        target = z[keep]
        weights = np.ones(len(y))
        for _ in range(5):
            beta = np.linalg.lstsq(design*weights[:, None], target*weights, rcond=None)[0]
            residual = target-design@beta
            scale = max(1e-12, 1.4826*np.median(abs(residual-np.median(residual))))
            weights = np.sqrt(1/np.maximum(1, abs(residual)/(1.5*scale)))
        # Positive cosine means a crest at the reference position.
        coefficients.append(-beta[-2:])
        indices.append(i//2)
    if len(coefficients) < 2:
        raise ValueError("Insufficient coverage for two disjoint blocks")
    pairs = np.array(coefficients)
    mean = pairs.mean(axis=0)
    amp = np.linalg.norm(mean)
    return dict(blocks=len(pairs), amplitude=float(amp),
                phase_cycles=float(np.arctan2(mean[1],mean[0])/(2*np.pi)) if amp > 1e-12 else None,
                coherence=float(amp/max(1e-12,np.mean(np.linalg.norm(pairs,axis=1)))),
                block_indices=indices, coefficients=pairs.tolist())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv")
    parser.add_argument("--pitch", type=float, required=True)
    parser.add_argument("--start", type=float, default=0.)
    parser.add_argument("--cycles", type=int, required=True)
    args = parser.parse_args()
    print(json.dumps(measure(np.loadtxt(args.csv, delimiter=","), args.pitch, args.start, args.cycles),
                     indent=2, allow_nan=False))
