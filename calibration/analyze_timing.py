"""Estimate relative optical-event timing; positive lag means B is later than A.

Use recordings of the same irregular light changes, with camera controls locked.
An interpolated millisecond search grid does not imply millisecond accuracy.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.signal import find_peaks


def load_series(path, time_key):
    rows = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    scale = 1e-9 if time_key.endswith('_ns') else 1e-6
    pairs = [(r[time_key]*scale, r['mean']) for r in rows if r.get(time_key, 0) and np.isfinite(r['mean'])]
    values = np.array(pairs, dtype=float)
    if len(values) < 60:
        raise ValueError('Too few valid timestamped frames')
    if (np.diff(values[:, 0]) <= 0).any():
        raise ValueError('Duplicate or nonmonotonic timestamps; inspect raw capture')
    return values[:, 0], values[:, 1]


def events(t, value):
    d = np.diff(value)
    noise = np.median(np.abs(d-np.median(d)))*1.4826
    threshold = max(.4, 8*noise, .08*float(np.percentile(value, 95)-np.percentile(value, 5)))
    distance = max(1, int(.35/np.median(np.diff(t))))
    indices, _ = find_peaks(np.abs(d), height=threshold, distance=distance)
    return [(float((t[i]+t[i+1])/2), float(d[i])) for i in indices], threshold


def estimate(ta, a, tb, b, max_lag=.3):
    if min(np.ptp(a), np.ptp(b)) < 2 or min(np.std(a), np.std(b)) < .25:
        raise ValueError('Brightness signal is too flat for timing estimation')
    dt = min(np.median(np.diff(ta)), np.median(np.diff(tb)))
    start, end = max(ta[0], tb[0])+max_lag, min(ta[-1], tb[-1])-max_lag
    if end-start < 5:
        raise ValueError('Too little overlapping recording')
    grid = np.arange(start, end, .002)
    aa = np.interp(grid, ta, a)
    aa = (aa-aa.mean())/aa.std()
    lags = np.arange(-max_lag, max_lag+.0005, .001)
    scores = []
    for lag in lags:
        bb = np.interp(grid+lag, tb, b)
        bb = (bb-bb.mean())/bb.std()
        scores.append(float(np.mean(aa*bb)))
    best = int(np.argmax(scores))
    lag = float(lags[best])
    ea, threshold_a = events(ta, a)
    eb, threshold_b = events(tb, b)
    matched, used = [], set()
    for at, av in ea:
        options = [(abs(bt-at-lag), j, bt) for j, (bt, bv) in enumerate(eb)
                   if j not in used and np.sign(av) == np.sign(bv)]
        if options:
            distance, j, bt = min(options)
            if distance < max(.1, 2*dt):
                used.add(j)
                matched.append(dict(a_event_s=at, b_event_s=bt, lag_ms=(bt-at)*1000))
    warnings = []
    if best in (0, len(lags)-1):
        warnings.append('Best lag is at the search boundary')
    if scores[best] < .8:
        warnings.append('Weak brightness correlation')
    if len(matched) < 6:
        warnings.append('Fewer than six matched events; repeat with more irregular changes')
    result = dict(sign='Positive lag means B observes/records the same event later than A on the selected clock',
                  correlation_lag_ms=lag*1000, normalized_correlation=scores[best],
                  sample_period_ms=dt*1000, matched_events=matched,
                  detected_events_a=len(ea), detected_events_b=len(eb),
                  transition_thresholds=[threshold_a, threshold_b], warnings=warnings,
                  interpretation='Relative timing only. Search-grid spacing is not measurement accuracy.')
    if matched:
        delays = np.array([e['lag_ms'] for e in matched])
        result['event_lag_median_ms'] = float(np.median(delays))
        result['event_lag_p05_p95_ms'] = np.percentile(delays, [5, 95]).tolist()
        result['event_lag_mad_ms'] = float(np.median(np.abs(delays-np.median(delays))))
        if np.ptp(np.percentile(delays, [5, 95])) > .7*dt*1000:
            warnings.append('Event lags span much of a frame period; a fixed offset alone does not describe the event timing')
    result['valid_for_provisional_relative_timing'] = not warnings
    return result, lags, scores


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('a', type=Path)
    p.add_argument('b', type=Path)
    p.add_argument('--time-key', choices=['host_mono_ns', 'global_timestamp_us', 'system_timestamp_us'], default='host_mono_ns')
    p.add_argument('--skip-seconds', type=float, default=8)
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()
    ta, a = load_series(args.a, args.time_key)
    tb, b = load_series(args.b, args.time_key)
    origin = max(ta[0], tb[0])+args.skip_seconds
    a, ta = a[ta >= origin], ta[ta >= origin]-origin
    b, tb = b[tb >= origin], tb[tb >= origin]-origin
    result, lags, scores = estimate(ta, a, tb, b)
    result.update(a=str(args.a), b=str(args.b), time_key=args.time_key, skip_seconds=args.skip_seconds)
    args.out.mkdir(parents=True, exist_ok=False)
    (args.out/'timing.json').write_text(json.dumps(result, indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(11, 6))
    ax[0].plot(ta, a, label='A', linewidth=.8)
    ax[0].plot(tb, b, label='B', linewidth=.8)
    ax[0].set(xlabel='Seconds after warmup', ylabel='Mean grayscale intensity')
    ax[0].legend()
    ax[1].plot(lags*1000, scores)
    ax[1].set(xlabel='B delay relative to A (ms)', ylabel='Normalized correlation')
    fig.tight_layout()
    fig.savefig(args.out/'timing.png', dpi=140)
    plt.close(fig)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
