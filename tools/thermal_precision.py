"""Offline Raptor FW 1.5.9 property 1003 analysis. Never applies corrections."""

import argparse
import csv
import json
import math
from bisect import bisect_right
from contextlib import ExitStack
from statistics import fmean, stdev


SLOTS = [f'slot_{i}_C' for i in range(10)]


def read_series(stream, columns):
    reader = csv.reader(stream, strict=True)
    header = ['seconds', *columns]
    if next(reader, None) != header:
        raise ValueError('expected header: ' + ','.join(header))
    times = []
    data = {key: [] for key in columns}
    for row in reader:
        if len(row) != len(header):
            raise ValueError(f'line {reader.line_num}: wrong column count')
        t = float(row[0])
        if not math.isfinite(t) or t < 0 or (times and t <= times[-1]):
            raise ValueError(f'line {reader.line_num}: expected increasing elapsed seconds')
        times.append(t)
        for key, cell in zip(columns, row[1:]):
            value = float(cell or 0)
            if not math.isfinite(value):
                raise ValueError(f'line {reader.line_num}: nonfinite {key}')
            data[key].append(value)
    if not times:
        raise ValueError('no samples')
    return times, data


def regression(x, y):
    mean_x = fmean(x)
    dx = [v - mean_x for v in x]
    xx = sum(d * d for d in dx)
    if not xx:
        return None
    mean_y = fmean(y)
    return sum(d * (v - mean_y) for d, v in zip(dx, y)) / xx


def summary(times, values):
    slope = regression(times, values)
    return dict(n=len(times), start_s=times[0], end_s=times[-1],
                min_C=min(values), max_C=max(values),
                C_per_min=None if slope is None else 60 * slope)


def segments(times, values, gap):
    start = None
    for i, value in enumerate(values):
        if start is not None and (not value or times[i] - times[i-1] > gap):
            yield start, i
            start = None
        if value and start is None:
            start = i
    if start is not None:
        yield start, len(times)


def gauge_fit(times, values, gap, stamps, errors):
    x, y = [], []
    for t, error in zip(stamps, errors):
        i = bisect_right(times, t) - 1
        if i < 0 or not values[i]:
            continue
        temp = values[i]
        if times[i] != t:
            if i + 1 == len(times) or not values[i+1]:
                continue
            width = times[i+1] - times[i]
            if width > gap:
                continue
            temp += (values[i+1] - temp) * ((t - times[i]) / width)
        x.append(temp)
        y.append(error)
    n = len(x)
    slope = se = None
    if n >= 3 and min(x) != max(x):
        slope = regression(x, y)
        mx, my = fmean(x), fmean(y)
        rss = sum(((b - my) - slope * (a - mx))**2 for a, b in zip(x, y))
        se = math.sqrt(rss / (n - 2) / sum((a - mx)**2 for a in x))
    return dict(paired=n, unpaired=len(stamps) - n, mm_per_C=slope,
                slope_se_mm_per_C=se, span_C=max(x) - min(x) if n else None,
                mean_error_mm=fmean(y) if n else None,
                error_sd_mm=stdev(y) if n > 1 else None)


def analyze(stream, window=300, gap=6, rate=0.02, span=0.5, gauges=None, reference=None):
    if not all(math.isfinite(v) and v > 0 for v in (window, gap, rate, span)):
        raise ValueError('thresholds must be finite and positive')
    times, data = read_series(stream, SLOTS)
    disabled = [key for key, values in data.items() if not any(values)]
    if len(disabled) == len(data):
        raise ValueError('no active channels')
    channels = {}
    joint = [True] * len(times)
    for key, values in data.items():
        if key in disabled:
            continue
        runs = []
        states = [None] * len(times)
        tail = None
        for start, stop in segments(times, values, gap):
            runs.append(summary(times[start:stop], values[start:stop]))
            for i in range(start + 2, stop):
                # Include the closest sample at or before the window boundary.
                left = bisect_right(times, times[i] - window, start, i) - 1
                if left < start or i - left < 2:
                    continue
                stats = summary(times[left:i+1], values[left:i+1])
                states[i] = (abs(stats['C_per_min']) <= rate and
                             stats['max_C'] - stats['min_C'] <= span)
                if i == len(times) - 1:
                    tail = stats
        channels[key] = dict(segments=runs, last_window=tail, stable_at_end=states[-1],
                             missing=values.count(0))
        joint = [None if a is None or b is None else a and b
                 for a, b in zip(joint, states)]
    gauge = None
    if gauges is not None or reference is not None:
        if gauges is None or reference is None or not math.isfinite(reference) or reference <= 0:
            raise ValueError('supply both --gauges and a positive --reference-mm')
        stamps, measurements = read_series(gauges, ['measured_mm'])
        if min(measurements['measured_mm']) <= 0:
            raise ValueError('expected positive measured_mm')
        errors = [m - reference for m in measurements['measured_mm']]
        fits = {key: gauge_fit(times, data[key], gap, stamps, errors) for key in channels}
        gauge = dict(reference_mm=reference, samples=len(stamps), fits=fits)
    return dict(samples=len(times), disabled=disabled, channels=channels, gauge=gauge,
                window_s=window, max_gap_s=gap, max_abs_C_per_min=rate, max_span_C=span,
                time_gaps=sum(b - a > gap for a, b in zip(times, times[1:])),
                stable_at_end=joint[-1],
                first_stable_end_s=next((t for t, ok in zip(times, joint) if ok), None))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('temperatures', help='seconds,slot_0_C,...,slot_9_C CSV')
    parser.add_argument('--gauges', help='seconds,measured_mm CSV on the same clock')
    parser.add_argument('--reference-mm', type=float, help='known gauge length')
    parser.add_argument('--window', type=float, default=300, help='window seconds')
    parser.add_argument('--gap', type=float, default=6, help='maximum sample interval (s)')
    parser.add_argument('--rate', type=float, default=0.02, help='maximum absolute C/min')
    parser.add_argument('--span', type=float, default=0.5, help='maximum window range (C)')
    args = parser.parse_args()
    try:
        with ExitStack() as stack:
            def source(path):
                return stack.enter_context(open(path, encoding='utf-8-sig', newline=''))

            result = analyze(source(args.temperatures), args.window, args.gap, args.rate,
                             args.span, source(args.gauges) if args.gauges else None,
                             args.reference_mm)
            print(json.dumps(result, indent=2, allow_nan=False))
    except (OSError, ValueError, csv.Error, ArithmeticError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
