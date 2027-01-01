"""Timestamp alignment for the localization diagnostics."""

from itertools import pairwise


def stamp_seconds(message):
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def window(samples, start, end, max_gap):
    """Clip samples to a time interval, interpolating at its edges."""
    while len(samples) > 1 and samples[1][0] <= start:
        samples.popleft()
    clipped = []
    for left, right in pairwise(samples):
        if right[0] <= start:
            continue
        if left[0] >= end:
            break
        dt = right[0] - left[0]
        if dt > max_gap or (not clipped and left[0] > start):
            return []
        if not clipped:
            fraction = (start - left[0]) / dt
            clipped.append((start, *(a + fraction * (b - a)
                                     for a, b in zip(left[1:], right[1:]))))
        if right[0] >= end:
            fraction = (end - left[0]) / dt
            clipped.append((end, *(a + fraction * (b - a)
                                   for a, b in zip(left[1:], right[1:]))))
            return clipped
        clipped.append(right)
    return []


def integral(samples, column):
    return sum(
        (right[0] - left[0]) * (right[column] + left[column]) / 2
        for left, right in pairwise(samples)
    )
