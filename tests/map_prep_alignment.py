"""Run with the exported official Europe navigation.bin as the argument."""

import math
from pathlib import Path
import struct
import sys


def check_alignment(cache, start, end):
    # The prefab curves provide independent anchors at both ends of the road.
    entrances, exits, roads = [], [], []
    with cache.open("rb") as stream:
        assert stream.read(8) == b"ETS2NAV2"
        count, = struct.unpack("<I", stream.read(4))
        for _ in range(count):
            a, b, road, size = struct.unpack("<QQBI", stream.read(21))
            if (a, b) == (start, end) or (not road and (b == start or a == end)):
                points = stream.read(size * 12)
                first = struct.unpack_from("<f4xf", points)
                last = struct.unpack_from("<f4xf", points, -12)
                if road:
                    roads.append((first, last))
                if not road and b == start:
                    entrances.append(last)
                if not road and a == end:
                    exits.append(first)
            else:
                stream.seek(size * 12, 1)
    assert len(roads) == 1 and entrances and exits, "Expected a single road between two junctions"
    first, last = roads[0]
    gaps = min(math.dist(first, p) for p in entrances), min(math.dist(last, p) for p in exits)
    assert max(gaps) < 0.1, f"Road {start} to {end} has junction gaps of {gaps} metres"


def check_two_plus_one(cache):
    # Recorded drive through the 2+1 section. Both directions meet the
    # same prefab, which provides three independent lane positions.
    start, end = 5922352695732731904, 5922689524801601536
    forward, reverse, incoming, outgoing = [], [], [], []
    with cache.open("rb") as stream:
        assert stream.read(8) == b"ETS2NAV2"
        count, = struct.unpack("<I", stream.read(4))
        for _ in range(count):
            a, b, road, size = struct.unpack("<QQBI", stream.read(21))
            if start not in (a, b):
                stream.seek(size * 12, 1)
                continue
            points = list(struct.iter_unpack("<f4xf", stream.read(size * 12)))
            if road and end in (a, b):
                (forward if a == start else reverse).append(points)
            elif not road:
                (incoming if b == start else outgoing).append(points[-1] if b == start else points[0])

    assert len(forward) == 2 and len(reverse) == 1 and incoming and outgoing
    truck = (32218.820312, -85556.593750)
    assert min(math.dist(truck, point) for lane in forward for point in lane) < 1.1
    for anchor in incoming:
        assert min(math.dist(anchor, lane[0]) for lane in forward) < 0.1
    for anchor in outgoing:
        assert math.dist(anchor, reverse[0][-1]) < 0.1


if __name__ == "__main__":
    check_two_plus_one(Path(sys.argv[1]))
    check_alignment(Path(sys.argv[1]), 3308225533301882880, 3056236349264560606)
    # The two junctions use opposite sides of the road spline.
    check_alignment(Path(sys.argv[1]), 3204432135441289026, 6861693439895076866)
    # Left-hand traffic uses the opposite inset.
    check_alignment(Path(sys.argv[1]), 11599702606779170, 11599704070591264)
