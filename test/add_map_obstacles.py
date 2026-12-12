#!/usr/bin/env python3
# Copyright 2026 emcl2_ros2 developers
# SPDX-FileCopyrightText: 2026 emcl2_ros2 developers
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU Lesser General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU Lesser General Public License for more details.
#
# You should have received a copy of the GNU Lesser General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""
Draw extra occupied rectangles onto an occupancy map (map/world mismatch eval).

Reads a base map (yaml + binary P5 pgm), paints axis-aligned obstacle rectangles
given in world metres, and writes mismatch_map.{pgm,yaml} into an output
directory with the same resolution and origin. Used to give emcl2 a map that
disagrees with the simulated world -- here the map gains obstacles the world
does not have (the "phantom obstacle" / removed-from-world case). No image
library is needed; the P5 pgm is parsed directly.

Usage:
  add_map_obstacles.py <base.yaml> <out_dir> "x,y,sx,sy;x,y,sx,sy;..."
where each obstacle is a centre (x, y) and footprint (sx, sy) in metres.

  add_map_obstacles.py --coverage cx,cy,r <base.yaml> "x,y,sx,sy;..."
writes nothing. It prints the affected-beam fraction (beams cast from points on the
circle centre (cx, cy) radius r whose range changes by more than 0.1 m when the
rectangles are added) and the smallest gap between any rectangle and the circle.
Exits 1 if that gap is below 0.3 m.
"""

import math
import os
import sys

RANGE_DELTA = 0.1     # a beam counts as affected if its range changes by more than this
MIN_GAP = 0.3         # smallest allowed rectangle-to-path-circle gap [m]
MAX_RANGE = 20.0


def read_pgm(path):
    """Parse a binary (P5) pgm into (width, height, maxval, bytearray)."""
    with open(path, 'rb') as f:
        raw = f.read()
    pos = 0

    def token():
        nonlocal pos
        while pos < len(raw) and raw[pos:pos + 1].isspace():
            pos += 1
        if pos < len(raw) and raw[pos:pos + 1] == b'#':      # comment to end of line
            while pos < len(raw) and raw[pos:pos + 1] != b'\n':
                pos += 1
            return token()
        start = pos
        while pos < len(raw) and not raw[pos:pos + 1].isspace():
            pos += 1
        return raw[start:pos]

    magic = token()
    if magic != b'P5':
        raise ValueError('not a binary (P5) pgm: {}'.format(path))
    width = int(token())
    height = int(token())
    maxval = int(token())
    pos += 1  # exactly one whitespace byte separates the header from the data
    return width, height, maxval, bytearray(raw[pos:pos + width * height])


def read_yaml(path):
    """Minimal reader for the resolution/origin/image fields of a map yaml."""
    meta = {}
    for line in open(path):
        line = line.split('#', 1)[0].strip()
        if ':' not in line:
            continue
        key, val = line.split(':', 1)
        meta[key.strip()] = val.strip()
    return meta


def parse_rects(spec):
    rects = []
    for obstacle in spec.split(';'):
        obstacle = obstacle.strip()
        if obstacle:
            rects.append(tuple(float(v) for v in obstacle.split(',')))
    return rects


def load_map(base_yaml):
    """Return (meta, res, ox, oy, width, height, maxval, pixels) of a map yaml."""
    meta = read_yaml(base_yaml)
    res = float(meta['resolution'])
    origin = meta['origin'].strip('[]').split(',')
    ox, oy = float(origin[0]), float(origin[1])
    img_path = meta['image'].strip('"\'')
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(os.path.abspath(base_yaml)), img_path)
    width, height, maxval, px = read_pgm(img_path)
    return meta, res, ox, oy, width, height, maxval, px


def paint(px, rects, res, ox, oy, width, height):
    """Paint the (cx, cy, sx, sy) rectangles as occupied into px (in place)."""
    for cx, cy, sx, sy in rects:
        col0 = int(round((cx - sx / 2 - ox) / res))
        col1 = int(round((cx + sx / 2 - ox) / res))
        row_lo = int(round((cy - sy / 2 - oy) / res))
        row_hi = int(round((cy + sy / 2 - oy) / res))
        for col in range(max(0, col0), min(width, col1 + 1)):
            for r in range(max(0, row_lo), min(height, row_hi + 1)):
                px[col + (height - 1 - r) * width] = 0  # occupied (black); row 0 = top


def raycast(occ, res, ox, oy, width, height, x, y, theta, max_range=MAX_RANGE):
    """Range from (x, y) along theta to the first occupied cell (max_range if none)."""
    step = res / 2.0
    dx, dy = math.cos(theta), math.sin(theta)
    d = 0.0
    while d < max_range:
        col = int(math.floor((x + dx * d - ox) / res))
        row = int(math.floor((y + dy * d - oy) / res))
        if not (0 <= col < width and 0 <= row < height):
            return max_range
        if occ[col + (height - 1 - row) * width]:
            return d
        d += step
    return max_range


def rect_circle_gap(rect, cx, cy, r):
    """Smallest distance between an axis-aligned rectangle and a circle (>= 0)."""
    rx, ry, sx, sy = rect
    ddx = max(abs(cx - rx) - sx / 2, 0.0)
    ddy = max(abs(cy - ry) - sy / 2, 0.0)
    return max(math.hypot(ddx, ddy) - r, 0.0)


def affected_beam_ratio(base_yaml, rects, cx, cy, r, points=36, beams=360):
    """Fraction of beams from points on the circle whose range changes by > 0.1 m."""
    meta, res, ox, oy, width, height, _, px = load_map(base_yaml)
    thresh = float(meta.get('occupied_thresh', '0.65'))
    negate = int(meta.get('negate', '0'))

    def occupancy(pix):
        if negate:
            return [v / 255.0 > thresh for v in pix]
        return [(255 - v) / 255.0 > thresh for v in pix]

    with_px = bytearray(px)
    paint(with_px, rects, res, ox, oy, width, height)
    occ0, occ1 = occupancy(px), occupancy(with_px)
    hit = 0
    for i in range(points):
        a = 2 * math.pi * i / points
        x, y = cx + r * math.cos(a), cy + r * math.sin(a)
        for j in range(beams):
            th = 2 * math.pi * j / beams
            r0 = raycast(occ0, res, ox, oy, width, height, x, y, th)
            r1 = raycast(occ1, res, ox, oy, width, height, x, y, th)
            if abs(r1 - r0) > RANGE_DELTA:
                hit += 1
    return hit / float(points * beams)


def coverage_main(argv):
    if len(argv) < 3:
        sys.stderr.write(
            'usage: add_map_obstacles.py --coverage cx,cy,r base.yaml "x,y,sx,sy;..."\n')
        return 2
    cx, cy, r = (float(v) for v in argv[0].split(','))
    rects = parse_rects(argv[2])
    ratio = affected_beam_ratio(argv[1], rects, cx, cy, r)
    gaps = [rect_circle_gap(rc, cx, cy, r) for rc in rects]
    min_gap = min(gaps) if gaps else float('inf')
    print('affected_beams={:.1f}%'.format(ratio * 100))
    print('gaps=' + ','.join('{:.2f}'.format(g) for g in gaps))
    print('min_gap={:.2f}'.format(min_gap))
    if min_gap < MIN_GAP:
        sys.stderr.write('[coverage] gap {:.2f} m < {} m\n'.format(min_gap, MIN_GAP))
        return 1
    return 0


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '--coverage':
        return coverage_main(sys.argv[2:])
    if len(sys.argv) < 4:
        sys.stderr.write('usage: add_map_obstacles.py base.yaml out_dir "x,y,sx,sy;..."\n')
        return 2
    base_yaml, out_dir, spec = sys.argv[1], sys.argv[2], sys.argv[3]

    meta, res, ox, oy, width, height, maxval, px = load_map(base_yaml)
    rects = parse_rects(spec)
    paint(px, rects, res, ox, oy, width, height)
    painted = len(rects)

    out_pgm = os.path.join(out_dir, 'mismatch_map.pgm')
    out_yaml = os.path.join(out_dir, 'mismatch_map.yaml')
    with open(out_pgm, 'wb') as f:
        f.write('P5\n{} {}\n{}\n'.format(width, height, maxval).encode())
        f.write(bytes(px))
    with open(out_yaml, 'w') as f:
        f.write('image: mismatch_map.pgm\n')
        f.write('resolution: {}\n'.format(meta['resolution']))
        f.write('origin: {}\n'.format(meta['origin']))
        f.write('negate: {}\n'.format(meta.get('negate', '0')))
        f.write('occupied_thresh: {}\n'.format(meta.get('occupied_thresh', '0.65')))
        f.write('free_thresh: {}\n'.format(meta.get('free_thresh', '0.196')))
    sys.stderr.write('[map] wrote {} with {} extra obstacle(s)\n'.format(out_yaml, painted))
    print(out_yaml)
    return 0


if __name__ == '__main__':
    sys.exit(main())
