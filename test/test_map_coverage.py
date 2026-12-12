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

"""Tests for the affected-beam ratio and gap check in add_map_obstacles.py."""

import math
import os
import sys

import pytest


sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
amo = __import__('add_map_obstacles')


@pytest.fixture
def empty_map(tmp_path):
    """Build a 10 m x 10 m free map (0.05 m cells) with a 0.1 m occupied border."""
    n = 200
    px = bytearray([254] * (n * n))
    for i in range(n):
        for k in range(2):
            px[i + k * n] = 0
            px[i + (n - 1 - k) * n] = 0
            px[k + i * n] = 0
            px[(n - 1 - k) + i * n] = 0
    (tmp_path / 'm.pgm').write_bytes(b'P5\n200 200\n255\n' + bytes(px))
    (tmp_path / 'm.yaml').write_text(
        'image: m.pgm\nresolution: 0.05\norigin: [-5.0, -5.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return str(tmp_path / 'm.yaml')


def test_no_rects_gives_zero(empty_map):
    assert amo.affected_beam_ratio(empty_map, [], 0.0, 0.0, 0.4) == 0.0


def test_plate_matches_analytic_fraction(empty_map):
    # Plate face at x = 1.0 spanning y in [-1, 1]; a beam from the origin is
    # affected iff it hits the plate (the wall is 4.9 m away, so the range change
    # is large): |atan(1/1)| = 45 degrees either side -> 90 / 360 = 25%.
    ratio = amo.affected_beam_ratio(
        empty_map, [(1.05, 0.0, 0.1, 2.0)], 0.0, 0.0, 0.0, points=1)
    assert ratio == pytest.approx(0.25, abs=0.02)


def test_rect_circle_gap():
    assert amo.rect_circle_gap((1.05, 0.0, 0.1, 2.0), 0.0, 0.0, 0.4) == pytest.approx(0.6)
    # corner distance: dx = 1.0, dy = 1.0 -> sqrt(2) - 0.4
    assert amo.rect_circle_gap((2.0, 2.0, 2.0, 2.0), 0.0, 0.0, 0.4) == pytest.approx(
        math.sqrt(2) - 0.4)
    assert amo.rect_circle_gap((0.0, 0.0, 4.0, 4.0), 0.0, 0.0, 0.4) == 0.0


def test_gap_check_exit_code(empty_map, capsys):
    assert amo.coverage_main(['0,0,0.4', empty_map, '1.05,0,0.1,2.0']) == 0
    assert amo.coverage_main(['0,0,0.4', empty_map, '0.65,0,0.1,2.0']) == 1
