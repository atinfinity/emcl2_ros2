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

"""Unit tests for the sticky PR comment ordering in the CI report scripts."""

import os
import sys
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import post_localization_eval as ape  # noqa: E402
import post_recovery_eval as rec  # noqa: E402

APE = ape.MARKER
REC = rec.MARKER


class FakeApi:
    """In-memory issue comments behind the same signature as the scripts' api()."""

    def __init__(self, bodies=(), page_size=100):
        self.page_size = page_size
        self.comments = []
        self.next_id = 1
        self.calls = []
        self.fail = {}
        self.hook = None
        for b in bodies:
            self.add(b)

    def add(self, body, bot=True):
        user = ({'login': 'github-actions[bot]', 'type': 'Bot'} if bot
                else {'login': 'alice', 'type': 'User'})
        self.comments.append({'id': self.next_id, 'body': body, 'user': user})
        self.next_id += 1
        return self.next_id - 1

    def layout(self):
        return [(c['id'], 'A' if APE in c['body'] else 'R' if REC in c['body'] else '?')
                for c in self.comments]

    def count(self, method):
        return sum(1 for m, _ in self.calls if m == method)

    def __call__(self, method, path, token, payload=None, headers=None):
        self.calls.append((method, path))
        if self.fail.get(method, 0) > 0:
            self.fail[method] -= 1
            return 500, {}
        if method == 'GET':
            snapshot = [dict(c) for c in self.comments]
            if self.hook:
                hook, self.hook = self.hook, None
                hook()
            page = int(path.split('&page=')[1]) if '&page=' in path else 1
            lo = (page - 1) * self.page_size
            if headers is not None and lo + self.page_size < len(snapshot):
                nxt = f'https://api.github.com/x/comments?per_page=100&page={page + 1}'
                headers['Link'] = f'<{nxt}>; rel="next", <{nxt}>; rel="last"'
            return 200, snapshot[lo:lo + self.page_size]
        if method == 'POST':
            return 201, {'id': self.add(payload['body'])}
        cid = int(path.rsplit('/', 1)[1])
        found = [c for c in self.comments if c['id'] == cid]
        if not found:
            return 404, {}
        if method == 'PATCH':
            found[0]['body'] = payload['body']
        else:
            self.comments.remove(found[0])
        return 200, {}


def run_ape(fake, text='new'):
    with mock.patch.object(ape, 'api', fake):
        return ape.post_sticky('o/r', '1', 't', f'{APE}\n{text}')


def run_rec(fake, text='new'):
    with mock.patch.object(rec, 'api', fake):
        return rec.post_sticky_below('o/r', '1', 't', f'{REC}\n{text}')


class RecoveryOrderTest(unittest.TestCase):

    def test_recovery_first_creates_pending_then_ape_overwrites(self):
        fake = FakeApi()
        self.assertEqual(run_rec(fake), 0)
        self.assertEqual(fake.layout(), [(1, 'A'), (2, 'R')])
        self.assertIn('Pending', fake.comments[0]['body'])
        self.assertEqual(run_ape(fake, 'real'), 0)
        self.assertEqual(fake.layout(), [(1, 'A'), (2, 'R')])
        self.assertNotIn('Pending', fake.comments[0]['body'])
        self.assertIn('real', fake.comments[0]['body'])

    def test_correct_order_only_patches(self):
        for run in (run_rec, run_ape):
            fake = FakeApi([f'{APE}\nold', f'{REC}\nold'])
            self.assertEqual(run(fake), 0)
            self.assertEqual(fake.layout(), [(1, 'A'), (2, 'R')])
            self.assertEqual(fake.count('POST'), 0)
            self.assertEqual(fake.count('DELETE'), 0)
            self.assertEqual(fake.count('PATCH'), 1)

    def test_recovery_only_becomes_ape_then_recovery(self):
        fake = FakeApi([f'{REC}\nold'])
        self.assertEqual(run_rec(fake), 0)
        self.assertEqual(fake.layout(), [(2, 'A'), (3, 'R')])

    def test_reversed_order_is_fixed_in_one_run(self):
        fake = FakeApi([f'{REC}\nold', f'{APE}\nold'])
        self.assertEqual(run_rec(fake), 0)
        self.assertEqual(fake.layout(), [(2, 'A'), (3, 'R')])

    def test_duplicates_collapse_to_lowest_valid_id(self):
        fake = FakeApi([f'{APE}\na', f'{REC}\nb', f'{REC}\nc', f'{APE}\nd'])
        self.assertEqual(run_rec(fake), 0)
        self.assertEqual(fake.layout(), [(1, 'A'), (2, 'R'), (4, 'A')])
        fake = FakeApi([f'{APE}\na', f'{REC}\nb', f'{REC}\nc', f'{APE}\nd'])
        self.assertEqual(run_ape(fake), 0)
        self.assertEqual(fake.layout(), [(1, 'A'), (2, 'R'), (3, 'R')])

    def test_list_failure_posts_nothing(self):
        for run in (run_rec, run_ape):
            fake = FakeApi()
            fake.fail['GET'] = 1
            self.assertEqual(run(fake), 0)
            self.assertEqual(fake.count('POST'), 0)
            self.assertEqual(fake.comments, [])

    def test_placeholder_failure_skips_recovery(self):
        fake = FakeApi()
        fake.fail['POST'] = 1
        self.assertNotEqual(run_rec(fake), 0)
        self.assertEqual(fake.comments, [])

    def test_write_failure_deletes_nothing(self):
        fake = FakeApi([f'{APE}\na', f'{REC}\nb', f'{REC}\nc'])
        fake.fail['PATCH'] = 1
        self.assertNotEqual(run_rec(fake), 0)
        self.assertEqual(fake.count('DELETE'), 0)
        self.assertEqual(len(fake.comments), 3)

    def test_delete_failure_is_retried_next_run(self):
        fake = FakeApi([f'{APE}\na', f'{REC}\nb', f'{REC}\nc'])
        fake.fail['DELETE'] = 1
        self.assertEqual(run_rec(fake), 0)
        self.assertEqual(len(fake.comments), 3)
        self.assertEqual(run_rec(fake), 0)
        self.assertEqual(fake.layout(), [(1, 'A'), (2, 'R')])

    def test_human_comments_with_marker_are_ignored(self):
        for run in (run_rec, run_ape):
            fake = FakeApi()
            fake.add(f'{APE}\nquoted', bot=False)
            fake.add(f'{REC}\nquoted', bot=False)
            fake.add(f'see\n{APE}\n{REC}', bot=False)
            before = [dict(c) for c in fake.comments]
            self.assertEqual(run(fake), 0)
            self.assertEqual(fake.count('DELETE'), 0)
            self.assertEqual(fake.comments[:3], before)
            self.assertEqual(fake.count('PATCH'), 0)
        # the human APE comment does not count as the APE comment for ordering
        fake = FakeApi()
        fake.add(f'{APE}\nquoted', bot=False)
        self.assertEqual(run_rec(fake), 0)
        self.assertIn('Pending', fake.comments[1]['body'])

    def test_marker_must_start_the_body(self):
        fake = FakeApi([f'quote: {APE}', f'{APE}\nreal'])
        self.assertEqual(run_ape(fake), 0)
        self.assertEqual(fake.comments[0]['body'], f'quote: {APE}')
        self.assertEqual(fake.count('POST'), 0)

    def test_marker_on_second_page_is_found(self):
        for run in (run_rec, run_ape):
            fake = FakeApi(page_size=2)
            for _ in range(3):
                fake.add('chatter', bot=False)
            fake.add(f'{APE}\nold')
            fake.add(f'{REC}\nold')
            self.assertEqual(run(fake), 0)
            self.assertEqual(fake.count('POST'), 0)
            self.assertEqual(fake.count('DELETE'), 0)
            self.assertEqual(fake.count('PATCH'), 1)
            self.assertGreater(fake.count('GET'), 1)

    def test_concurrent_runs_converge(self):
        fake = FakeApi()
        # Run A lists the empty thread; run B finishes completely; A continues.
        fake.hook = lambda: run_rec(fake, 'B')
        self.assertEqual(run_rec(fake, 'A'), 0)
        self.assertEqual(run_rec(fake), 0)
        self.assertEqual(run_ape(fake), 0)
        layout = fake.layout()
        self.assertEqual([m for _, m in layout], ['A', 'R'])
        self.assertLess(layout[0][0], layout[1][0])


class MismatchTableTest(unittest.TestCase):
    def _dir(self, name, files=None):
        d = os.path.join(self._tmp, name)
        os.makedirs(d)
        for fname, text in (files or {}).items():
            with open(os.path.join(d, fname), 'w') as f:
                f.write(text)
        return d

    def setUp(self):
        import tempfile
        self._t = tempfile.TemporaryDirectory()
        self.addCleanup(self._t.cleanup)
        self._tmp = self._t.name

    def test_mismatch_txt_gives_difference_and_details(self):
        d = self._dir('localization_eval_arcs', {'mismatch.txt': (
            'side=world\ncircle=1.0,2.0,3.0\n'
            'world_rects=1,2,0.5,0.5;3,4,0.5,0.5;5,6,0.5,0.5\n'
            'world_affected_beams=52.8%\nworld_gaps=0.4,0.5,0.6\n'
            'world_min_gap=0.4\nworld_gap_ok=true\n')})
        table = ape.ape_table([('x', d)], {}, with_difference=True)
        self.assertIn('| shape | Difference |', table)
        self.assertIn('3 slabs, world only, 52.8% of beams', table)
        det = ape.mismatch_details([('x', d)])
        self.assertTrue(det.startswith('<details>'))
        self.assertIn('world_only slabs', det)
        self.assertIn('1,2,0.5,0.5;3,4,0.5,0.5;5,6,0.5,0.5', det)
        self.assertIn('0.4,0.5,0.6', det)

    def test_missing_mismatch_txt_is_na(self):
        d = self._dir('localization_eval_arcs')
        table = ape.ape_table([('x', d)], {}, with_difference=True)
        self.assertIn('| arcs | n/a |', table)
        self.assertEqual(ape.mismatch_details([('x', d)]), '')

    def test_tracking_table_unchanged(self):
        d = self._dir('localization_eval_full', {'mismatch.txt': 'side=map\n'})
        table = ape.ape_table([('x', d)], {})
        self.assertNotIn('Difference', table)
        self.assertEqual(table.splitlines()[1], '|---|' + '---|' * 9)
        self.assertTrue(table.splitlines()[2].startswith('| full | n/a |'))
        self.assertEqual(len(table.splitlines()[0].split('|')), 12)


class OdomTableTest(unittest.TestCase):
    def setUp(self):
        import tempfile
        self._t = tempfile.TemporaryDirectory()
        self.addCleanup(self._t.cleanup)

    def _dir(self, name, files=None):
        d = os.path.join(self._t.name, name)
        os.makedirs(d)
        for fname, text in (files or {}).items():
            with open(os.path.join(d, fname), 'w') as f:
                f.write(text)
        return d

    def _run_main(self, argv, baseline=None):
        import io
        import contextlib
        buf = io.StringIO()
        env = {k: v for k, v in os.environ.items()
               if k not in ('GITHUB_TOKEN', 'GITHUB_REPOSITORY', 'PR_NUMBER',
                            'GITHUB_STEP_SUMMARY')}
        with mock.patch.object(sys, 'argv', ['x'] + argv), \
                mock.patch.dict(os.environ, env, clear=True), \
                contextlib.redirect_stdout(buf), \
                contextlib.redirect_stderr(io.StringIO()):
            ape.main()
        return buf.getvalue()

    def test_ratio_and_ape_in_odom_table(self):
        d = self._dir('localization_eval_odom', {
            'odom_ratio.txt': 'odom_path=14.4\ngt_path=12.0\nratio=1.200\n',
            'ape_stats.txt': '       rmse\t0.250000\n       max\t0.500000\n'})
        table = ape.ape_table([('x', d)], {}, with_ratio=True)
        lines = table.splitlines()
        self.assertIn('| shape | odom/GT path |', lines[0])
        self.assertEqual(len(lines[0].split('|')), 13)
        self.assertTrue(lines[2].startswith('| odom | 1.200 | 0.250 | n/a |'))

    def test_missing_ratio_is_na(self):
        d = self._dir('localization_eval_odom')
        table = ape.ape_table([('x', d)], {}, with_ratio=True)
        self.assertTrue(table.splitlines()[2].startswith('| odom | n/a | n/a |'))

    def test_main_odom_section_present_only_with_flag(self):
        full = self._dir('localization_eval_full')
        odom = self._dir('localization_eval_odom', {'odom_ratio.txt': 'ratio=1.190\n'})
        mism = self._dir('localization_eval_unmapped', {'mismatch.txt': 'side=world\n'})
        base_args = ['Full=' + full, '--mismatch', 'U=' + mism]
        without = self._run_main(base_args)
        self.assertNotIn('Degraded odometry', without)
        for form in (['--odom', 'O=' + odom], ['--odom=O=' + odom]):
            with_odom = self._run_main(base_args + form)
            self.assertIn('### Degraded odometry (arcs path)', with_odom)
            self.assertIn('| odom | 1.190 |', with_odom)
            # tracking and mismatch tables are unchanged; the odom block only appends
            self.assertTrue(with_odom.startswith(without.rstrip('\n')))

    def test_odom_only_does_not_fall_back_to_output_dir(self):
        odom = self._dir('localization_eval_odom')
        out = self._run_main(['--odom', 'O=' + odom])
        self.assertIn('Degraded odometry', out)

    def test_tracking_table_unchanged_by_ratio_flag_off(self):
        d = self._dir('localization_eval_arcs', {'odom_ratio.txt': 'ratio=1.2\n'})
        table = ape.ape_table([('x', d)], {})
        self.assertNotIn('odom/GT', table)
        self.assertEqual(len(table.splitlines()[0].split('|')), 12)


if __name__ == '__main__':
    unittest.main()
