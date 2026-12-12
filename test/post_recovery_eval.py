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
Post the recovery / global-localization convergence metrics to the pull request.

Informational only: reports whether and how fast emcl2 recovers a correct pose
from a wrong / uniform belief. It never gates the PR -- a non-convergence is a
result, not a failure. Posts/updates a single sticky comment via the GitHub REST
API (urllib only, no extra tooling).

Args: one or more "Label=/path/to/output_dir" entries, each holding a
convergence.txt produced by convergence_metrics.py.

Env: GITHUB_TOKEN, GITHUB_REPOSITORY (owner/repo), PR_NUMBER, GITHUB_RUN_ID.
"""

import base64
import glob
import json
import os
import re
import statistics
import sys
import urllib.error
import urllib.request

API = 'https://api.github.com'
ASSETS_BRANCH = 'ci-assets'
MARKER = '<!-- recovery-localization-eval -->'
# Same value as MARKER in post_localization_eval.py (the APE comment). Keep in sync.
APE_MARKER = '<!-- evo-localization-eval -->'
PLACEHOLDER = (
    f'{APE_MARKER}\n'
    '## localization CI: APE (emcl2 vs Gazebo ground truth)\n\n'
    '_Pending: the APE result has not been posted for this PR yet._\n'
)


def api(method, path, token, payload=None, headers=None):
    url = path if path.startswith('http') else API + path
    data = json.dumps(payload).encode() if payload is not None else None
    req = urllib.request.Request(url, data=data, method=method)
    req.add_header('Authorization', f'Bearer {token}')
    req.add_header('Accept', 'application/vnd.github+json')
    req.add_header('X-GitHub-Api-Version', '2022-11-28')
    try:
        with urllib.request.urlopen(req) as resp:
            body = resp.read()
            if headers is not None:
                headers.update(resp.headers.items())
            return resp.status, (json.loads(body) if body else {})
    except urllib.error.HTTPError as e:
        return e.code, (json.loads(e.read() or b'{}'))


def parse(path):
    """Parse a convergence.txt 'key=value key=value ...' line into a dict."""
    try:
        line = open(path).read().split('\n')[0].strip()
    except OSError:
        return {}
    out = {}
    for tok in line.split():
        if '=' in tok:
            k, v = tok.split('=', 1)
            out[k] = v
    return out


def upload_asset(repo, token, local_path, remote_path):
    """Create or update a file on the ci-assets branch; return its raw URL (or None)."""
    if not os.path.exists(local_path):
        return None
    with open(local_path, 'rb') as f:
        content = base64.b64encode(f.read()).decode()
    status, cur = api(
        'GET', f'/repos/{repo}/contents/{remote_path}?ref={ASSETS_BRANCH}', token)
    payload = {'message': f'update {remote_path}', 'content': content, 'branch': ASSETS_BRANCH}
    if status == 200 and 'sha' in cur:
        payload['sha'] = cur['sha']
    st, resp = api('PUT', f'/repos/{repo}/contents/{remote_path}', token, payload)
    if st not in (200, 201):
        print(f'asset upload failed ({st}): {resp}', file=sys.stderr)
        return None
    return f'https://raw.githubusercontent.com/{repo}/{ASSETS_BRANCH}/{remote_path}'


def collect(parent):
    """Parse every run*/convergence.txt under parent (or a single one directly)."""
    runs = []
    for f in sorted(glob.glob(os.path.join(parent, 'run*', 'convergence.txt'))):
        m = parse(f)
        if m:
            runs.append(m)
    if not runs:
        m = parse(os.path.join(parent, 'convergence.txt'))
        if m:
            runs.append(m)
    return runs


def _floats(runs, key, only_converged=False):
    out = []
    for r in runs:
        if only_converged and r.get('converged') != '1':
            continue
        try:
            out.append(float(r.get(key, 'nan')))
        except ValueError:
            pass
    return out


def aggregate(runs):
    """Success rate plus median time-to-converge / final error over N runs."""
    converged = sum(1 for r in runs if r.get('converged') == '1')
    ttc = _floats(runs, 'time_to_converge_s', only_converged=True)
    finals = _floats(runs, 'final_error_m')
    return {
        'n': len(runs),
        'converged': converged,
        'med_ttc': statistics.median(ttc) if ttc else None,
        'med_final': statistics.median(finals) if finals else None,
    }


def row(label, a):
    if a['n'] == 0:
        return f'| {label} | 0 | ⚠️ no result | – | – |'
    rate = 100.0 * a['converged'] / a['n']
    ttc = f'{a["med_ttc"]:.1f} s' if a['med_ttc'] is not None else '–'
    fin = f'{a["med_final"]:.3f} m' if a['med_final'] is not None else '–'
    return f'| {label} | {a["n"]} | {a["converged"]}/{a["n"]} ({rate:.0f}%) | {ttc} | {fin} |'


def _is_bot_comment(c, marker):
    """Return True for a comment written by the Actions bot that starts with marker."""
    user = c.get('user')
    return (isinstance(user, dict)
            and user.get('type') == 'Bot'
            and user.get('login') == 'github-actions[bot]'
            and (c.get('body') or '').startswith(marker))


def _next_link(link):
    """Return the rel="next" URL of a Link header, or None."""
    for part in (link or '').split(','):
        m = re.match(r'\s*<([^>]*)>\s*;\s*rel="next"', part)
        if m:
            return m.group(1)
    return None


def list_comments(base, pr, token):
    """Return every comment of the PR (following pagination), or None on failure."""
    url = f'{base}/{pr}/comments?per_page=100'
    comments = []
    while url:
        headers = {}
        status, page = api('GET', url, token, headers=headers)
        if status != 200 or not isinstance(page, list):
            print(f'listing comments failed ({status})', file=sys.stderr)
            return None
        comments += [c for c in page if isinstance(c, dict) and 'id' in c]
        url = _next_link(headers.get('Link'))
    return comments


def _ok(status):
    return 200 <= status < 300


def post_sticky_below(repo, pr, token, body):
    """
    Post/update the recovery comment so that it sits below the APE comment.

    Returns 0 on success or when the comments cannot be listed (nothing is
    posted then), 1 if a write failed. If no APE comment exists yet, a pending
    placeholder carrying the APE marker is created first; the APE job later
    overwrites it in place, so the APE comment always has the smaller id.
    """
    base = f'/repos/{repo}/issues'
    comments = list_comments(base, pr, token)
    if comments is None:
        print('::warning::could not list the PR comments; skipping the recovery comment')
        return 0

    def with_marker(marker):
        return sorted((c for c in comments if _is_bot_comment(c, marker)),
                      key=lambda c: c['id'])

    apes = with_marker(APE_MARKER)
    if apes:
        ape_id = apes[0]['id']
    else:
        st, resp = api('POST', f'{base}/{pr}/comments', token, {'body': PLACEHOLDER})
        if not _ok(st) or 'id' not in resp:
            print(f'creating the APE placeholder failed ({st}); skipping', file=sys.stderr)
            return 1
        ape_id = resp['id']

    mine = with_marker(MARKER)
    keep = next((c for c in mine if c['id'] > ape_id), None)
    if keep:
        st, resp = api('PATCH', f'{base}/comments/{keep["id"]}', token, {'body': body})
        keep_id = keep['id']
        print(f'updated comment {keep_id}')
    else:
        st, resp = api('POST', f'{base}/{pr}/comments', token, {'body': body})
        keep_id = resp.get('id') if isinstance(resp, dict) else None
        print('created comment')
    if not _ok(st):
        print(f'writing the comment failed ({st})', file=sys.stderr)
        return 1

    for c in mine:
        if c['id'] != keep_id:
            st, _ = api('DELETE', f'{base}/comments/{c["id"]}', token)
            if not _ok(st):
                print(f'deleting stale comment {c["id"]} failed ({st})', file=sys.stderr)
    return 0


def main():
    token = os.environ['GITHUB_TOKEN']
    repo = os.environ['GITHUB_REPOSITORY']
    pr = os.environ['PR_NUMBER']
    run_id = os.environ.get('GITHUB_RUN_ID', '')

    entries = []
    threshold = '?'
    for arg in sys.argv[1:]:
        label, _, out_dir = arg.partition('=')
        runs = collect(out_dir)
        if runs:
            threshold = runs[0].get('threshold_m', threshold)
        entries.append((label, out_dir, aggregate(runs)))
    if not entries:
        print('no scenarios given', file=sys.stderr)
        return 2

    rows = '\n'.join(row(lbl, a) for lbl, _, a in entries)

    # Upload each scenario's convergence-curve plot to the ci-assets branch and
    # embed it inline (skipped silently if a plot is missing or upload fails).
    plots = ''
    for i, (label, out_dir, _) in enumerate(entries):
        url = upload_asset(
            repo, token, os.path.join(out_dir, 'convergence_plot.png'),
            f'pr{pr}_recovery_{i}.png')
        if url:
            plots += f'\n**{label} — translation error over time:**\n\n![{label}]({url})\n'

    body = (
        f'{MARKER}\n'
        '## localization CI: recovery / global localization\n\n'
        f'Convergence of emcl2 to the true pose from a wrong / uniform belief '
        f'(threshold = {threshold} m), aggregated over N runs. Medians are over '
        f'converged runs (time) and all runs (final error). Informational — does '
        f'not gate the PR.\n\n'
        '| scenario | runs | converged | median time to converge '
        '| median final error |\n'
        '|---|---|---|---|---|\n'
        f'{rows}\n'
        f'{plots}\n'
        f'<sub>generated by CI run {run_id}</sub>'
    )

    return post_sticky_below(repo, pr, token, body)


if __name__ == '__main__':
    sys.exit(main())
