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
Report the localization-evaluation result.

Builds a summary table (translation rmse, rotation rmse/max per trajectory,
next to the latest successful jazzy push run's artifact) and appends it to
$GITHUB_STEP_SUMMARY. On same-repo pull requests (PR_NUMBER set) it also
uploads the evo APE plots to the `ci-assets` branch (so they render inline)
and posts/updates a single sticky comment with the table followed by one
section per trajectory (APE stats, peak speeds, and plots). Uses only the
standard library (urllib, zipfile), so it needs no extra tooling. Informational:
a missing baseline shows as n/a and never fails the job.

Usage: post_localization_eval.py "Label=/path/to/output_dir" [...]
           [--mismatch "Label=/path/to/output_dir" ...]
           [--odom "Label=/path/to/output_dir" ...]
  Positional args are tracking runs. Each --mismatch run (map/world mismatch,
  driven on the arcs path) gets its own table after the tracking one and its
  section after the tracking sections. Each --odom run (degraded odometry,
  arcs path) gets a "Degraded odometry" table (odom / ground-truth path-length
  ratio from odom_ratio.txt, plus APE and the jazzy baseline) and its section
  after the mismatch ones. Each result dir holds ape_stats.txt /
  motion_stats.txt / trajectory_map.png /
  ape_plot_raw.png. With no args it falls back to a single unlabelled section
  from the OUTPUT_DIR env var.

Env: GITHUB_TOKEN and GITHUB_REPOSITORY (owner/repo) enable the jazzy
baseline; PR_NUMBER enables the PR comment (empty/unset skips it);
GITHUB_STEP_SUMMARY (set by the runner) receives the table; GITHUB_RUN_ID;
BASELINE_BRANCH (default jazzy).
"""

import base64
import io
import json
import os
import re
import sys
import urllib.error
import urllib.request
import zipfile

API = 'https://api.github.com'
ASSETS_BRANCH = 'ci-assets'
MARKER = '<!-- evo-localization-eval -->'
ARTIFACT_NAME = 'localization-eval'
WORKFLOW_FILE = 'test.yml'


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


def upload_asset(repo, token, local_path, remote_path):
    """Create or update a file on the ci-assets branch; return its raw URL."""
    with open(local_path, 'rb') as f:
        content = base64.b64encode(f.read()).decode()
    status, cur = api(
        'GET', f'/repos/{repo}/contents/{remote_path}?ref={ASSETS_BRANCH}', token)
    payload = {
        'message': f'update {remote_path}',
        'content': content,
        'branch': ASSETS_BRANCH,
    }
    if status == 200 and 'sha' in cur:
        payload['sha'] = cur['sha']
    st, resp = api('PUT', f'/repos/{repo}/contents/{remote_path}', token, payload)
    if st not in (200, 201):
        print(f'asset upload failed ({st}): {resp}', file=sys.stderr)
        sys.exit(1)
    return f'https://raw.githubusercontent.com/{repo}/{ASSETS_BRANCH}/{remote_path}'


def parse_stats(text):
    """Return {'rmse': float, 'max': float} found in an evo stats text (may be empty)."""
    out = {}
    for line in text.splitlines():
        m = re.match(r'^\s*(rmse|max)\s+([-+0-9.eE]+)\s*$', line)
        if m:
            try:
                out[m.group(1)] = float(m.group(2))
            except ValueError:
                pass
    return out


def read_stats(out, name):
    try:
        with open(os.path.join(out, name), errors='replace') as f:
            return parse_stats(f.read())
    except OSError:
        return {}


def shape_of(out):
    base = os.path.basename(os.path.normpath(out))
    return base.split('localization_eval_', 1)[-1]


def _cell(v, prec):
    return 'n/a' if v is None else f'{v:.{prec}f}'


def _delta(a, b, prec):
    if a is None or b is None:
        return 'n/a'
    return f'{a - b:+.{prec}f}'


def read_mismatch(out):
    """Parse OUTPUT_DIR/mismatch.txt (key=value lines) into a dict, or None if absent."""
    try:
        with open(os.path.join(out, 'mismatch.txt')) as f:
            lines = f.read().splitlines()
    except OSError:
        return None
    info = {}
    for line in lines:
        key, sep, val = line.partition('=')
        if sep:
            info[key.strip()] = val.strip()
    return info


def _sides(info):
    side = (info or {}).get('side', '')
    return ['world', 'map'] if side == 'both' else [side] if side in ('world', 'map') else []


def difference_cell(info):
    """One-line summary of a mismatch run for the table (n/a without mismatch.txt)."""
    sides = _sides(info)
    if not sides:
        return 'n/a'
    counts = [len([r for r in info.get(f'{s}_rects', '').split(';') if r]) for s in sides]
    beams = [info.get(f'{s}_affected_beams', 'n/a') for s in sides]
    if len(sides) == 1:
        return f'{counts[0]} slabs, {sides[0]} only, {beams[0]} of beams'
    return (f'{counts[0]} + {counts[1]} slabs, world and map, '
            f'{beams[0]} / {beams[1]} of beams')


def mismatch_details(runs):
    """Collapsed <details> listing the slab coordinates of each mismatch run ('' if none)."""
    lines = []
    for label, out in runs:
        info = read_mismatch(out)
        sides = _sides(info)
        if not sides:
            continue
        circle = f' (arc circle cx,cy,r = {info["circle"]})' if 'circle' in info else ''
        lines.append(f'**{label or shape_of(out)}**{circle}\n')
        for s in sides:
            name = f'{s}_only' if len(sides) == 1 else s
            lines.append(f'- {name} slabs (x,y,sx,sy): `{info.get(f"{s}_rects", "n/a")}`')
            lines.append(f'  - gap to circle [m]: {info.get(f"{s}_gaps", "n/a")}'
                         f' (min {info.get(f"{s}_min_gap", "n/a")},'
                         f' ok={info.get(f"{s}_gap_ok", "n/a")})')
        lines.append('')
    if not lines:
        return ''
    return ('<details><summary>Mismatch slab coordinates</summary>\n\n'
            + '\n'.join(lines) + '\n</details>\n')


def read_odom_ratio(out):
    """Parse OUTPUT_DIR/odom_ratio.txt (key=value lines) into a dict (empty if absent)."""
    info = {}
    try:
        with open(os.path.join(out, 'odom_ratio.txt')) as f:
            lines = f.read().splitlines()
    except OSError:
        return info
    for line in lines:
        key, sep, val = line.partition('=')
        if sep:
            try:
                info[key.strip()] = float(val)
            except ValueError:
                pass
    return info


def ratio_cell(out):
    """Odometry / ground-truth path-length ratio for the table ('n/a' if missing)."""
    return _cell(read_odom_ratio(out).get('ratio'), 3)


def ape_table(runs, baseline, with_difference=False, with_ratio=False):
    """Markdown table: this run vs the jazzy baseline for each trajectory shape."""
    rows = [
        '| shape ' + ('| Difference ' if with_difference else '')
        + ('| odom/GT path ' if with_ratio else '')
        + '| trans rmse (m) | jazzy | delta '
        '| rot rmse (deg) | jazzy | delta | rot max (deg) | jazzy | delta |',
        '|---|' + ('---|' if with_difference else '') + ('---|' if with_ratio else '')
        + '---|---|---|---|---|---|---|---|---|',
    ]
    for _, out in runs:
        shape = shape_of(out)
        cur = {'trans': read_stats(out, 'ape_stats.txt'),
               'rot': read_stats(out, 'ape_rot_stats.txt')}
        base = baseline.get(shape, {})
        cells = []
        for kind, key, prec in (('trans', 'rmse', 3), ('rot', 'rmse', 2), ('rot', 'max', 2)):
            c = cur[kind].get(key)
            b = base.get(kind, {}).get(key)
            cells += [_cell(c, prec), _cell(b, prec), _delta(c, b, prec)]
        diff = f'{difference_cell(read_mismatch(out))} | ' if with_difference else ''
        ratio = f'{ratio_cell(out)} | ' if with_ratio else ''
        rows.append(f'| {shape} | {diff}{ratio}' + ' | '.join(cells) + ' |')
    return '\n'.join(rows) + '\n'


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def download_zip(url, token):
    """Fetch an artifact zip; follow the 302 without forwarding Authorization."""
    req = urllib.request.Request(url)
    req.add_header('Authorization', f'Bearer {token}')
    req.add_header('Accept', 'application/vnd.github+json')
    req.add_header('X-GitHub-Api-Version', '2022-11-28')
    opener = urllib.request.build_opener(_NoRedirect)
    try:
        with opener.open(req) as resp:
            return resp.read()
    except urllib.error.HTTPError as e:
        location = e.headers.get('Location')
        if e.code not in (301, 302, 303, 307, 308) or not location:
            raise
    with urllib.request.urlopen(urllib.request.Request(location)) as resp:
        return resp.read()


def fetch_baseline(repo, token, branch, skip_run='', shapes=('full', 'arcs', 'spin')):
    """Return ({shape: {'trans': stats, 'rot': stats}}, run_url) from the latest jazzy run."""
    try:
        st, runs = api(
            'GET',
            f'/repos/{repo}/actions/workflows/{WORKFLOW_FILE}/runs'
            f'?branch={branch}&event=push&status=success&per_page=5', token)
        if st != 200:
            raise RuntimeError(f'list runs failed ({st})')
        for run in runs.get('workflow_runs', []):
            if str(run.get('id')) == str(skip_run):
                continue
            st, arts = api('GET', f'/repos/{repo}/actions/runs/{run["id"]}/artifacts', token)
            if st != 200:
                print(f'[baseline] list artifacts for run {run["id"]} failed ({st})',
                      file=sys.stderr)
                continue
            art = next((a for a in arts.get('artifacts', [])
                        if a.get('name') == ARTIFACT_NAME and not a.get('expired')), None)
            if art is None:
                continue
            zf = zipfile.ZipFile(io.BytesIO(download_zip(art['archive_download_url'], token)))
            names = zf.namelist()
            result = {}
            for shape in shapes:
                entry = {}
                for kind, fname in (('trans', 'ape_stats.txt'), ('rot', 'ape_rot_stats.txt')):
                    suffix = f'localization_eval_{shape}/{fname}'
                    hit = next((n for n in names if n.endswith(suffix)), None)
                    entry[kind] = parse_stats(
                        zf.read(hit).decode(errors='replace')) if hit else {}
                result[shape] = entry
            return result, run.get('html_url', '')
        raise RuntimeError('no successful run with a live artifact')
    except Exception as e:  # informational: never fail the job over the baseline
        print(f'baseline unavailable: {e}', file=sys.stderr)
        return {}, ''


def read_ape(out):
    raw = open(os.path.join(out, 'ape_stats.txt')).read().splitlines()
    start = next((i for i, ln in enumerate(raw) if ln.startswith('APE')), 0)
    return '\n'.join(
        ln for ln in raw[start:]
        if 'QStandardPaths' not in ln and 'Plot saved' not in ln).strip()


def section(repo, token, pr, label, out):
    """Build the markdown block for one trajectory's result (uploads its plots)."""
    slug = re.sub(r'[^a-z0-9]+', '', label.lower()) or 'run'
    parts = []
    if label:
        parts.append(f'### {label}\n\n')
    try:
        parts.append(f'```\n{read_ape(out)}\n```\n\n')
    except OSError:
        parts.append('_APE stats unavailable (run did not produce them)._\n\n')

    motion_path = os.path.join(out, 'motion_stats.txt')
    if os.path.exists(motion_path):
        text = open(motion_path).read().strip()
        if text:
            parts.append(f'**Peak speeds / path length (ground truth):**\n\n```\n{text}\n```\n\n')

    traj_path = os.path.join(out, 'trajectory_map.png')
    if os.path.exists(traj_path):
        url = upload_asset(repo, token, traj_path, f'pr{pr}_{slug}_traj_map.png')
        parts.append(
            '**Trajectory over the occupancy map (dashed = ground truth, '
            f'estimate colored by APE):**\n\n![{slug} trajectory on map]({url})\n\n')

    raw_path = os.path.join(out, 'ape_plot_raw.png')
    if os.path.exists(raw_path):
        url = upload_asset(repo, token, raw_path, f'pr{pr}_{slug}_ape_raw.png')
        parts.append(f'**APE over time:**\n\n![{slug} APE over time]({url})\n\n')
    return ''.join(parts)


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


def post_sticky(repo, pr, token, body):
    """
    Post/update the single APE comment; always return 0 (failures only warn).

    Uses the lowest-id comment carrying MARKER, then deletes duplicates after the
    write succeeds. Nothing is posted if the comment list cannot be read.
    Only comments by the Actions bot that start with MARKER are touched.
    """
    base = f'/repos/{repo}/issues'
    comments = list_comments(base, pr, token)
    if comments is None:
        print('::warning::could not list the PR comments; skipping the APE comment')
        return 0
    mine = sorted((c for c in comments if _is_bot_comment(c, MARKER)),
                  key=lambda c: c['id'])
    if mine:
        keep_id = mine[0]['id']
        st, _ = api('PATCH', f'{base}/comments/{keep_id}', token, {'body': body})
        print(f'updated comment {keep_id}')
    else:
        keep_id = None
        st, _ = api('POST', f'{base}/{pr}/comments', token, {'body': body})
        print('created comment')
    if not _ok(st):
        print(f'::warning::writing the APE comment failed ({st})')
        return 0
    for c in mine:
        if c['id'] != keep_id:
            st, _ = api('DELETE', f'{base}/comments/{c["id"]}', token)
            if not _ok(st):
                print(f'deleting stale comment {c["id"]} failed ({st})', file=sys.stderr)
    return 0


def main():
    token = os.environ.get('GITHUB_TOKEN', '')
    repo = os.environ.get('GITHUB_REPOSITORY', '')
    pr = os.environ.get('PR_NUMBER', '')
    run_id = os.environ.get('GITHUB_RUN_ID', '')
    branch = os.environ.get('BASELINE_BRANCH', 'jazzy')

    # "Label=dir" pairs; fall back to a single unlabelled OUTPUT_DIR section.
    runs, mismatch, odom = [], [], []
    groups = {'--mismatch': mismatch, '--odom': odom}
    args = sys.argv[1:]
    while args:
        arg = args.pop(0)
        target = runs
        flag = arg.split('=', 1)[0]
        if arg in groups:
            if not args:
                sys.exit(f'{arg} needs a "Label=dir" argument')
            arg, target = args.pop(0), groups[arg]
        elif flag in groups and '=' in arg:
            arg, target = arg.split('=', 1)[1], groups[flag]
        label, _, path = arg.partition('=')
        target.append((label.strip(), path.strip()))
    if not runs and not mismatch and not odom:
        runs = [('', os.environ['OUTPUT_DIR'])]

    baseline, base_url = {}, ''
    if token and repo:
        shapes = []
        for _, out in runs + mismatch + odom:
            if shape_of(out) not in shapes:
                shapes.append(shape_of(out))
        baseline, base_url = fetch_baseline(repo, token, branch, run_id, shapes)
    else:
        print('baseline unavailable: GITHUB_TOKEN/GITHUB_REPOSITORY not set', file=sys.stderr)

    heading = '## localization CI: APE (emcl2 vs Gazebo ground truth)\n\n'
    table = (
        '_Informational \u2014 does not gate the PR._ Columns "jazzy" are from the latest '
        f'successful `{branch}` push run'
        + (f' ([run]({base_url}))' if base_url else '')
        + '; delta = this run \u2212 jazzy. Single run; spread not yet characterised.\n\n'
        + ape_table(runs, baseline) + '\n')
    if mismatch:
        table += (
            '### Map/world mismatch (arcs path)\n\n'
            + ape_table(mismatch, baseline, with_difference=True) + '\n'
            + mismatch_details(mismatch))
    if odom:
        table += (
            '### Degraded odometry (arcs path)\n\n'
            'DiffDrive `wheel_radius` is scaled in the simulated robot, so odometry '
            'scales translation and rotation by that factor (below 1 = reads short) '
            'while the commanded speed is corrected to keep the true motion '
            'unchanged. "odom/GT path" is the odometry path length divided by the '
            'ground-truth path length (it should be close to the scale).\n\n'
            + ape_table(odom, baseline, with_ratio=True) + '\n')

    summary = os.environ.get('GITHUB_STEP_SUMMARY')
    if summary:
        with open(summary, 'a') as f:
            f.write(heading + table)

    if not pr:
        print(table)
        return

    blocks = ''.join(section(repo, token, pr, label, out) for label, out in runs + mismatch + odom)
    body = (
        f'{MARKER}\n'
        f'{heading}'
        'Accuracy across trajectory shapes -- straight lawnmower, sustained '
        'arc, and in-place rotation.\n\n'
        f'{table}'
        f'{blocks}'
        f'<sub>generated by CI run {run_id}</sub>'
    )

    # Sticky comment: update the existing marker comment if present, else create.
    return post_sticky(repo, pr, token, body)


if __name__ == '__main__':
    sys.exit(main())
