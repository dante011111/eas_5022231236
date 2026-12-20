#!/usr/bin/env python3
"""Offline check of config/patrol_points.yaml against the saved map (no ROS needed).

Reports for every point: free / occupied / unknown, distance to the nearest wall, the heading that
yaw:auto will use, and draws an overview picture.

  python3 check_points.py --map ../maps/map.yaml --points ../config/patrol_points.yaml --out ~/eas_points_check.png
"""
import argparse
import math
import os

import numpy as np
import yaml
from PIL import Image


def load_map(path):
    path = os.path.expanduser(path)
    with open(path) as f:
        meta = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(os.path.dirname(path), meta['image'])).convert('L'), dtype=float)
    occ = (255.0 - img) / 255.0 if not meta.get('negate', 0) else img / 255.0
    free = occ < meta.get('free_thresh', 0.196)
    wall = occ > meta.get('occupied_thresh', 0.65)
    return meta, img.shape, free, wall


def world_to_cell(meta, shape, x, y):
    res = meta['resolution']
    col = int((x - meta['origin'][0]) / res)
    row = shape[0] - 1 - int((y - meta['origin'][1]) / res)     # image row 0 = top = max y
    return row, col


def wall_distance(meta, shape, wall, row, col, search=1.5):
    res = meta['resolution']
    r = int(search / res)
    r0, r1 = max(row - r, 0), min(row + r + 1, shape[0])
    c0, c1 = max(col - r, 0), min(col + r + 1, shape[1])
    rr, cc = np.nonzero(wall[r0:r1, c0:c1])
    if len(rr) == 0:
        return search
    return float(np.min(np.hypot(rr + r0 - row, cc + c0 - col)) * res)


def line_blocked(meta, shape, wall, p, q):
    """True if the straight line p->q crosses a wall cell (a rough hint only: the planner may go around)."""
    n = max(int(math.hypot(q[0] - p[0], q[1] - p[1]) / meta['resolution']), 2)
    for t in np.linspace(0.0, 1.0, n):
        row, col = world_to_cell(meta, shape, p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]))
        if 0 <= row < shape[0] and 0 <= col < shape[1] and wall[row, col]:
            return True
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--points', required=True)
    ap.add_argument('--out', default='points_check.png')
    ap.add_argument('--min-clear', type=float, default=0.35, help='required distance to walls (m)')
    args = ap.parse_args()

    meta, shape, free, wall = load_map(args.map)
    with open(os.path.expanduser(args.points)) as f:
        cfg = yaml.safe_load(f)
    seq = [(p.get('name', '?'), p.get('room', ''), p) for p in cfg['patrol_points']]
    seq.append(('HOME', 'start', cfg['home']))

    print('%-5s %-14s %8s %8s  %-9s %9s  %s' % ('name', 'room', 'x', 'y', 'cell', 'wall [m]', 'verdict / yaw'))
    problems = 0
    for i, (name, room, p) in enumerate(seq):
        x, y = float(p['x']), float(p['y'])
        row, col = world_to_cell(meta, shape, x, y)
        if not (0 <= row < shape[0] and 0 <= col < shape[1]):
            print('%-5s %-14s %8.2f %8.2f  OUTSIDE THE MAP  <-- fix' % (name, room[:14], x, y))
            problems += 1
            continue
        kind = 'wall' if wall[row, col] else ('free' if free[row, col] else 'unknown')
        d = wall_distance(meta, shape, wall, row, col)
        verdict = 'ok'
        if kind != 'free':
            verdict, problems = 'NOT IN FREE SPACE <-- move it', problems + 1
        elif d < args.min_clear:
            verdict, problems = 'TOO CLOSE TO A WALL (%.2f m) <-- move it' % d, problems + 1
        yaw = p.get('yaw', 'auto')
        if yaw in ('auto', None, ''):
            if i + 1 < len(seq):
                n = seq[i + 1][2]
                yaw = math.atan2(float(n['y']) - y, float(n['x']) - x)
            else:
                q = seq[i - 1][2]
                yaw = math.atan2(y - float(q['y']), x - float(q['x']))
        print('%-5s %-14s %8.2f %8.2f  %-9s %9.2f  %s, yaw=%.2f rad (%.0f deg)' %
              (name, room[:14], x, y, kind, d, verdict, float(yaw), math.degrees(float(yaw))))
        if i + 1 < len(seq) and line_blocked(meta, shape, wall, (x, y), (float(seq[i + 1][2]['x']), float(seq[i + 1][2]['y']))):
            print('      note: the straight line %s -> %s crosses a wall, the robot must go through a door (fine, just slower)'
                  % (name, seq[i + 1][0]))
    print('\n%s' % ('All points look fine.' if problems == 0 else '%d point(s) need attention.' % problems))

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    res = meta['resolution']
    ox, oy = meta['origin'][0], meta['origin'][1]
    extent = [ox, ox + shape[1] * res, oy, oy + shape[0] * res]
    img = np.where(wall, 0, np.where(free, 254, 205))
    fig, ax = plt.subplots(figsize=(8, 9))
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=extent, origin='upper')
    xs = [float(p['x']) for _, _, p in seq]
    ys = [float(p['y']) for _, _, p in seq]
    ax.plot(xs, ys, '--', color='tab:blue', lw=1)
    for (name, _, p), x, y in zip(seq, xs, ys):
        ax.plot(x, y, 'ro')
        ax.annotate(name, (x, y), textcoords='offset points', xytext=(6, 6), color='red', fontsize=11)
    ax.set_aspect('equal')
    ax.set_xlim(min(xs) - 3, max(xs) + 3)
    ax.set_ylim(min(ys) - 3, max(ys) + 3)
    ax.set_title('Patrol points on the map (blue = visiting order)')
    out = os.path.expanduser(args.out)
    fig.savefig(out, dpi=150, bbox_inches='tight')
    print('Picture saved to', out)


if __name__ == '__main__':
    main()
