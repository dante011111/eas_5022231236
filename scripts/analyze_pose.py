#!/usr/bin/env python3
"""Question 5: quaternion -> yaw, comparison /odom vs /amcl_pose, trajectory plot on map.

Usage (ROS sourced):
  rosrun eas_5022231236 analyze_pose.py --bag ~/catkin_ws/src/eas_5022231236/bags/mission.bag \
      --map ~/catkin_ws/src/eas_5022231236/maps/map.yaml --out ~/eas_q5 [--align] [--samples 5]
"""
import argparse
import csv
import math
import os

import numpy as np


def yaw_manual(x, y, z, w):
    """yaw = atan2(2(wz + xy), 1 - 2(y^2 + z^2))  (rotation matrix: R21 / R11)."""
    return np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def read_bag(bag_path, topic):
    """Return array [t, x, y, qx, qy, qz, qw] (works for Odometry and PoseWithCovarianceStamped)."""
    import rosbag
    rows = []
    with rosbag.Bag(bag_path) as bag:
        for _, msg, t in bag.read_messages(topics=[topic]):
            p = msg.pose.pose
            stamp = msg.header.stamp.to_sec() or t.to_sec()
            rows.append((stamp, p.position.x, p.position.y,
                         p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))
    if not rows:
        raise SystemExit('No messages on %s in %s' % (topic, bag_path))
    return np.array(rows)


def nearest(times, t):
    return int(np.argmin(np.abs(times - t)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--map', required=True, help='map.yaml')
    ap.add_argument('--out', default='eas_q5')
    ap.add_argument('--samples', type=int, default=5, help='number of /odom samples for the table (>=3)')
    ap.add_argument('--arrow-step', type=int, default=0, help='draw a heading arrow every N samples (0 = auto)')
    ap.add_argument('--align', action='store_true',
                    help='rigidly align /odom to the first /amcl_pose (use if odom did not start at the map origin)')
    args = ap.parse_args()
    os.makedirs(os.path.expanduser(args.out), exist_ok=True)
    out = os.path.expanduser(args.out)

    odom = read_bag(os.path.expanduser(args.bag), '/odom')
    amcl = read_bag(os.path.expanduser(args.bag), '/amcl_pose')

    yaw_odom = yaw_manual(odom[:, 3], odom[:, 4], odom[:, 5], odom[:, 6])
    yaw_amcl = yaw_manual(amcl[:, 3], amcl[:, 4], amcl[:, 5], amcl[:, 6])

    # ---------- (a) manual formula vs tf.transformations on /odom samples ----------
    from tf.transformations import euler_from_quaternion
    yaw_tf_all = np.array([euler_from_quaternion(q)[2] for q in odom[:, 3:7]])
    max_err = float(np.max(np.abs(wrap(yaw_odom - yaw_tf_all))))

    idx = np.unique(np.linspace(0, len(odom) - 1, max(args.samples, 3)).astype(int))
    rows = []
    for i in idx:
        j = nearest(amcl[:, 0], odom[i, 0])
        rows.append({
            't_s': round(odom[i, 0] - odom[0, 0], 2),
            'qx': round(odom[i, 3], 4), 'qy': round(odom[i, 4], 4),
            'qz': round(odom[i, 5], 4), 'qw': round(odom[i, 6], 4),
            'yaw_manual_rad': round(float(yaw_odom[i]), 5),
            'yaw_tf_rad': round(float(yaw_tf_all[i]), 5),
            'abs_err_rad': float('%.2e' % abs(wrap(yaw_odom[i] - yaw_tf_all[i]))),
            'yaw_odom_deg': round(math.degrees(yaw_odom[i]), 2),
            'yaw_amcl_deg': round(math.degrees(yaw_amcl[j]), 2),
            'diff_odom_amcl_deg': round(math.degrees(wrap(yaw_odom[i] - yaw_amcl[j])), 2),
        })
    cols = list(rows[0].keys())
    with open(os.path.join(out, 'yaw_table.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        w.writerows(rows)
    print('\n| ' + ' | '.join(cols) + ' |')
    print('|' + '---|' * len(cols))
    for r in rows:
        print('| ' + ' | '.join(str(r[c]) for c in cols) + ' |')
    print('\nMax |manual - tf| over ALL %d /odom messages: %.2e rad' % (len(odom), max_err))

    # ---------- optional alignment of odom to the map frame ----------
    ox, oy, oyaw = odom[:, 1].copy(), odom[:, 2].copy(), yaw_odom.copy()
    if args.align:
        k = nearest(odom[:, 0], amcl[0, 0])
        dth = float(wrap(yaw_amcl[0] - yaw_odom[k]))
        c, s = math.cos(dth), math.sin(dth)
        tx = amcl[0, 1] - (c * odom[k, 1] - s * odom[k, 2])
        ty = amcl[0, 2] - (s * odom[k, 1] + c * odom[k, 2])
        ox = c * odom[:, 1] - s * odom[:, 2] + tx
        oy = s * odom[:, 1] + c * odom[:, 2] + ty
        oyaw = wrap(yaw_odom + dth)
        print('Odom aligned to first AMCL pose (dtheta=%.2f deg)' % math.degrees(dth))

    # ---------- drift statistics (odom vs amcl at matching times) ----------
    d = []
    for j in range(len(amcl)):
        i = nearest(odom[:, 0], amcl[j, 0])
        d.append(math.hypot(ox[i] - amcl[j, 1], oy[i] - amcl[j, 2]))
    d = np.array(d)
    stats = ('Position difference odom vs AMCL: RMS=%.3f m, max=%.3f m, final=%.3f m\n'
             'Path length odom=%.2f m, amcl=%.2f m' %
             (math.sqrt(np.mean(d ** 2)), d.max(), d[-1],
              np.sum(np.hypot(np.diff(ox), np.diff(oy))),
              np.sum(np.hypot(np.diff(amcl[:, 1]), np.diff(amcl[:, 2])))))
    print(stats)
    with open(os.path.join(out, 'drift_stats.txt'), 'w') as f:
        f.write(stats + '\n')

    # ---------- (b) trajectory plot over the map ----------
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import yaml
    from PIL import Image

    mp = os.path.expanduser(args.map)
    with open(mp) as f:
        meta = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(os.path.dirname(mp), meta['image'])))
    res = meta['resolution']
    ox0, oy0 = meta['origin'][0], meta['origin'][1]
    h, wd = img.shape[:2]
    extent = [ox0, ox0 + wd * res, oy0, oy0 + h * res]

    fig, ax = plt.subplots(figsize=(9, 8))
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=extent, origin='upper')
    ax.plot(ox, oy, '-', color='tab:blue', lw=1.6, label='/odom' + (' (aligned)' if args.align else ''))
    ax.plot(amcl[:, 1], amcl[:, 2], '-', color='tab:red', lw=1.6, label='/amcl_pose')

    L = 0.35  # arrow length in metres
    step_o = args.arrow_step or max(len(ox) // 25, 1)
    step_a = args.arrow_step or max(len(amcl) // 25, 1)
    ax.quiver(ox[::step_o], oy[::step_o], L * np.cos(oyaw[::step_o]), L * np.sin(oyaw[::step_o]),
              angles='xy', scale_units='xy', scale=1, color='tab:blue', width=0.003)
    ax.quiver(amcl[::step_a, 1], amcl[::step_a, 2],
              L * np.cos(yaw_amcl[::step_a]), L * np.sin(yaw_amcl[::step_a]),
              angles='xy', scale_units='xy', scale=1, color='tab:red', width=0.003)
    ax.plot(amcl[0, 1], amcl[0, 2], 'g^', ms=11, label='start')
    ax.plot(amcl[-1, 1], amcl[-1, 2], 'ks', ms=9, label='end (AMCL)')
    ax.set_xlabel('x [m] (map frame)')
    ax.set_ylabel('y [m] (map frame)')
    ax.set_title('Robot trajectory: /odom vs /amcl_pose (arrows = yaw θ)')
    ax.legend(loc='upper right')
    ax.set_aspect('equal')
    # zoom to the trajectory with a margin
    allx = np.concatenate([ox, amcl[:, 1]])
    ally = np.concatenate([oy, amcl[:, 2]])
    m = 1.5
    ax.set_xlim(allx.min() - m, allx.max() + m)
    ax.set_ylim(ally.min() - m, ally.max() + m)
    fig.tight_layout()
    png = os.path.join(out, 'trajectory_odom_vs_amcl.png')
    fig.savefig(png, dpi=200)
    print('Saved:', png, ' and yaw_table.csv, drift_stats.txt in', out)


if __name__ == '__main__':
    main()
