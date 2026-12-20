#!/usr/bin/env python3
"""Generates block_diagram.png (Sense-Think-Act) for the Question 1 report chapter.
Run: python3 make_block_diagram.py"""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

blocks = [
    # (title, nodes, colour)
    ('1. Sensor',      'LDS-01 LiDAR\nwheel encoders\nIMU\n(Gazebo plugins)',                 '#cfe8ff'),
    ('2. Akuisisi',    'turtlebot3_gazebo\n/scan  /odom  /imu\n/joint_states  /tf',           '#cfe8ff'),
    ('3. Persepsi',    'safety_monitor\n→ /obstacle_status\nmove_base costmap\n(obstacle layer)', '#d9f2d0'),
    ('4. Lokalisasi',  'map_server (map.yaml)\namcl → /amcl_pose\nTF map→odom',               '#d9f2d0'),
    ('5. Perencanaan', 'move_base\nglobal planner (navfn)\nlocal planner (DWA)',              '#fff1c2'),
    ('6. Keputusan',   'mission_manager\n(patrol_points.yaml,\n/start_patrol)',               '#fff1c2'),
    ('7. Kontrol',     'move_base (DWA)\n→ /cmd_vel',                                          '#ffd9d9'),
    ('8. Aktuator',    'diff_drive plugin\n(Gazebo)\nroda kiri/kanan',                         '#ffd9d9'),
]
fig, ax = plt.subplots(figsize=(15, 7))
ax.set_xlim(0, 16); ax.set_ylim(0, 8); ax.axis('off')

W, H = 3.2, 2.4
pos = [(0.5 + i * 3.8, 4.9) for i in range(4)] + [(0.5 + i * 3.8, 1.6) for i in range(4)]
# second row runs right-to-left so the flow snakes: 5 under 4, ... 8 at the left
pos = pos[:4] + [(0.5 + (7 - i) * 3.8, 1.6) for i in range(4, 8)]
for (title, nodes, col), (x, y) in zip(blocks, pos):
    ax.add_patch(FancyBboxPatch((x, y), W, H, boxstyle='round,pad=0.05', fc=col, ec='black', lw=1.3))
    ax.text(x + W / 2, y + H - 0.35, title, ha='center', va='center', fontsize=12, fontweight='bold')
    ax.text(x + W / 2, y + H / 2 - 0.25, nodes, ha='center', va='center', fontsize=9.5)

def arrow(p, q, **kw):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle='-|>', mutation_scale=18, lw=1.6, color='black', **kw))

for i in range(3):                       # row 1, left -> right
    arrow((pos[i][0] + W + 0.05, pos[i][1] + H / 2), (pos[i + 1][0] - 0.05, pos[i + 1][1] + H / 2))
arrow((pos[3][0] + W / 2, pos[3][1] - 0.05), (pos[4][0] + W / 2, pos[4][1] + H + 0.05))   # 4 -> 5
for i in range(4, 7):                    # row 2, right -> left
    arrow((pos[i][0] - 0.05, pos[i][1] + H / 2), (pos[i + 1][0] + W + 0.05, pos[i + 1][1] + H / 2))
# feedback: actuator -> sensor (robot motion changes what is sensed)
arrow((pos[7][0] + W / 2, pos[7][1] + H + 0.05), (pos[0][0] + W / 2, pos[0][1] - 0.05),
      connectionstyle='arc3,rad=0.0', linestyle='--')
ax.text(pos[0][0] + W / 2 + 0.15, 4.45, 'umpan balik: gerak robot mengubah data sensor', fontsize=9, style='italic')
ax.text(8, 7.75, 'Arsitektur Sistem Patroli TurtleBot3: Sense – Think – Act', ha='center', fontsize=15, fontweight='bold')
ax.text(8, 0.85, 'Biru = SENSE (blok 1-2)     Hijau dan kuning = THINK (blok 3-6)     Merah = ACT (blok 7-8)',
        ha='center', fontsize=11, fontweight='bold')
ax.text(8, 0.2, 'Node tambahan: path_metrics (visualisasi jalur /robot_path, marker titik patroli, metrik misi)',
        ha='center', fontsize=9.5)
fig.savefig('block_diagram.png', dpi=170, bbox_inches='tight')
