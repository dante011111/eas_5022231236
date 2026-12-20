#!/usr/bin/env python3
"""frontier_explorer: autonomous mapping for Question 3 (runs alongside gmapping).

Idea (frontier-based exploration, Yamauchi 1997):
  frontier = free cell that touches unknown space. Drive to the best frontier through
  move_base (actionlib), let gmapping extend the map, repeat. When no valid frontier
  is left (or max_time is reached) the map is saved with map_saver.
"""
import math
import os
import subprocess
import time
from collections import deque

import actionlib
import numpy as np
import rospy
import tf
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid
from std_srvs.srv import Empty
from tf.transformations import quaternion_from_euler
from visualization_msgs.msg import Marker, MarkerArray

OCC_THRESH = 50          # >= occupied, 0..49 free, -1 unknown


# ----------------------------- pure functions (testable without ROS) -----------------------------
def frontier_mask(grid):
    """True where a free cell has a 4-neighbour that is unknown."""
    free = (grid >= 0) & (grid < OCC_THRESH)
    unk = grid < 0
    near_unknown = np.zeros_like(unk)
    near_unknown[1:, :] |= unk[:-1, :]
    near_unknown[:-1, :] |= unk[1:, :]
    near_unknown[:, 1:] |= unk[:, :-1]
    near_unknown[:, :-1] |= unk[:, 1:]
    return free & near_unknown


def cluster_cells(mask, min_size):
    """8-connected clusters of True cells, dropping clusters smaller than min_size."""
    rows, cols = np.nonzero(mask)
    remaining = set(zip(rows.tolist(), cols.tolist()))
    clusters = []
    while remaining:
        seed = remaining.pop()
        comp, queue = [seed], deque([seed])
        while queue:
            r, c = queue.popleft()
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    n = (r + dr, c + dc)
                    if n in remaining:
                        remaining.remove(n)
                        comp.append(n)
                        queue.append(n)
        if len(comp) >= min_size:
            clusters.append(comp)
    return clusters


def has_clearance(grid, r, c, rad):
    """No occupied cell within `rad` cells (keeps goals away from walls)."""
    r0, r1 = max(r - rad, 0), min(r + rad + 1, grid.shape[0])
    c0, c1 = max(c - rad, 0), min(c + rad + 1, grid.shape[1])
    return not np.any(grid[r0:r1, c0:c1] >= OCC_THRESH)


def cluster_target(grid, cells, clearance_cells):
    """Cell of the cluster closest to its centroid that also has wall clearance."""
    arr = np.array(cells)
    centroid = arr.mean(axis=0)
    order = np.argsort(np.hypot(arr[:, 0] - centroid[0], arr[:, 1] - centroid[1]))
    # try the full clearance first, then a relaxed one (narrow doorways)
    for rad in (clearance_cells, max(clearance_cells // 2, 1)):
        for k in order:
            r, c = int(arr[k, 0]), int(arr[k, 1])
            if has_clearance(grid, r, c, rad):
                return r, c
    return None


# ----------------------------------------- ROS node -----------------------------------------
class FrontierExplorer:
    def __init__(self):
        self.min_size = rospy.get_param('~min_frontier_size', 8)          # cells
        self.clearance = rospy.get_param('~clearance', 0.20)               # m
        self.goal_timeout = rospy.get_param('~goal_timeout', 90.0)         # s
        self.blacklist_radius = rospy.get_param('~blacklist_radius', 0.5)  # m
        self.max_time = rospy.get_param('~max_time', 900.0)                # s of exploring
        self.empty_limit = rospy.get_param('~no_frontier_limit', 3)
        self.size_weight = rospy.get_param('~size_weight', 1.0)
        self.return_home = rospy.get_param('~return_home', True)
        self.map_path = os.path.expanduser(rospy.get_param('~map_save_path', '~/map'))
        self.base_frame = rospy.get_param('~base_frame', 'base_footprint')
        self.check_period = rospy.get_param('~replan_check_period', 2.0)   # s, 0 = off
        self.retry_passes = rospy.get_param('~retry_passes', 2)            # extra passes after giving up
        self.n_reached = 0
        self.n_failed = 0
        self.last_stats = {}

        self.grid_msg = None
        self.blacklist = []          # [x, y]
        self.visits = []             # [x, y, count]
        rospy.Subscriber('/map', OccupancyGrid, self.map_cb, queue_size=1)
        self.marker_pub = rospy.Publisher('/frontier_markers', MarkerArray, queue_size=1)
        self.listener = tf.TransformListener()
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)

    def map_cb(self, msg):
        self.grid_msg = msg

    def robot_xy(self):
        try:
            self.listener.waitForTransform('map', self.base_frame, rospy.Time(0), rospy.Duration(3.0))
            (x, y, _), _q = self.listener.lookupTransform('map', self.base_frame, rospy.Time(0))
            return x, y
        except (tf.Exception, tf.LookupException, tf.ConnectivityException):
            return None

    def near_any(self, x, y, pts, radius):
        return any(math.hypot(x - p[0], y - p[1]) < radius for p in pts)

    def pick_frontier(self, rx, ry):
        msg = self.grid_msg
        info = msg.info
        grid = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        clusters = cluster_cells(frontier_mask(grid), self.min_size)
        clearance_cells = max(int(round(self.clearance / info.resolution)), 1)
        best, best_score, markers = None, float('inf'), MarkerArray()
        n_noclear = n_black = 0
        for i, cells in enumerate(clusters):
            tgt = cluster_target(grid, cells, clearance_cells)
            if tgt is None:
                n_noclear += 1
                continue
            gx = info.origin.position.x + (tgt[1] + 0.5) * info.resolution
            gy = info.origin.position.y + (tgt[0] + 0.5) * info.resolution
            if self.near_any(gx, gy, self.blacklist, self.blacklist_radius):
                n_black += 1
                continue
            dist = math.hypot(gx - rx, gy - ry)
            size_m = len(cells) * info.resolution
            score = dist - self.size_weight * size_m       # near and large frontiers first
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = rospy.Time.now()
            m.ns, m.id, m.type, m.action = 'frontier', i, Marker.SPHERE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.orientation.w = gx, gy, 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.2
            m.color.r, m.color.g, m.color.a = 1.0, 0.5, 1.0
            markers.markers.append(m)
            if score < best_score:
                best, best_score = (gx, gy, len(cells)), score
        self.marker_pub.publish(markers)
        self.last_stats = {'clusters': len(clusters), 'no_clearance': n_noclear, 'blacklisted': n_black}
        return best

    def target_still_frontier(self, gx, gy, win=5):
        """False once the unknown area next to the goal has been revealed (e.g. seen from afar)."""
        msg = self.grid_msg
        info = msg.info
        grid = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        c = int((gx - info.origin.position.x) / info.resolution)
        r = int((gy - info.origin.position.y) / info.resolution)
        r0, r1 = max(r - win, 0), min(r + win + 1, info.height)
        c0, c1 = max(c - win, 0), min(c + win + 1, info.width)
        return bool(frontier_mask(grid)[r0:r1, c0:c1].any())

    def go_to(self, gx, gy, rx, ry, check_frontier=True):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = gx
        goal.target_pose.pose.position.y = gy
        q = quaternion_from_euler(0, 0, math.atan2(gy - ry, gx - rx))
        (goal.target_pose.pose.orientation.x, goal.target_pose.pose.orientation.y,
         goal.target_pose.pose.orientation.z, goal.target_pose.pose.orientation.w) = q
        self.client.send_goal(goal)
        t0 = last_check = time.time()
        rate = rospy.Rate(5)
        failed = (GoalStatus.ABORTED, GoalStatus.REJECTED, GoalStatus.PREEMPTED,
                  GoalStatus.RECALLED, GoalStatus.LOST)
        while not rospy.is_shutdown():
            state = self.client.get_state()
            if state == GoalStatus.SUCCEEDED:
                return True
            if state in failed:
                return False
            now = time.time()
            if now - t0 > self.goal_timeout:
                self.client.cancel_goal()
                self.client.wait_for_result(rospy.Duration(3.0))
                return False
            # speed-up: stop early when the frontier was already revealed while driving
            if check_frontier and self.check_period > 0 and now - last_check > self.check_period:
                last_check = now
                if not self.target_still_frontier(gx, gy):
                    rospy.loginfo('Frontier already explored on the way, choosing a new one.')
                    self.client.cancel_goal()
                    self.client.wait_for_result(rospy.Duration(2.0))
                    return True
            rate.sleep()
        return False

    def register_visit(self, gx, gy):
        """A frontier we reached but that keeps coming back gets blacklisted after 2 visits."""
        for v in self.visits:
            if math.hypot(gx - v[0], gy - v[1]) < 0.4:
                v[2] += 1
                if v[2] >= 2:
                    self.blacklist.append([gx, gy])
                return
        self.visits.append([gx, gy, 1])

    def save_map(self):
        os.makedirs(os.path.dirname(self.map_path) or '.', exist_ok=True)
        rospy.loginfo('Saving map to %s(.pgm/.yaml)', self.map_path)
        subprocess.call(['rosrun', 'map_server', 'map_saver', '-f', self.map_path])

    def run(self):
        rospy.loginfo('Waiting for /map and move_base ...')
        while self.grid_msg is None and not rospy.is_shutdown():
            rospy.sleep(0.5)
        if not self.client.wait_for_server(rospy.Duration(60.0)):
            rospy.logfatal('move_base action server not available after 60 s. '
                           'Check the move_base terminal output for errors. Exiting.')
            return
        start = None
        while start is None and not rospy.is_shutdown():
            start = self.robot_xy()
        t0, empty = time.time(), 0
        rospy.loginfo('Autonomous exploration started.')
        while not rospy.is_shutdown() and time.time() - t0 < self.max_time:
            pos = self.robot_xy()
            if pos is None:
                continue
            target = self.pick_frontier(*pos)
            if target is None:
                empty += 1
                rospy.loginfo('No valid frontier (%d/%d): %d big clusters, %d without wall clearance, %d blacklisted',
                              empty, self.empty_limit, self.last_stats.get('clusters', 0),
                              self.last_stats.get('no_clearance', 0), self.last_stats.get('blacklisted', 0))
                if empty >= self.empty_limit:
                    if self.blacklist and self.retry_passes > 0:
                        # give failed frontiers another chance with clean costmaps
                        self.retry_passes -= 1
                        rospy.logwarn('Retrying %d blacklisted goals (clearing costmaps). Passes left: %d',
                                      len(self.blacklist), self.retry_passes)
                        self.blacklist, self.visits, empty = [], [], 0
                        try:
                            rospy.ServiceProxy('/move_base/clear_costmaps', Empty)()
                        except rospy.ServiceException:
                            pass
                        continue
                    break
                rospy.sleep(2.0)
                continue
            empty = 0
            gx, gy, size = target
            rospy.loginfo('Frontier goal (%.2f, %.2f), %d cells', gx, gy, size)
            if self.go_to(gx, gy, *pos):
                self.n_reached += 1
                self.register_visit(gx, gy)
            else:
                self.n_failed += 1
                rospy.logwarn('Goal failed, blacklisting (%.2f, %.2f)', gx, gy)
                self.blacklist.append([gx, gy])
        reason = 'no frontiers left' if empty >= self.empty_limit else 'time limit / shutdown'
        rospy.loginfo('Exploration finished (%s) after %.0f s. Goals reached: %d, failed: %d',
                      reason, time.time() - t0, self.n_reached, self.n_failed)
        self.save_map()
        if self.return_home and not rospy.is_shutdown() and start is not None:
            pos = self.robot_xy() or start
            rospy.loginfo('Returning to the start point.')
            self.go_to(start[0], start[1], *pos, check_frontier=False)
        rospy.loginfo('AUTONOMOUS MAPPING DONE. You can stop the bag recording now (Ctrl+C).')


if __name__ == '__main__':
    rospy.init_node('frontier_explorer')
    FrontierExplorer().run()
