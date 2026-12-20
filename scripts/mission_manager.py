#!/usr/bin/env python3
"""mission_manager: runs the patrol sequence through move_base (actionlib).

Patrol points come from the parameter server (config/patrol_points.yaml) or from
the /start_patrol service. Nothing is hard-coded.
"""
import csv
import math
import os
import threading
import time

import actionlib
import rospy
import tf
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import String
from tf.transformations import quaternion_from_euler

from eas_5022231236.msg import ObstacleStatus
from eas_5022231236.srv import StartPatrol, StartPatrolResponse

STATE_NAMES = {
    GoalStatus.PENDING: 'PENDING', GoalStatus.ACTIVE: 'ACTIVE',
    GoalStatus.PREEMPTED: 'PREEMPTED', GoalStatus.SUCCEEDED: 'SUCCEEDED',
    GoalStatus.ABORTED: 'ABORTED', GoalStatus.REJECTED: 'REJECTED',
    GoalStatus.RECALLED: 'RECALLED', GoalStatus.LOST: 'LOST',
}


class MissionManager:
    def __init__(self):
        self.frame = rospy.get_param('~frame_id', 'map')
        self.timeout = rospy.get_param('~goal_timeout', 150.0)
        self.autostart = rospy.get_param('~autostart', True)
        self.start_delay = rospy.get_param('~start_delay', 8.0)
        self.init_pose = rospy.get_param('~initial_pose', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
        self.home = rospy.get_param('~home', self.init_pose)
        self.points = rospy.get_param('~patrol_points', [])
        self.log_dir = os.path.expanduser(rospy.get_param('~log_dir', '~/eas_logs'))
        # Smoothness: a patrol point counts as visited when the robot is within this radius,
        # and the next goal is sent without stopping. 0 = strict (stop on every point). HOME is always strict.
        self.soft_radius = float(rospy.get_param('~intermediate_radius', 0.0))
        self.listener = tf.TransformListener()

        self.status_pub = rospy.Publisher('/mission_status', String, queue_size=10, latch=True)
        self.init_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped,
                                        queue_size=1, latch=True)
        rospy.Subscriber('/obstacle_status', ObstacleStatus, self.obstacle_cb, queue_size=5)
        self.leg_min_obs = float('inf')

        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.running = False
        self.lock = threading.Lock()
        rospy.Service('/start_patrol', StartPatrol, self.start_patrol_srv)

    # ---------- helpers ----------
    def obstacle_cb(self, msg):
        self.leg_min_obs = min(self.leg_min_obs, msg.distance)

    def say(self, text):
        rospy.loginfo(text)
        self.status_pub.publish(String(data=text))

    def make_goal(self, p, yaw):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.frame
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = float(p['x'])
        goal.target_pose.pose.position.y = float(p['y'])
        q = quaternion_from_euler(0.0, 0.0, float(yaw))
        (goal.target_pose.pose.orientation.x, goal.target_pose.pose.orientation.y,
         goal.target_pose.pose.orientation.z, goal.target_pose.pose.orientation.w) = q
        return goal

    def leg_yaw(self, sequence, i):
        """yaw: number = use it; 'auto' or missing = face the NEXT point, so the robot arrives already
        pointing along the next leg and does not have to spin in place."""
        p = sequence[i][2]
        yaw = p.get('yaw', 'auto')
        if yaw not in ('auto', None, ''):
            return float(yaw)
        if i + 1 < len(sequence):
            n = sequence[i + 1][2]
            return math.atan2(float(n['y']) - float(p['y']), float(n['x']) - float(p['x']))
        if i > 0:                                   # last point: keep the heading of the last leg
            q = sequence[i - 1][2]
            return math.atan2(float(p['y']) - float(q['y']), float(p['x']) - float(q['x']))
        return 0.0

    def robot_xy(self):
        try:
            (x, y, _), _q = self.listener.lookupTransform('map', 'base_footprint', rospy.Time(0))
            return x, y
        except (tf.Exception, tf.LookupException, tf.ConnectivityException):
            return None

    def wait_goal(self, gx, gy, soft_radius):
        """Wait for the goal result; with soft_radius > 0 finish as soon as the robot is close enough."""
        finished = (GoalStatus.SUCCEEDED, GoalStatus.ABORTED, GoalStatus.REJECTED,
                    GoalStatus.PREEMPTED, GoalStatus.RECALLED, GoalStatus.LOST)
        t0 = time.time()
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            state = self.client.get_state()
            if state in finished:
                return STATE_NAMES.get(state, 'UNKNOWN')
            if time.time() - t0 > self.timeout:
                self.client.cancel_goal()
                self.client.wait_for_result(rospy.Duration(3.0))
                return 'TIMEOUT'
            if soft_radius > 0.0:
                pos = self.robot_xy()
                if pos is not None and math.hypot(pos[0] - gx, pos[1] - gy) < soft_radius:
                    return 'SUCCEEDED'              # the next send_goal() replaces this goal
            rate.sleep()
        return 'SHUTDOWN'

    def set_initial_pose(self):
        """Publish the initial pose to AMCL (retry up to 4x until /amcl_pose appears)."""
        t0 = time.time()
        while self.init_pub.get_num_connections() == 0 and time.time() - t0 < 60 \
                and not rospy.is_shutdown():
            self.say('Waiting for AMCL to listen on /initialpose ...')
            rospy.sleep(1.0)
        for attempt in range(1, 5):
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = self.frame
            msg.header.stamp = rospy.Time.now()
            msg.pose.pose.position.x = float(self.init_pose['x'])
            msg.pose.pose.position.y = float(self.init_pose['y'])
            q = quaternion_from_euler(0.0, 0.0, float(self.init_pose.get('yaw', 0.0)))
            (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
             msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = q
            msg.pose.covariance[0] = 0.25
            msg.pose.covariance[7] = 0.25
            msg.pose.covariance[35] = 0.0685
            self.init_pub.publish(msg)
            self.say('Initial pose sent to AMCL (try %d): %s' % (attempt, str(self.init_pose)))
            try:
                rospy.wait_for_message('/amcl_pose', PoseWithCovarianceStamped, timeout=6.0)
                self.say('AMCL localised.')
                return True
            except rospy.ROSException:
                rospy.logwarn('No /amcl_pose yet.')
        rospy.logwarn('AMCL gave no pose. In RViz use "2D Pose Estimate" on the robot.')
        return False

    # ---------- mission ----------
    def run_mission(self, points):
        sequence = [(p.get('name', 'P%d' % (i + 1)), p.get('room', '-'), p)
                    for i, p in enumerate(points)]
        sequence.append(('HOME', 'Start point', self.home))
        results = []
        t_mission = time.time()
        for idx, (name, room, p) in enumerate(sequence, 1):
            if rospy.is_shutdown():
                break
            self.say('Going to %s (%d/%d): x=%.2f y=%.2f' %
                     (name, idx, len(sequence), float(p['x']), float(p['y'])))
            self.leg_min_obs = float('inf')
            t0 = time.time()
            yaw = self.leg_yaw(sequence, idx - 1)
            self.client.send_goal(self.make_goal(p, yaw))
            soft = self.soft_radius if name != 'HOME' else 0.0
            state = self.wait_goal(float(p['x']), float(p['y']), soft)
            reached = (state == 'SUCCEEDED')
            results.append({
                'no': idx, 'name': name, 'room': room,
                'x': float(p['x']), 'y': float(p['y']),
                'status': state, 'reached': 'YES' if reached else 'NO',
                'time_s': round(time.time() - t0, 1),
                'min_obstacle_m': (round(self.leg_min_obs, 2)
                                   if self.leg_min_obs != float('inf') else ''),
            })
            self.say('%s -> %s' % (name, state))

        self.print_and_save(results, time.time() - t_mission)
        self.say('MISSION COMPLETE (%d/%d goals reached)' %
                 (sum(r['reached'] == 'YES' for r in results), len(results)))

    def print_and_save(self, results, total):
        cols = ['no', 'name', 'room', 'x', 'y', 'status', 'reached', 'time_s', 'min_obstacle_m']
        lines = ['\n=== MISSION RESULT ===',
                 ' | '.join('%-14s' % c for c in cols)]
        for r in results:
            lines.append(' | '.join('%-14s' % r[c] for c in cols))
        lines.append('Total wall time: %.1f s' % total)
        rospy.loginfo('\n'.join(lines))
        try:
            os.makedirs(self.log_dir, exist_ok=True)
            path = os.path.join(self.log_dir, 'mission_result_%s.csv' % time.strftime('%Y%m%d_%H%M%S'))
            with open(path, 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=cols)
                w.writeheader()
                w.writerows(results)
            rospy.loginfo('Result table saved to %s', path)
        except OSError as e:
            rospy.logwarn('Could not save result table: %s', e)

    def _thread(self, points):
        try:
            self.run_mission(points)
        finally:
            with self.lock:
                self.running = False

    def start(self, points):
        with self.lock:
            if self.running:
                return False, 'Mission already running'
            if not points:
                return False, 'No patrol points available'
            self.running = True
        threading.Thread(target=self._thread, args=(points,), daemon=True).start()
        return True, 'Patrol started with %d points' % len(points)

    # ---------- service ----------
    def start_patrol_srv(self, req):
        if req.points:
            pts = [{'name': 'S%d' % (i + 1), 'room': 'from service',
                    'x': p.x, 'y': p.y, 'yaw': p.theta} for i, p in enumerate(req.points)]
        else:
            pts = self.points            # fall back to the YAML points
        ok, text = self.start(pts)
        return StartPatrolResponse(success=ok, message=text)

    def spin(self):
        # AMCL must get its pose FIRST: move_base cannot start until the TF map->base_footprint exists.
        self.set_initial_pose()
        self.say('Waiting for move_base action server...')
        if not self.client.wait_for_server(rospy.Duration(120.0)):
            rospy.logerr('move_base not available, aborting')
            return
        if self.autostart:
            rospy.sleep(self.start_delay)
            ok, text = self.start(self.points)
            self.say(text if ok else 'Autostart failed: ' + text)
        else:
            self.say('Ready. Call: rosservice call /start_patrol "points: []"')
        rospy.spin()


if __name__ == '__main__':
    rospy.init_node('mission_manager')
    MissionManager().spin()
