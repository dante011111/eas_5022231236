#!/usr/bin/env python3
"""path_metrics: publishes the AMCL path (/robot_path) and patrol-point markers
(/patrol_markers) for RViz, and prints mission metrics on shutdown."""
import math
import os
import rospy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker, MarkerArray
from eas_5022231236.msg import ObstacleStatus


class PathMetrics:
    def __init__(self):
        self.path = Path()
        self.path.header.frame_id = 'map'
        self.path_pub = rospy.Publisher('/robot_path', Path, queue_size=1)
        self.marker_pub = rospy.Publisher('/patrol_markers', MarkerArray, queue_size=1)
        self.odom_len = 0.0
        self.last_odom = None
        self.amcl_len = 0.0
        self.last_amcl = None
        self.t_first = None
        self.t_last = None
        self.min_obs = float('inf')
        self.log_dir = os.path.expanduser(rospy.get_param('~log_dir', '~/eas_logs'))
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.amcl_cb, queue_size=10)
        rospy.Subscriber('/odom', Odometry, self.odom_cb, queue_size=10)
        rospy.Subscriber('/obstacle_status', ObstacleStatus, self.obs_cb, queue_size=10)
        rospy.Timer(rospy.Duration(1.0), self.publish_markers)
        rospy.on_shutdown(self.summary)

    def amcl_cb(self, msg):
        p = msg.pose.pose.position
        if self.last_amcl is not None:
            self.amcl_len += math.hypot(p.x - self.last_amcl[0], p.y - self.last_amcl[1])
        self.last_amcl = (p.x, p.y)
        if self.t_first is None:
            self.t_first = msg.header.stamp.to_sec()
        self.t_last = msg.header.stamp.to_sec()
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = msg.pose.pose
        self.path.poses.append(ps)
        self.path.header.stamp = msg.header.stamp
        self.path_pub.publish(self.path)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        if self.last_odom is not None:
            self.odom_len += math.hypot(p.x - self.last_odom[0], p.y - self.last_odom[1])
        self.last_odom = (p.x, p.y)

    def obs_cb(self, msg):
        self.min_obs = min(self.min_obs, msg.distance)

    def publish_markers(self, _evt):
        pts = rospy.get_param('/mission_manager/patrol_points', [])
        ma = MarkerArray()
        for i, p in enumerate(pts):
            for kind, off in ((Marker.SPHERE, 0), (Marker.TEXT_VIEW_FACING, 1)):
                m = Marker()
                m.header.frame_id = 'map'
                m.header.stamp = rospy.Time.now()
                m.ns = 'patrol'
                m.id = 2 * i + off
                m.type = kind
                m.action = Marker.ADD
                m.pose.position.x = float(p['x'])
                m.pose.position.y = float(p['y'])
                m.pose.position.z = 0.1 if kind == Marker.SPHERE else 0.5
                m.pose.orientation.w = 1.0
                if kind == Marker.SPHERE:
                    m.scale.x = m.scale.y = m.scale.z = 0.25
                    m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.8, 0.2, 1.0
                else:
                    m.scale.z = 0.3
                    m.text = '%s (%s)' % (p.get('name', i + 1), p.get('room', ''))
                    m.color.r = m.color.g = m.color.b = m.color.a = 1.0
                ma.markers.append(m)
        self.marker_pub.publish(ma)

    def summary(self):
        dur = (self.t_last - self.t_first) if self.t_first is not None else 0.0
        text = ('=== MISSION METRICS ===\n'
                'Duration (sim time)  : %.1f s\n'
                'Path length /odom    : %.2f m\n'
                'Path length /amcl    : %.2f m\n'
                'Closest obstacle     : %s m\n' %
                (dur, self.odom_len, self.amcl_len,
                 '%.2f' % self.min_obs if self.min_obs != float('inf') else 'n/a'))
        print(text)
        try:
            os.makedirs(self.log_dir, exist_ok=True)
            with open(os.path.join(self.log_dir, 'metrics.txt'), 'w') as f:
                f.write(text)
        except OSError:
            pass


if __name__ == '__main__':
    rospy.init_node('path_metrics')
    PathMetrics()
    rospy.spin()
