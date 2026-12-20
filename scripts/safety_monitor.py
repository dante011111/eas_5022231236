#!/usr/bin/env python3
"""safety_monitor: subscribes /scan, publishes nearest obstacle on /obstacle_status."""
import math
import rospy
from sensor_msgs.msg import LaserScan
from eas_5022231236.msg import ObstacleStatus


class SafetyMonitor:
    def __init__(self):
        self.warn_dist = rospy.get_param('~warn_distance', 0.50)     # m
        self.danger_dist = rospy.get_param('~danger_distance', 0.25)  # m
        self.pub = rospy.Publisher('/obstacle_status', ObstacleStatus, queue_size=10)
        rospy.Subscriber('/scan', LaserScan, self.scan_cb, queue_size=1)
        self.last_level = None
        rospy.loginfo('safety_monitor ready (warn=%.2f m, danger=%.2f m)',
                      self.warn_dist, self.danger_dist)

    def scan_cb(self, scan):
        best_r, best_i = float('inf'), -1
        for i, r in enumerate(scan.ranges):
            if math.isinf(r) or math.isnan(r):
                continue
            if r < scan.range_min or r > scan.range_max:
                continue
            if r < best_r:
                best_r, best_i = r, i

        msg = ObstacleStatus()
        msg.header = scan.header
        if best_i < 0:                       # nothing in range
            msg.distance = scan.range_max
            msg.angle = 0.0
            msg.level = ObstacleStatus.CLEAR
        else:
            ang = scan.angle_min + best_i * scan.angle_increment
            msg.distance = best_r
            msg.angle = math.atan2(math.sin(ang), math.cos(ang))   # wrap to [-pi, pi]
            if best_r < self.danger_dist:
                msg.level = ObstacleStatus.DANGER
            elif best_r < self.warn_dist:
                msg.level = ObstacleStatus.WARNING
            else:
                msg.level = ObstacleStatus.CLEAR

        if msg.level != self.last_level:     # log only on change
            names = {0: 'CLEAR', 1: 'WARNING', 2: 'DANGER'}
            rospy.loginfo('Obstacle level -> %s (%.2f m @ %.0f deg)',
                          names[msg.level], msg.distance, math.degrees(msg.angle))
            self.last_level = msg.level
        self.pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('safety_monitor')
    SafetyMonitor()
    rospy.spin()
