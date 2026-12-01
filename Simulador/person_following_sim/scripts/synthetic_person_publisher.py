#!/usr/bin/env python2
# -*- coding: utf-8 -*-
from __future__ import division

import rospy
from geometry_msgs.msg import Point
from people_msgs.msg import PositionMeasurement
from people_msgs.msg import PositionMeasurementArray


class SyntheticPersonPublisher(object):
    """Publishes a valid people_tracker_measurements stream for pipeline tests."""

    def __init__(self):
        self.tracking_frame = rospy.get_param(
            '~tracking_frame', 'robot_odom')
        self.x = float(rospy.get_param('~x', 2.0))
        self.y = float(rospy.get_param('~y', 0.0))
        self.object_id = rospy.get_param(
            '~object_id', 'synthetic-person-1')
        self.move = rospy.get_param('~move', True)
        self.move_amplitude = float(rospy.get_param('~move_amplitude', 0.35))
        self.move_period = float(rospy.get_param('~move_period', 2.0))
        self.started_at = rospy.Time.now()
        self.publisher = rospy.Publisher(
            '/people_tracker_measurements',
            PositionMeasurementArray,
            queue_size=1)
        self.timer = rospy.Timer(
            rospy.Duration(0.1),
            self.publish_measurement)

    def publish_measurement(self, _event):
        x = self.x
        y = self.y
        if self.move:
            elapsed = (rospy.Time.now() - self.started_at).to_sec()
            phase = (elapsed // self.move_period) % 2
            y = self.y + (self.move_amplitude if phase == 0
                          else -self.move_amplitude)

        measurement = PositionMeasurement()
        measurement.header.stamp = rospy.Time(0)
        measurement.header.frame_id = self.tracking_frame
        measurement.name = 'synthetic_person_test'
        measurement.object_id = self.object_id
        measurement.pos = Point(x, y, 0.0)
        measurement.reliability = 1.0
        measurement.initialization = 1

        message = PositionMeasurementArray()
        message.header.stamp = measurement.header.stamp
        message.header.frame_id = self.tracking_frame
        message.people = [measurement]
        message.cooccurrence = [1.0]
        self.publisher.publish(message)


if __name__ == '__main__':
    rospy.init_node('synthetic_person_publisher')
    SyntheticPersonPublisher()
    rospy.spin()
