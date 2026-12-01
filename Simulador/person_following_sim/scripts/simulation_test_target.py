#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState


class SimulationTestTarget(object):
    """Move a synthetic pair of legs to exercise the perception pipeline."""

    def __init__(self):
        self.positions = (0.0, 0.25, 0.0, -0.25)
        self.position_index = 0
        self.set_model_state = rospy.ServiceProxy(
            '/gazebo/set_model_state', SetModelState)
        rospy.wait_for_service('/gazebo/set_model_state', timeout=60.0)
        self.move_target()
        self.timer = rospy.Timer(rospy.Duration(2.5), self.update_target)

    def update_target(self, _event):
        self.position_index = (
            self.position_index + 1) % len(self.positions)
        self.move_target()

    def move_target(self):
        state = ModelState()
        state.model_name = 'test_person_legs'
        state.reference_frame = 'world'
        state.pose.position.x = 3.5
        state.pose.position.y = self.positions[self.position_index]
        state.pose.orientation.w = 1.0
        try:
            response = self.set_model_state(state)
        except rospy.ServiceException as error:
            rospy.logerr("Could not move Gazebo test target: %s", error)
            return
        if not response.success:
            rospy.logerr(
                "Gazebo rejected test target movement: %s",
                response.status_message)
            return
        rospy.loginfo(
            "Gazebo test leg pair moved to y=%.2f m",
            state.pose.position.y)


if __name__ == '__main__':
    rospy.init_node('simulation_test_target')
    SimulationTestTarget()
    rospy.spin()
