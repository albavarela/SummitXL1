#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import os
import sys
import unittest
import ast
import math
import threading

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
from Leg_detector import Detection, LectorLegDetector, PersonSelector
from geometry_msgs.msg import PointStamped
from piernas.msg import Alba
from people_msgs.msg import PositionMeasurement, PositionMeasurementArray
import rospy
from movimiento import Movimiento


def load_alba_data():
    path = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'state_machine.py')
    with open(path) as source:
        module = ast.parse(source.read(), filename=path)
    statements = [node for node in module.body
                  if (isinstance(node, ast.ClassDef) and node.name == 'AlbaData')
                  or (isinstance(node, ast.Assign)
                      and any(isinstance(target, ast.Name) and target.id == 'T_OBSOLETO'
                              or isinstance(target, ast.Name) and target.id == 'D_STOP'
                              for target in node.targets))]
    namespace = {'math': math, 'threading': threading, 'rospy': rospy}
    eval(compile(ast.Module(body=statements), path, 'exec'), namespace)
    return namespace['AlbaData']


AlbaData = load_alba_data()


def detection(fixed_x, fixed_y=0.0, base_x=None, base_y=0.0,
              person_id='person-a', reliability=0.75):
    return Detection(
        fixed_x, fixed_y,
        fixed_x if base_x is None else base_x,
        base_y, person_id, reliability)


class PersonSelectorTest(unittest.TestCase):
    def setUp(self):
        self.selector = PersonSelector()

    def test_candidate_is_acquired_after_confirmation_in_front(self):
        candidate = detection(1.0, 0.0, 1.0, 0.0)
        self.assertIsNone(self.selector.update([candidate], 0.0))
        selected = self.selector.update([candidate], 1.0)
        self.assertIsNotNone(selected)
        self.assertAlmostEqual(selected.bx, 1.0)
        self.assertIs(self.selector.target, selected)
        self.assertEqual(selected.person_id, 'person-a')
        self.assertAlmostEqual(selected.reliability, 0.75)

    def test_candidate_at_three_meters_is_acquired(self):
        candidate = detection(3.0, 0.0, 3.0, 0.0)
        self.selector.update([candidate], 0.0)
        selected = self.selector.update([candidate], 1.0)
        self.assertIsNotNone(selected)
        self.assertAlmostEqual(selected.bx, 3.0)

    def test_candidate_beyond_three_meters_is_not_acquired(self):
        candidate = detection(3.1, 0.0, 3.1, 0.0)
        self.selector.update([candidate], 0.0)
        self.assertIsNone(self.selector.update([candidate], 1.0))

    def test_locked_target_is_kept_to_six_meters(self):
        candidate = detection(2.0, 0.0, 2.0, 0.0)
        self.selector.update([candidate], 0.0)
        target = self.selector.update([candidate], 1.0)
        self.assertIsNotNone(target)

        for index, distance in enumerate((3.0, 4.0, 5.0, 6.0), 2):
            selected = self.selector.update(
                [detection(distance, 0.0, distance, 0.0)], float(index))
            self.assertIs(selected, target)

    def test_candidate_closer_than_thirty_centimeters_is_acquired(self):
        candidate = detection(0.2, 0.0, 0.2, 0.0)
        self.selector.update([candidate], 0.0)
        selected = self.selector.update([candidate], 1.0)
        self.assertIsNotNone(selected)
        self.assertAlmostEqual(selected.bx, 0.2)

    def test_low_reliability_candidate_is_not_acquired(self):
        candidate = detection(1.0, 0.0, 1.0, 0.0, reliability=0.01)
        self.selector.update([candidate], 0.0)
        selected = self.selector.update([candidate], 1.0)
        self.assertIsNone(selected)
        self.assertIsNone(self.selector.target)

    def test_locked_target_is_kept_with_zero_reliability(self):
        reliable = detection(1.0, 0.0, 1.0, 0.0, reliability=0.2)
        self.selector.update([reliable], 0.0)
        target = self.selector.update([reliable], 1.0)
        self.assertIsNotNone(target)

        weak = detection(1.0, 0.0, 1.0, 0.0, reliability=0.0)
        selected = self.selector.update([weak], 1.1)
        self.assertIs(selected, target)
        self.assertEqual(selected.reliability, 0.0)

    def test_candidate_outside_acquisition_zone_is_not_selected(self):
        outside_range = detection(3.1, 0.0, 3.1, 0.0)
        outside_angle = detection(1.0, 0.0, 1.0, 0.6)
        self.selector.update([outside_range, outside_angle], 0.0)
        self.assertIsNone(
            self.selector.update([outside_range, outside_angle], 1.0))

    def test_locked_target_is_released_when_it_leaves_tracking_range(self):
        self.selector.update([detection(1.0)], 0.0)
        self.assertIsNotNone(self.selector.update([detection(1.0)], 1.0))
        selected = None
        for index, distance in enumerate(
                (2.0, 3.0, 4.0, 5.0, 6.0, 6.1), 2):
            selected = self.selector.update(
                [detection(distance)], float(index))
        self.assertIsNone(selected)
        self.assertIsNone(self.selector.target)

    def test_locked_target_can_move_behind_and_remain_selected(self):
        def at_angle(degrees):
            angle = math.radians(degrees)
            x = 2.0 * math.cos(angle)
            y = 2.0 * math.sin(angle)
            return detection(x, y, x, y)

        self.selector.update([at_angle(0)], 0.0)
        target = self.selector.update([at_angle(0)], 1.0)
        self.assertIsNotNone(target)
        for index, degrees in enumerate(range(10, 181, 10), 1):
            selected = self.selector.update(
                [at_angle(degrees)], 1.0 + index * 0.1)
        self.assertIs(selected, target)
        self.assertAlmostEqual(selected.bx, -2.0)

    def test_locked_target_is_not_stolen_by_a_closer_new_candidate(self):
        target = detection(1.0, 0.0, 1.0, 0.0)
        self.selector.update([target], 0.0)
        selected = self.selector.update([target], 1.0)
        self.assertIsNotNone(selected)
        target_moved = detection(1.1, 0.0, 1.1, 0.0)
        closer_new = detection(0.5, 0.0, 0.5, 0.0)
        selected = self.selector.update([target_moved, closer_new], 1.1)
        self.assertAlmostEqual(selected.bx, 1.1)
        self.assertIs(self.selector.target, selected)

    def test_target_is_temporarily_unpublished_then_reacquired(self):
        target = detection(1.0, 0.0, 1.0, 0.0)
        self.selector.update([target], 0.0)
        self.assertIsNotNone(self.selector.update([target], 1.0))
        self.assertIsNone(self.selector.update([], 1.5))
        selected = self.selector.update([target], 2.0)
        self.assertIsNotNone(selected)
        self.assertAlmostEqual(selected.bx, 1.0)

    def test_target_is_released_after_target_timeout(self):
        target = detection(1.0, 0.0, 1.0, 0.0)
        self.selector.update([target], 0.0)
        self.selector.update([target], 1.0)
        self.assertIsNone(self.selector.update([target], 4.1))
        self.assertIsNone(self.selector.target)
        self.assertEqual(len(self.selector.cands), 1)
        self.assertAlmostEqual(self.selector.cands[0].first_seen, 4.1)

class MovimientoTest(unittest.TestCase):
    def test_search_yaw_is_limited_to_slow_rate(self):
        movimiento = Movimiento(max_yaw=0.25)
        _vx, _vy, vz = movimiento.search(1)
        self.assertAlmostEqual(vz, 0.25)
        _vx, _vy, vz = movimiento.search(-1)
        self.assertAlmostEqual(vz, -0.25)

    def test_search_stops_when_search_on_loss_is_disabled(self):
        movimiento = Movimiento(max_yaw=0.1, search_on_loss=False)
        self.assertEqual(movimiento.search(1), (0.0, 0.0, 0.0))

    def test_follow_respects_configured_linear_speed_cap(self):
        movimiento = Movimiento(
            dist_deseada=0.8, max_linear_speed=0.1)
        vx, _vz = movimiento.follow((2.0, 0.0))
        self.assertAlmostEqual(vx, 0.1)

    def test_linear_speed_cap_must_be_between_zero_and_one(self):
        with self.assertRaises(ValueError):
            Movimiento(max_linear_speed=1.1)

    def test_follow_angular_velocity_respects_slow_limit(self):
        movimiento = Movimiento(max_yaw=0.25)
        _vx, vz = movimiento.follow((2.0, 2.0))
        self.assertLessEqual(abs(vz), 0.25)

    def test_person_behind_causes_turn_in_place_without_forward_motion(self):
        movimiento = Movimiento(max_yaw=0.35)
        vx, vz = movimiento.follow((-2.0, 0.0))
        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(vz, 0.35)

    def test_no_angular_correction_inside_deadband(self):
        movimiento = Movimiento()
        _vx, vz = movimiento.follow((2.0, 0.04))
        self.assertAlmostEqual(vz, 0.0)

    def test_correction_starts_above_ten_degrees(self):
        movimiento = Movimiento()
        _vx, vz = movimiento.follow((2.0, 0.40))
        self.assertGreater(abs(vz), 0.0)
        self.assertTrue(movimiento._yaw_correction_active)

    def test_correction_stays_active_between_enter_and_exit_limits(self):
        movimiento = Movimiento()
        movimiento.follow((2.0, 0.40))
        _vx, vz = movimiento.follow((2.0, 0.30))
        self.assertGreater(abs(vz), 0.0)

    def test_correction_stops_after_entering_exit_limit(self):
        movimiento = Movimiento()
        movimiento.follow((2.0, 0.40))
        _vx, vz = movimiento.follow((2.0, 0.04))
        self.assertAlmostEqual(vz, 0.0)
        self.assertFalse(movimiento._yaw_correction_active)

    def test_forward_stops_outside_enter_angle(self):
        movimiento = Movimiento()
        angle = math.radians(31.0)
        vx, vz = movimiento.follow(
            (2.0 * math.cos(angle), 2.0 * math.sin(angle)))
        self.assertAlmostEqual(vx, 0.0)
        self.assertGreater(vz, 0.0)
        self.assertFalse(movimiento._forward_motion_allowed)

    def test_forward_hysteresis_keeps_stopped_until_exit_angle(self):
        movimiento = Movimiento()
        def position_at(degrees):
            angle = math.radians(degrees)
            return 2.0 * math.cos(angle), 2.0 * math.sin(angle)

        self.assertAlmostEqual(movimiento.follow(position_at(31.0))[0], 0.0)
        self.assertAlmostEqual(movimiento.follow(position_at(25.0))[0], 0.0)
        self.assertGreater(movimiento.follow(position_at(20.0))[0], 0.0)
        self.assertTrue(movimiento._forward_motion_allowed)

    def test_initial_forward_motion_is_allowed_inside_hysteresis_band(self):
        movimiento = Movimiento()
        angle = math.radians(25.0)
        vx, _vz = movimiento.follow(
            (2.0 * math.cos(angle), 2.0 * math.sin(angle)))
        self.assertGreater(vx, 0.0)

    def test_forward_angle_hysteresis_thresholds_must_be_ordered(self):
        with self.assertRaises(ValueError):
            Movimiento(forward_angle_enter=20.0, forward_angle_exit=30.0)

    def test_align_rotates_in_place_toward_target(self):
        movimiento = Movimiento(max_yaw=0.25)
        vx, vz = movimiento.align(math.radians(45.0))
        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(vz, 0.25)

    def test_align_can_move_backwards_with_speed_limit(self):
        movimiento = Movimiento(max_linear_speed=0.2)
        vx, _vz = movimiento.align(0.0, linear_velocity=-0.1)
        self.assertAlmostEqual(vx, -0.1)

    def test_retreat_speed_increases_proportionally_as_distance_decreases(self):
        movimiento = Movimiento(max_linear_speed=0.2)
        self.assertAlmostEqual(movimiento.retreat(1.0, 1.0), 0.0)
        self.assertAlmostEqual(movimiento.retreat(0.75, 1.0), -0.05)
        self.assertAlmostEqual(movimiento.retreat(0.5, 1.0), -0.1)
        self.assertAlmostEqual(movimiento.retreat(0.0, 1.0), -0.2)
        self.assertAlmostEqual(movimiento.retreat(1.5, 1.0), 0.0)

    def test_retreat_requires_a_positive_distance_limit(self):
        with self.assertRaises(ValueError):
            Movimiento().retreat(0.5, 0.0)

    def test_default_turn_speed_is_point_six_radians_per_second(self):
        movimiento = Movimiento()
        self.assertAlmostEqual(
            movimiento.align(math.radians(90.0))[1], 0.6)
        self.assertAlmostEqual(movimiento.search(1)[2], 0.6)

    def test_default_linear_speed_cap_is_point_two_meters_per_second(self):
        movimiento = Movimiento()
        self.assertAlmostEqual(movimiento.follow((10.0, 0.0))[0], 0.2)

    def test_align_stops_rotation_inside_yaw_exit_deadband(self):
        movimiento = Movimiento()
        movimiento.align(math.radians(12.0))
        vx, vz = movimiento.align(math.radians(4.0))
        self.assertAlmostEqual(vx, 0.0)
        self.assertAlmostEqual(vz, 0.0)
        self.assertFalse(movimiento._yaw_correction_active)


class AlbaDataTest(unittest.TestCase):
    def setUp(self):
        self.get_time = rospy.get_time
        rospy.get_time = lambda: 10.0

    def tearDown(self):
        rospy.get_time = self.get_time

    def test_2d_detection_is_returned(self):
        data = AlbaData()
        detected_2d = Alba(persona_detectada=True, x=2.0, y=0.0)
        data.update_2d(detected_2d)
        self.assertIs(data.lectura_persona(), detected_2d)

    def test_nearby_person_approaching_enables_retreat(self):
        data = AlbaData()
        now = [10.0]
        original_time = rospy.get_time
        rospy.get_time = lambda: now[0]
        try:
            first = Alba(persona_detectada=True, x=0.95, y=0.0)
            approaching = Alba(persona_detectada=True, x=0.92, y=0.0)
            lost = Alba(persona_detectada=False)
            data.update_2d(first)
            self.assertFalse(data.lectura_seguimiento_estado()[3])

            now[0] += 0.1
            data.update_2d(approaching)
            self.assertTrue(data.lectura_seguimiento_estado()[3])

            now[0] += 0.1
            data.update_2d(lost)
            self.assertFalse(data.lectura_seguimiento_estado()[3])
        finally:
            rospy.get_time = original_time

    def test_slow_approach_accumulates_distance_change(self):
        data = AlbaData()
        now = [10.0]
        original_time = rospy.get_time
        rospy.get_time = lambda: now[0]
        try:
            data.update_2d(Alba(persona_detectada=True, x=0.98, y=0.0))
            now[0] += 0.1
            data.update_2d(Alba(persona_detectada=True, x=0.97, y=0.0))
            self.assertFalse(data.lectura_seguimiento_estado()[3])

            now[0] += 0.1
            data.update_2d(Alba(persona_detectada=True, x=0.96, y=0.0))
            self.assertTrue(data.lectura_seguimiento_estado()[3])
        finally:
            rospy.get_time = original_time

    def test_follow_uses_last_position_for_seven_misses_then_loses_target(self):
        data = AlbaData()
        detected = Alba(persona_detectada=True, x=2.0, y=0.2)
        lost = Alba(persona_detectada=False)
        data.update_2d(detected)

        for _ in range(7):
            data.update_2d(lost)
            self.assertIs(data.lectura_seguimiento(), detected)
            self.assertIsNone(data.lectura_persona())

        data.update_2d(lost)
        self.assertIsNone(data.lectura_seguimiento())

    def test_new_detection_resets_consecutive_misses(self):
        data = AlbaData()
        first = Alba(persona_detectada=True, x=2.0, y=0.0)
        second = Alba(persona_detectada=True, x=1.5, y=0.1)
        lost = Alba(persona_detectada=False)
        data.update_2d(first)
        for _ in range(7):
            data.update_2d(lost)

        data.update_2d(second)
        for _ in range(7):
            data.update_2d(lost)
            self.assertIs(data.lectura_seguimiento(), second)
        data.update_2d(lost)
        self.assertIsNone(data.lectura_seguimiento())


class AdapterTest(unittest.TestCase):
    def test_callback_filters_reliability_and_max_range(self):
        class FakeTF(object):
            def transformPoint(self, frame, point):
                result = PointStamped()
                result.header = point.header
                result.header.frame_id = frame
                result.point = point.point
                return result

        node = LectorLegDetector.__new__(LectorLegDetector)
        node.reliability_threshold = 0.05
        node.target_reliability_threshold = 0.0
        node.max_reliability_threshold = 0.5
        node.target_frame = 'robot_base_link'
        node.fixed_frame = 'robot_odom'
        node.max_range = 6.0
        node.selector = PersonSelector()
        node.tf_listener = FakeTF()
        results = []
        node.publicar_resultado = lambda detected, position, frame, person_id, reliability: results.append(
            (detected, position, frame, person_id, reliability))
        node.publish_visuals = lambda *args, **kwargs: None
        node.publish_candidates = lambda *args: None
        low_reliability = PositionMeasurement()
        low_reliability.header.frame_id = 'robot_odom'
        low_reliability.object_id = 'low'
        low_reliability.reliability = -0.01
        low_reliability.pos.x = 1.0
        high_reliability = PositionMeasurement()
        high_reliability.header.frame_id = 'robot_odom'
        high_reliability.object_id = 'high'
        high_reliability.reliability = 0.75
        high_reliability.pos.x = 1.0
        too_far = PositionMeasurement()
        too_far.header.frame_id = 'robot_odom'
        too_far.object_id = 'far'
        too_far.reliability = 0.5
        too_far.pos.x = 6.1
        message = PositionMeasurementArray()
        message.people = [low_reliability, high_reliability, too_far]
        original_time = rospy.get_time
        try:
            rospy.get_time = lambda: 0.0
            node.callback(message)
        finally:
            rospy.get_time = original_time
        self.assertEqual(
            results[-1],
            (False, (0.0, 0.0), 'robot_base_link', '', 0.0))
        self.assertEqual(node.selector.cands, [])

    def test_callback_transforms_measurement_then_acquires_candidate(self):
        class FakeTF(object):
            def transformPoint(self, frame, point):
                result = PointStamped()
                result.header = point.header
                result.header.frame_id = frame
                result.point.x = point.point.x
                result.point.y = point.point.y
                result.point.z = point.point.z
                if frame == 'robot_base_link':
                    result.point.x -= 0.5
                return result

        node = LectorLegDetector.__new__(LectorLegDetector)
        node.reliability_threshold = 0.0
        node.target_reliability_threshold = 0.0
        node.max_reliability_threshold = 0.5
        node.target_frame = 'robot_base_link'
        node.fixed_frame = 'robot_odom'
        node.max_range = 6.0
        node.selector = PersonSelector()
        node.tf_listener = FakeTF()
        results = []
        node.publicar_resultado = lambda detected, position, frame, person_id, reliability: results.append(
            (detected, position, frame, person_id, reliability))
        node.publish_visuals = lambda *args, **kwargs: None
        node.publish_candidates = lambda *args: None

        measurement = PositionMeasurement()
        measurement.header.frame_id = 'robot_odom'
        measurement.object_id = 'person_a'
        measurement.reliability = 0.5
        measurement.pos.x = 1.5
        message = PositionMeasurementArray()
        message.people = [measurement]
        original_time = rospy.get_time
        try:
            for now in (0.0, 1.0):
                rospy.get_time = lambda: now
                node.callback(message)
        finally:
            rospy.get_time = original_time
        self.assertEqual(
            results,
            [(False, (0.0, 0.0), 'robot_base_link', '', 0.0),
             (True, (1.0, 0.0), 'robot_base_link', 'person_a', 0.5)])

    def test_callback_keeps_locked_target_at_zero_reliability(self):
        class FakeTF(object):
            def transformPoint(self, frame, point):
                result = PointStamped()
                result.header = point.header
                result.header.frame_id = frame
                result.point.x = point.point.x
                result.point.y = point.point.y
                result.point.z = point.point.z
                return result

        node = LectorLegDetector.__new__(LectorLegDetector)
        node.reliability_threshold = 0.05
        node.target_reliability_threshold = 0.0
        node.max_reliability_threshold = 0.5
        node.target_frame = 'robot_base_link'
        node.fixed_frame = 'robot_odom'
        node.max_range = 6.0
        node.selector = PersonSelector()
        node.tf_listener = FakeTF()
        results = []
        node.publicar_resultado = lambda detected, position, frame, person_id, reliability: results.append(
            (detected, position, frame, person_id, reliability))
        node.publish_visuals = lambda *args, **kwargs: None
        node.publish_candidates = lambda *args: None

        reliable = detection(1.0, 0.0, 1.0, 0.0,
                            person_id='person_a', reliability=0.2)
        node.selector.update([reliable], 0.0)
        self.assertIsNotNone(node.selector.update([reliable], 1.0))

        measurement = PositionMeasurement()
        measurement.header.frame_id = 'robot_odom'
        measurement.object_id = 'person_a'
        measurement.reliability = 0.0
        measurement.pos.x = 1.0
        message = PositionMeasurementArray()
        message.people = [measurement]
        original_time = rospy.get_time
        try:
            rospy.get_time = lambda: 1.1
            node.callback(message)
        finally:
            rospy.get_time = original_time

        self.assertEqual(
            results[-1],
            (True, (1.0, 0.0), 'robot_base_link', 'person_a', 0.0))

        measurement.reliability = 0.75
        try:
            rospy.get_time = lambda: 1.2
            node.callback(message)
        finally:
            rospy.get_time = original_time
        self.assertEqual(
            results[-1],
            (False, (0.0, 0.0), 'robot_base_link', '', 0.0))

class SearchDelayTest(unittest.TestCase):
    def test_search_waits_stopped_before_rotating(self):
        class Clock(object):
            now = 0.0

        class FakeRate(object):
            def __init__(self, clock, hz):
                self.clock = clock
                self.step = 1.0 / hz

            def sleep(self):
                self.clock.now += self.step

        class FakeRospy(object):
            def __init__(self, clock):
                self.clock = clock

            def get_time(self):
                return self.clock.now

            def is_shutdown(self):
                return False

            def Rate(self, hz):
                return FakeRate(self.clock, hz)

            def loginfo(self, *args):
                pass

            def loginfo_throttle(self, *args):
                pass

        class Vector(object):
            def __init__(self):
                self.x = 0.0
                self.z = 0.0

        class FakeTwist(object):
            def __init__(self):
                self.linear = Vector()
                self.angular = Vector()

        class FakePublisher(object):
            def __init__(self, clock):
                self.clock = clock
                self.commands = []

            def publish(self, message):
                self.commands.append((
                    self.clock.now, message.linear.x, message.angular.z))

        class FakeMotion(object):
            def __init__(self, clock):
                self.clock = clock
                self.search_times = []

            def stop(self):
                return 0.0, 0.0, 0.0

            def search(self, _direction):
                self.search_times.append(self.clock.now)
                return 0.0, 0.0, 0.35

        class FakeStateBase(object):
            def __init__(self, _outcomes, pub):
                self.pub = pub

            def preempt_requested(self):
                return False

        class FakeData(object):
            def __init__(self, clock, visible_at):
                self.clock = clock
                self.visible_at = visible_at

            def distancia_persona(self):
                return 2.0 if self.clock.now >= self.visible_at else None

        clock = Clock()
        motion = FakeMotion(clock)
        namespace = {
            'StopOnExitState': FakeStateBase,
            'Twist': FakeTwist,
            'rospy': FakeRospy(clock),
            'mv': motion,
            'SENTIDO_BUSQUEDA': 1,
            'D_STOP': 1.0,
        }
        path = os.path.join(
            os.path.dirname(__file__), '..', 'scripts', 'state_machine.py')
        with open(path) as source:
            tree = ast.parse(source.read(), filename=path)
        search_class = next(
            node for node in tree.body
            if isinstance(node, ast.ClassDef) and node.name == 'Search')
        eval(compile(ast.Module(body=[search_class]), path, 'exec'), namespace)

        pub = FakePublisher(clock)
        search = namespace['Search'](
            pub, FakeData(clock, 5.2), search_delay=5.0)
        outcome = search.execute_state(None)

        self.assertEqual(outcome, 'persona_lejos')
        self.assertTrue(motion.search_times)
        self.assertGreaterEqual(motion.search_times[0], 5.0)
        self.assertTrue(all(
            (linear == 0.0 and angular == 0.0)
            for timestamp, linear, angular in pub.commands
            if timestamp < 5.0))

        recovered_clock = Clock()
        recovered_motion = FakeMotion(recovered_clock)
        namespace['rospy'] = FakeRospy(recovered_clock)
        namespace['mv'] = recovered_motion
        recovered_pub = FakePublisher(recovered_clock)
        recovered_search = namespace['Search'](
            recovered_pub, FakeData(recovered_clock, 2.0), search_delay=5.0)
        recovered_outcome = recovered_search.execute_state(None)

        self.assertEqual(recovered_outcome, 'persona_lejos')
        self.assertFalse(recovered_motion.search_times)
        self.assertTrue(all(
            (linear == 0.0 and angular == 0.0)
            for _timestamp, linear, angular in recovered_pub.commands))


if __name__ == '__main__':
    unittest.main()
