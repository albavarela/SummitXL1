#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import ast
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))


def load_testable_definitions():
    path = os.path.join(
        os.path.dirname(__file__), '..', 'scripts',
        'leg_vision_validator.py')
    with open(path) as source:
        module = ast.parse(source.read(), filename=path)
    names = (
        'compare_candidate_depth',
        'update_confirmation_history',
        'TemporalCorroborator',
    )
    definitions = [
        node for node in module.body
        if (isinstance(node, (ast.FunctionDef, ast.ClassDef))
            and node.name in names)
    ]
    namespace = {'math': math}
    exec(compile(ast.Module(body=definitions), path, 'exec'), namespace)
    return namespace


TESTABLE = load_testable_definitions()
compare_candidate_depth = TESTABLE['compare_candidate_depth']
TemporalCorroborator = TESTABLE['TemporalCorroborator']


class VisionDepthMatchTest(unittest.TestCase):
    def test_nearby_lower_leg_points_match_distance(self):
        candidate = (2.0, 0.0, 0.25)
        points = [
            (2.05, 0.00, 0.05),
            (2.00, 0.10, 0.10),
            (2.05, -0.10, 0.20),
            (1.95, 0.10, 0.30),
            (2.10, -0.05, 0.40),
            (2.00, 0.05, 0.50),
            (2.05, 0.00, 0.60),
            (1.95, -0.10, 0.70),
            (2.00, 0.00, 0.00),  # Ground return is excluded.
            (2.50, 0.00, 0.40),  # Outside the candidate region.
            (2.00, 0.00, 0.90),  # Above the lower-leg band.
        ]

        count, vision_distance, difference, distance_matches, matches = (
            compare_candidate_depth(points, candidate))

        self.assertEqual(count, 8)
        self.assertTrue(distance_matches)
        self.assertLessEqual(difference, 0.40)
        self.assertAlmostEqual(vision_distance, 2.05, places=1)
        self.assertEqual(len(matches), 8)

    def test_too_few_depth_points_are_no_data(self):
        candidate = (2.0, 0.0, 0.1)
        points = [
            (2.00, 0.00, 0.20),
            (2.10, 0.00, 0.60),
        ]

        count, vision_distance, difference, distance_matches, matches = (
            compare_candidate_depth(points, candidate))

        self.assertEqual(count, 2)
        self.assertIsNone(vision_distance)
        self.assertIsNone(difference)
        self.assertFalse(distance_matches)
        self.assertEqual(len(matches), 2)

    def test_temporal_confirmation_requires_two_of_three_frames(self):
        corroborator = TemporalCorroborator()

        first = corroborator.update([(2.0, 0.0, True)], 1.0)[0]
        second = corroborator.update([(2.1, 0.0, True)], 1.1)[0]
        third = corroborator.update([(2.2, 0.0, False)], 1.2)[0]
        fourth = corroborator.update([(2.2, 0.0, False)], 1.3)[0]

        self.assertFalse(first['confirmed'])
        self.assertTrue(second['confirmed'])
        self.assertTrue(third['confirmed'])
        self.assertFalse(fourth['confirmed'])
        self.assertEqual(first['track_id'], second['track_id'])

    def test_distance_mismatch_is_reported(self):
        candidate = (2.0, 0.0, 0.1)
        points = [
            (2.25, 0.00, 0.10),
            (2.25, 0.05, 0.30),
            (2.25, -0.05, 0.70),
            (2.25, 0.10, 0.20),
            (2.25, -0.10, 0.40),
            (2.25, 0.00, 0.50),
            (2.25, 0.05, 0.60),
            (2.25, -0.05, 0.65),
        ]

        count, vision_distance, difference, distance_matches, matches = (
            compare_candidate_depth(
                points, candidate, distance_tolerance=0.10))

        self.assertEqual(count, 8)
        self.assertIsNotNone(vision_distance)
        self.assertGreater(difference, 0.10)
        self.assertFalse(distance_matches)
        self.assertEqual(len(matches), 8)

    def test_points_above_leg_band_are_not_leg_evidence(self):
        candidate = (2.0, 0.0, 0.1)
        points = [
            (2.00, 0.00, 0.80),
            (2.05, 0.02, 0.90),
            (1.95, -0.02, 1.00),
        ]

        count, vision_distance, difference, distance_matches, matches = (
            compare_candidate_depth(points, candidate))

        self.assertEqual(count, 0)
        self.assertIsNone(vision_distance)
        self.assertIsNone(difference)
        self.assertFalse(distance_matches)
        self.assertEqual(len(matches), 0)


if __name__ == '__main__':
    unittest.main()
