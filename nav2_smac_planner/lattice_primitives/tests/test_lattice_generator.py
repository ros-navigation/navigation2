# Copyright (c) 2021, Matthew Booker
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License. Reserved.

import unittest

from nav2_smac_planner.lattice_primitives.lattice_generator import LatticeGenerator
import numpy as np

MOTION_MODEL = 'ackermann'
TURNING_RADIUS = 0.5
GRID_RESOLUTION = 0.05
STOPPING_THRESHOLD = 5
NUM_OF_HEADINGS = 16
TRAJECTORY_DISTINCTNESS_RATIO = 0.9


class TestLatticeGenerator(unittest.TestCase):
    """Contains the unit tests for the TrajectoryGenerator."""

    def setUp(self):
        config = {
            'motion_model': MOTION_MODEL,
            'turning_radius': TURNING_RADIUS,
            'grid_resolution': GRID_RESOLUTION,
            'stopping_threshold': STOPPING_THRESHOLD,
            'num_of_headings': NUM_OF_HEADINGS,
            'trajectory_distinctness_ratio': TRAJECTORY_DISTINCTNESS_RATIO,
        }

        lattice_gen = LatticeGenerator(config)

        self.minimal_set = lattice_gen.run()

    def test_minimal_set_lengths_are_positive(self):
        # Test that lengths are all positive

        for start_angle in self.minimal_set.keys():
            for trajectory in self.minimal_set[start_angle]:

                self.assertGreaterEqual(trajectory.parameters.arc_length, 0)
                self.assertGreaterEqual(trajectory.parameters.start_straight_length, 0)
                self.assertGreaterEqual(trajectory.parameters.end_straight_length, 0)
                self.assertGreaterEqual(trajectory.parameters.total_length, 0)

    def test_minimal_set_end_points_lie_on_grid(self):
        # Test that end points lie on the grid resolution

        for start_angle in self.minimal_set.keys():
            for trajectory in self.minimal_set[start_angle]:

                end_point_x = trajectory.path.xs[-1]
                end_point_y = trajectory.path.ys[-1]

                div_x = end_point_x / GRID_RESOLUTION
                div_y = end_point_y / GRID_RESOLUTION

                self.assertAlmostEqual(div_x, np.round(div_x), delta=0.00001)
                self.assertAlmostEqual(div_y, np.round(div_y), delta=0.00001)

    def test_minimal_set_end_angle_is_correct(self):
        # Test that end angle agrees with the end angle parameter

        for start_angle in self.minimal_set.keys():
            for trajectory in self.minimal_set[start_angle]:

                end_point_angle = trajectory.path.yaws[-1]

                self.assertEqual(end_point_angle, trajectory.parameters.end_angle)

    def test_output_angles_in_correct_range(self):
        # Test that the outputted angles always lie within 0 to 2*pi

        for start_angle in self.minimal_set.keys():
            for trajectory in self.minimal_set[start_angle]:
                output = trajectory.path.to_output_format()

                for x, y, angle in output:
                    self.assertGreaterEqual(angle, 0)
                    self.assertLessEqual(angle, 2 * np.pi)


class TestInPlaceTurns(unittest.TestCase):

    def test_short_turns_reach_their_end_heading(self):
        generator = LatticeGenerator({
            'motion_model': 'diff',
            'turning_radius': TURNING_RADIUS,
            'grid_resolution': GRID_RESOLUTION,
            'stopping_threshold': STOPPING_THRESHOLD,
            'num_of_headings': 64,
            'trajectory_distinctness_ratio': TRAJECTORY_DISTINCTNESS_RATIO,
        })
        turns = generator._add_in_place_turns({angle: [] for angle in generator.headings})

        for heading, pair in turns.items():
            self.assertEqual(len(pair), 2)
            for turn in pair:
                self.assertAlmostEqual(turn.path.yaws[0], heading % (2 * np.pi))
                self.assertAlmostEqual(
                    turn.path.yaws[-1], turn.parameters.end_angle % (2 * np.pi)
                )


class TestOmniLatticeGenerator(unittest.TestCase):
    """Contains the unit tests for the omnidirectional motion model."""

    def setUp(self):
        config = {
            'motion_model': 'omni',
            'turning_radius': 0.2,
            'grid_resolution': GRID_RESOLUTION,
            'stopping_threshold': STOPPING_THRESHOLD,
            'num_of_headings': NUM_OF_HEADINGS,
            'trajectory_distinctness_ratio': TRAJECTORY_DISTINCTNESS_RATIO,
        }

        lattice_gen = LatticeGenerator(config)

        self.spanning_set = lattice_gen.run()

    def test_straight_lengths_match_displacement(self):
        # Test that the length of every straight motion, including the
        # sideways slides, equals the distance from the origin to its end pose

        for start_angle in self.spanning_set.keys():
            for trajectory in self.spanning_set[start_angle]:
                if trajectory.parameters.arc_length > 0:
                    continue

                displacement = np.hypot(trajectory.path.xs[-1], trajectory.path.ys[-1])

                self.assertAlmostEqual(
                    trajectory.parameters.total_length, displacement, delta=0.00001
                )


if __name__ == '__main__':
    unittest.main()
