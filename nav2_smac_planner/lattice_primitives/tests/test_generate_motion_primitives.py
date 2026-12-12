# Copyright (c) 2026, Zeding Zhang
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
# limitations under the License.

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from nav2_smac_planner.lattice_primitives.generate_motion_primitives import write_to_json
from nav2_smac_planner.lattice_primitives.lattice_generator import ConfigDict, LatticeGenerator


class TestLatticeExport(unittest.TestCase):
    """Check the heading table written by the lattice generator."""

    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.output = Path(directory.name) / 'lattice.json'
        self.config: ConfigDict = {
            'motion_model': 'diff',
            'turning_radius': 0.5,
            'grid_resolution': 0.05,
            'stopping_threshold': 1,
            'num_of_headings': 24,
            'trajectory_distinctness_ratio': 0.9,
        }

    def test_incomplete_headings_fail_before_writing(self):
        for count in (16, 24):
            with self.subTest(count=count):
                self.config['num_of_headings'] = count
                paths = LatticeGenerator(self.config).run()
                with self.assertRaisesRegex(ValueError, 'stopping_threshold'):
                    write_to_json(self.output, paths, self.config)
                self.assertFalse(self.output.exists())

    def test_complete_heading_table(self):
        self.config['stopping_threshold'] = 5
        paths = LatticeGenerator(self.config).run()
        write_to_json(self.output, paths, self.config)
        metadata = json.loads(self.output.read_text())['lattice_metadata']
        self.assertEqual(metadata['num_of_headings'], self.config['num_of_headings'])
        self.assertEqual(len(metadata['heading_angles']), metadata['num_of_headings'])
