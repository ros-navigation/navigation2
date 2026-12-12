# SPDX-License-Identifier: Apache-2.0

import unittest
import xml.etree.ElementTree as ET

from tools.bt2img import convert2dot


class TestSubTrees(unittest.TestCase):
    """Check the edges drawn for a SubTree reference."""

    def setUp(self):
        self.root = ET.Element('root')
        self.main = ET.SubElement(self.root, 'BehaviorTree', ID='Main')
        self.ref = ET.SubElement(self.main, 'SubTree', ID='Pause')

    def edges(self):
        dot = convert2dot(self.main, ET.ElementTree(self.root))
        return [line.strip() for line in dot.body if ' -> ' in line]

    def test_subtree_expands_without_a_self_loop(self):
        pause = ET.SubElement(self.root, 'BehaviorTree', ID='Pause')
        wait = ET.SubElement(pause, 'Wait')
        self.assertEqual(self.edges(), [
            f'{hash(self.main)} -> {hash(self.ref)}',
            f'{hash(self.ref)} -> {hash(wait)}',
        ])

    def test_unresolved_subtree_is_a_leaf(self):
        self.assertEqual(self.edges(), [f'{hash(self.main)} -> {hash(self.ref)}'])
