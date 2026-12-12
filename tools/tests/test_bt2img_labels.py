# SPDX-License-Identifier: Apache-2.0

import unittest
import xml.etree.ElementTree as ET

from tools.bt2img import make_label


class TestLabels(unittest.TestCase):
    """Check the text in Graphviz HTML-like labels."""

    def test_xml_entities_round_trip(self):
        node = ET.fromstring(
            '<Wait name="Plan &amp; wait" condition="x &lt; y &amp; y &gt; z"/>'
        )

        # Strip the outer DOT delimiters and parse the label as Graphviz does.
        table = ET.fromstring(make_label(node)[1:-1])
        self.assertEqual(table.findtext('.//b'), 'Plan & wait')
        self.assertEqual(
            [cell.text for cell in table.findall('.//sub')],
            ['name=Plan & wait', 'condition=x < y & y > z'],
        )
