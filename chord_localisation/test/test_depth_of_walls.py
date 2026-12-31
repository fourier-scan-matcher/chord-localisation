# Copyright 2026 Alexandros Filotheou
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""
The setting that lets the walls of a map move, seen from outside the node.

Every wall of the room stands 20 mm deeper than the map draws it. The laser has
ranges on the half of its turn that it faces. So it sees no wall behind it, and
a robot that takes the map as drawn ends about 20 mm too far from the wall
ahead. A node with the shipped `least_depth_share` moves all walls together and
puts the robot where it is. With 1.0 the walls stay, and the error along the
room says that the node hands the setting on to the match.
"""

import math
import unittest

from chord_amelioration_test_support import (
    corrections_by,
    ROOM_HEIGHT,
    ROOM_WIDTH,
    TRUE_ROBOT_POSE,
    true_sensor_pose,
)
from chord_localisation_test_support import (
    interface_node,
    NodeCase,
    noisy,
    pose_of,
    room_scan,
    SCAN_SIZE,
)
import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest

MOVING_NODE = 'chord_localisation_moving_walls'
STILL_NODE = 'chord_localisation_still_walls'

DEPTH = 0.020
PUSH = (0.05, 0.04, 0.02)


@pytest.mark.launch_test
def generate_test_description():
    nodes = {
        MOVING_NODE: interface_node({'mode': 'amelioration'}, MOVING_NODE),
        STILL_NODE: interface_node({'mode': 'amelioration',
                                    'least_depth_share': 1.0}, STILL_NODE),
    }
    return (
        launch.LaunchDescription(
            list(nodes.values()) + [launch_testing.actions.ReadyToTest()]),
        nodes,
    )


def scan_of_deeper_room():
    """Return the ranges to walls deeper than drawn, ahead of the laser only."""
    x, y, heading = true_sensor_pose()
    ranges = noisy(room_scan(x + DEPTH, y + DEPTH, heading,
                             width=ROOM_WIDTH + 2.0 * DEPTH,
                             height=ROOM_HEIGHT + 2.0 * DEPTH), 'depth')
    quarter = SCAN_SIZE // 4
    return [distance if quarter <= ray <= 3 * quarter else math.inf
            for ray, distance in enumerate(ranges)]


class TestDepthOfWalls(NodeCase):

    def error_along_room(self, node_name):
        """Return how far short of the truth a node puts the robot along x."""
        corrected = corrections_by(node_name, PUSH, scan_of_deeper_room())
        self.assertEqual(len(corrected), 1)
        return TRUE_ROBOT_POSE[0] - pose_of(corrected[0].pose.pose)[0]

    def test_the_shipped_share_lets_the_walls_move(self):
        """Put the robot nearer to the truth than half of the depth."""
        self.assertLess(abs(self.error_along_room(MOVING_NODE)), 0.5 * DEPTH)

    def test_a_share_of_one_keeps_the_walls_where_they_are_drawn(self):
        """Put the robot off by more than half of the depth."""
        self.assertGreater(self.error_along_room(STILL_NODE), 0.5 * DEPTH)


@launch_testing.post_shutdown_test()
class TestNodeShutdown(unittest.TestCase):

    def test_every_node_exited_cleanly(self, proc_info):
        """End with the exit code of a normal shutdown."""
        launch_testing.asserts.assertExitCodes(proc_info)
