#!/usr/bin/env python3

# Copyright (c) 2026 Pritam Paul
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

import os
import sys

from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess
from launch_testing.legacy import LaunchTestService


def main(argv: list[str] = sys.argv[1:]):  # type: ignore[no-untyped-def]
    cloud_executable = os.getenv('CLOUD_EXECUTABLE', '')
    test_executable = os.getenv('TEST_EXECUTABLE', '')

    ld = LaunchDescription(
        [
            ExecuteProcess(
                cmd=[cloud_executable],
                name='nav2_costmap_2d_cloud',
                output='screen',
            ),
        ]
    )

    test_action = ExecuteProcess(
        cmd=[test_executable],
        name='costmap_2d_cloud_test',
        output='screen',
    )

    lts = LaunchTestService()  # type: ignore[no-untyped-call]
    lts.add_test_action(ld, test_action)  # type: ignore[no-untyped-call]
    ls = LaunchService(argv=argv)
    ls.include_launch_description(ld)
    return lts.run(ls)  # type: ignore[no-untyped-call]


if __name__ == '__main__':
    sys.exit(main())
