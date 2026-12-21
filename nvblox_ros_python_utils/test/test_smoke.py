# SPDX-FileCopyrightText: NVIDIA CORPORATION & AFFILIATES
# Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# SPDX-License-Identifier: Apache-2.0

import os
import sys

import pytest


def test_smoke():
    try:
        from nvblox_ros_python_utils import nvblox_constants
        from nvblox_ros_python_utils.nvblox_launch_test_utils import check_service_availability
        from nvblox_ros_python_utils.nvblox_launch_utils import NvbloxMode
        assert nvblox_constants.NVBLOX_CONTAINER_NAME == 'nvblox_container'
        assert callable(check_service_availability)
        assert NvbloxMode.static
    except ImportError:
        for path in sys.path:
            print(path)
        pytest.fail('Could not import nvblox_ros_python_utils')


if __name__ == '__main__':
    # Bazel's generated test runner only executes this file's __main__ block
    # (the sibling lint tests declared in `srcs` are present in the sandbox
    # and importable, but are never invoked unless pytest is pointed at the
    # whole test directory here).
    raise SystemExit(pytest.main([os.path.dirname(os.path.abspath(__file__))]))
