# Copyright 2017 Open Source Robotics Foundation, Inc.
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

from ament_flake8.main import main_with_errors
import pytest


@pytest.mark.flake8
@pytest.mark.linter
def test_flake8():
    # Scope the scan to this package's own source directories (see
    # test_copyright.py for why the bazel-out package dir itself isn't used).
    # Absolute paths are used because flake8's own path resolution does not
    # reliably find relative paths in this environment.
    package_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    rc, errors = main_with_errors(argv=[
        os.path.join(package_dir, 'nvblox_ros_python_utils'),
        os.path.join(package_dir, 'test'),
    ])
    assert rc == 0, \
        'Found %d code style errors / warnings:\n' % len(errors) + \
        '\n'.join(errors)
