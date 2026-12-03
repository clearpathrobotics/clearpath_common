# Software License Agreement (BSD)
#
# Copyright 2026 Clearpath Robotics, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * Neither the name of the copyright holder nor the names of its contributors
#   may be used to endorse or promote products derived from this software
#   without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# Redistribution and use in source and binary forms, with or without
# modification, is not permitted without the express permission
# of Clearpath Robotics.

from pathlib import Path

from clearpath_generator_mock.launch.generator import MockLaunchGenerator
from clearpath_generator_mock.param.generator import MockParamGenerator
import pytest


@pytest.fixture
def setup_path(tmp_path: Path) -> Path:
    (tmp_path / 'robot.yaml').write_text(
        'serial_number: a200-0000\n'
        'version: 0\n'
        'system:\n'
        '  ros2:\n'
        '    namespace: mock_generator_test\n'
        'manipulators:\n'
        '  arms: []\n'
        '  lifts: []\n',
        encoding='utf-8',
    )
    return tmp_path


def assert_generated_files(directory: Path, filenames: set[str]) -> None:
    for filename in filenames:
        generated = directory / filename
        assert generated.is_file(), f'Missing generated file: {generated}'
        assert generated.stat().st_size > 0, f'Generated file is empty: {generated}'


def test_mock_launch_generator_writes_service_launch_files(setup_path: Path) -> None:
    MockLaunchGenerator(str(setup_path)).generate()

    assert_generated_files(setup_path, {
        'platform/launch/platform-service.launch.py',
        'platform-extras/launch/platform-extras-service.launch.py',
        'manipulators/launch/manipulators-service.launch.py',
        'sensors/launch/sensors-service.launch.py',
    })
    platform_launch = (setup_path / 'platform/launch/platform-service.launch.py').read_text(
        encoding='utf-8',
    )
    assert 'use_mock_hardware' in platform_launch
    assert "'true'" in platform_launch


def test_mock_param_generator_writes_platform_and_manipulator_parameters(
        setup_path: Path) -> None:
    MockParamGenerator(str(setup_path)).generate()

    assert_generated_files(setup_path, {
        'platform/config/control.yaml',
        'platform/config/diagnostic_aggregator.yaml',
        'manipulators/config/control.yaml',
        'manipulators/config/moveit.yaml',
    })
