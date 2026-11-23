# Copyright 2026 Clearpath Robotics, Inc.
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
