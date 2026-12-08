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

from functools import partial

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def on_generation_exit(event, context, *, next_action):
    if event.returncode != 0:
        raise RuntimeError(
            f'Mock hardware generation failed: {event.action.name} '
            f'exited with code {event.returncode}')
    return [next_action]


def generate_launch_description():
    setup_path = LaunchConfiguration('setup_path')
    generate = LaunchConfiguration('generate')

    bringup = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                setup_path, directory, 'launch', filename,
            ]))
        )
        for directory, filename in [
            ('platform', 'platform-service.launch.py'),
            ('manipulators', 'manipulators-service.launch.py'),
            ('sensors', 'sensors-service.launch.py'),
            ('platform-extras', 'platform-extras-service.launch.py'),
        ]
    ])

    generators = [
        Node(
            package=package,
            executable=executable,
            name=executable,
            output='screen',
            arguments=['-s', setup_path],
        )
        for package, executable in [
            ('clearpath_generator_common', 'generate_description'),
            ('clearpath_generator_common', 'generate_semantic_description'),
            ('clearpath_generator_mock', 'generate_launch'),
            ('clearpath_generator_mock', 'generate_param'),
        ]
    ]

    handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=generator,
            on_exit=partial(on_generation_exit, next_action=next_action),
        ))
        for generator, next_action in zip(generators, generators[1:] + [bringup])
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'setup_path',
            default_value=[EnvironmentVariable('HOME'), '/clearpath/'],
            description='Clearpath setup path containing robot.yaml',
        ),
        DeclareLaunchArgument(
            'generate',
            default_value='true',
            choices=['true', 'false'],
            description='Generate descriptions, parameters and launch files',
        ),
        GroupAction(
            actions=handlers + [generators[0]],
            condition=IfCondition(generate),
        ),
        GroupAction(actions=[bringup], condition=UnlessCondition(generate)),
    ])
