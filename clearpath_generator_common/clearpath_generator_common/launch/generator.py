#!/usr/bin/env python3

# Software License Agreement (BSD)
#
# @author    Roni Kreinin <rkreinin@clearpathrobotics.com>
# @copyright (c) 2023, Clearpath Robotics, Inc., All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * Neither the name of Clearpath Robotics nor the names of its contributors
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
import os
import shutil

from clearpath_generator_common.common import BaseGenerator, LaunchFile


class LaunchGenerator(BaseGenerator):

    def __init__(self,
                 setup_path: str = '/etc/clearpath/') -> None:
        super().__init__(setup_path)

        # Resolve which sections launch on this computer before removing any generated files
        self.sensors_launch_enabled = self.is_launch_enabled(
            'sensors', self.clearpath_config.sensors.launch_hostname)
        self.platform_launch_enabled = self.is_launch_enabled(
            'platform', self.clearpath_config.platform.launch_hostname)
        self.manipulators_launch_enabled = self.is_launch_enabled(
            'manipulators', self.clearpath_config.manipulators.launch_hostname)

        # Remove existing directories
        try:
            shutil.rmtree(self.sensors_launch_path)
        except FileNotFoundError:
            pass

        try:
            shutil.rmtree(self.platform_launch_path)
        except FileNotFoundError:
            pass

        try:
            shutil.rmtree(self.platform_extras_launch_path)
        except FileNotFoundError:
            pass

        try:
            shutil.rmtree(self.manipulators_launch_path)
        except FileNotFoundError:
            pass

        # Make new directories
        os.makedirs(os.path.dirname(self.sensors_launch_path), exist_ok=True)
        os.makedirs(os.path.dirname(self.platform_launch_path), exist_ok=True)
        os.makedirs(os.path.dirname(self.manipulators_launch_path), exist_ok=True)

        self.platform_launch_file = LaunchFile(
            name='platform',
            package=self.pkg_clearpath_common,
            args=[
                ('robot_urdf', os.path.join(self.setup_path, 'robot.urdf.xacro')),
                ('config_control',
                 os.path.join(self.platform_params_path, 'control.yaml')),
                ('config_localization',
                 os.path.join(self.platform_params_path, 'localization.yaml')),
                ('config_twist_mux',
                 os.path.join(self.platform_params_path, 'twist_mux.yaml')),
                ('config_interactive_markers',
                 os.path.join(self.platform_params_path,
                              'teleop_interactive_markers.yaml')),
                ('config_teleop_joy',
                 os.path.join(self.platform_params_path, 'teleop_joy.yaml')),
                ('controller', self.clearpath_config.platform.controller),
                ('use_sim_time', 'false'),
                ('namespace', self.namespace),
                ('enable_ekf', str(self.clearpath_config.platform.enable_ekf).lower()),
            ])

        self.platform_extras_launch_file = LaunchFile(
            name='platform_extras',
            package=self.pkg_clearpath_common,
            args=[
                ('use_sim_time', 'false'),
                ('namespace', self.namespace),
            ])

        self.manipulators_launch_file = LaunchFile(
            name='manipulators',
            package=self.pkg_clearpath_manipulators,
            args=[
                ('robot_urdf', os.path.join(self.setup_path, 'robot.urdf.xacro')),
                ('config_control',
                 os.path.join(self.manipulators_params_path, 'control.yaml')),
                ('robot_srdf', os.path.join(self.setup_path, 'robot.srdf')),
                ('config_moveit',
                 os.path.join(self.manipulators_params_path, 'moveit.yaml')),
                ('use_sim_time', 'false'),
                ('namespace', self.namespace),
                ('launch_moveit', str(self.clearpath_config.manipulators.moveit.enable).lower()),
                ('moveit_delay', str(self.clearpath_config.manipulators.moveit.delay)),
            ]
        )

        self.sensors_service_launch_file = LaunchFile(
            name='sensors-service',
            path=self.sensors_launch_path)

        self.platform_service_launch_file = LaunchFile(
            name='platform-service',
            path=self.platform_launch_path)

        self.platform_extras_service_launch_file = LaunchFile(
            name='platform-extras-service',
            path=self.platform_extras_launch_path)

        self.manipulators_service_launch_file = LaunchFile(
            name='manipulators-service',
            path=self.manipulators_launch_path
        )

    def generate(self) -> None:
        self.generate_manipulators()
        self.generate_sensors()
        self.generate_platform()

    def is_launch_enabled(self, section: str, launch_hostname: str) -> bool | None:
        """
        Return whether a section's service launch file should run on this computer.

        None when the section has no launch_hostname, so the launch file is left ungated;
        otherwise whether launch_hostname matches system.localhost.
        """
        if not launch_hostname:
            return None
        hosts = [host.hostname for host in self.clearpath_config.system.hosts.get_all()]
        if launch_hostname not in hosts:
            raise ValueError(
                f'{section}.launch_hostname "{launch_hostname}" is not listed in system.hosts '
                f'{hosts}')
        return launch_hostname == self.clearpath_config.system.localhost

    # This method should be overwritten by the child class
    def generate_sensors(self) -> None:
        raise NotImplementedError()

    def generate_platform(self) -> None:
        raise NotImplementedError()

    def generate_manipulators(self) -> None:
        raise NotImplementedError()
