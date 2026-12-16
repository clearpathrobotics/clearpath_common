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
import argparse
import os
import sys

from typing import List

from ament_index_python.packages import get_package_share_directory

from clearpath_config.clearpath_config import ClearpathConfig
from clearpath_config.common.utils.dictionary import (
    flatten_dict,
    merge_dict,
    replace_dict_items,
    unflatten_dict
)
from clearpath_config.common.utils.yaml import read_yaml


class Package():

    def __init__(self,
                 name: str
                 ) -> None:
        self.name = name
        self.declaration = 'pkg_' + name

    def get_name(self) -> str:
        return self.name

    def find_package_share(self) -> str:
        return "{0} = FindPackageShare('{1}')".format(self.declaration, self.name)

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Package):
            return NotImplemented
        return self.name == other.name

    def __hash__(self) -> int:
        return hash(self.name)


class LaunchFile():
    class LaunchComponent():

        def __init__(self, name: str) -> None:
            self.name = name

    class Process(LaunchComponent):

        def __init__(self,
                     name: str,
                     cmd: List[list] | List[str]) -> None:
            super().__init__(name)
            self.declaration = 'process_' + self.name
            self.cmd = cmd

    class LaunchArg(LaunchComponent):

        def __init__(self, name: str, default_value: str = '', description: str = '') -> None:
            super().__init__(name)
            self.default_value = default_value
            self.description = description
            self.declaration = 'launch_arg_' + self.name

    class Variable(LaunchComponent):

        def __init__(self, name: str) -> None:
            super().__init__(name)

    class Node(LaunchComponent):

        def __init__(self,
                     name: str,
                     package: Package,
                     executable: str,
                     namespace: str = '',
                     parameters: List[dict] | List[str] = [],
                     arguments: List[list] | List[str] = [],
                     remappings: List[tuple] = []) -> None:
            super().__init__(name)
            self.declaration = 'node_' + self.name
            self.package = package
            self.executable = executable
            self.namespace = namespace
            self.parameters = parameters
            self.arguments = arguments
            self.remappings = remappings

    class ComposableNode(LaunchComponent):

        def __init__(self,
                     name: str,
                     package: Package,
                     plugin: str,
                     namespace: str = '',
                     parameters: List[dict] | List[str] = [],
                     extra_arguments: List[list] | List[str] = [],
                     remappings: List[tuple] = []) -> None:
            super().__init__(name)
            self.declaration = 'node_' + self.name
            self.package = package
            self.plugin = plugin
            self.namespace = namespace
            self.parameters = parameters
            self.extra_arguments = extra_arguments
            self.remappings = remappings

    class ComposableNodeContainer(Node):

        def __init__(self,
                     name: str,
                     executable: str = 'component_container',
                     package: Package = 'rclcpp_components',
                     namespace: str = '',
                     parameters: List[dict] | List[str] = [],
                     arguments: List[list] | List[str] = [],
                     remappings: List[tuple] = [],
                     composable_node_descriptions: List = []) -> None:
            super().__init__(
                name,
                package,
                executable,
                namespace,
                parameters,
                arguments,
                remappings,
            )
            self.composable_node_descriptions = composable_node_descriptions

    @staticmethod
    def get_static_tf_node(name: str,
                           namespace: str,
                           parent_link: str,
                           child_link: str,
                           use_sim_time: bool = False) -> Node:
        return LaunchFile.Node(
            name=name + '_static_tf',
            package='tf2_ros',
            executable='static_transform_publisher',
            namespace=namespace,
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '--frame-id', parent_link,
                '--child-frame-id', child_link
            ],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
            ]
        )

    def __init__(self,
                 name: str,
                 path: str = 'launch',
                 package: Package = None,
                 args: List[tuple] = None,
                 filename: str = None,
                 ) -> None:
        self.package = package
        self.path = path
        self.name = 'launch_' + name
        self.declaration = 'launch_file_{0}'.format(name)
        if filename:
            self.file = '{0}.launch.py'.format(filename)
        else:
            self.file = '{0}.launch.py'.format(name)
        self.args = args

    def get_full_path(self):
        if self.package:
            return os.path.join(
                get_package_share_directory(self.package.name),
                self.path,
                self.file)
        else:
            return os.path.join(
                self.path,
                self.file)


class ParamFile():

    def __init__(self,
                 name: str,
                 namespace: str = '',
                 path: str = 'config',
                 package: Package = None,
                 parameters: dict = {}
                 ) -> None:
        self.package = package
        self.path = path
        self.namespace = namespace
        self.name = f'param_file_{name}'
        self.file = f'{name}.yaml'
        self.parameters = {}
        self.parameters.update(parameters)

    @property
    def full_path(self) -> str:
        if self.package:
            return os.path.join(
                get_package_share_directory(self.package.name), self.path, self.file)
        else:
            return os.path.join(self.path, self.file)

    def to_ros_parameters(self) -> dict:
        """Convert parameters to the ros__parameters format."""
        if self.namespace:
            ros_parameters = {self.namespace: {}}
            for node in self.parameters:
                ros_parameters[self.namespace].update({
                    node: {
                        'ros__parameters': self.parameters[node]
                    }
                })
        else:
            ros_parameters = {}
            for node in self.parameters:
                ros_parameters.update({
                    node: {
                        'ros__parameters': self.parameters[node]
                    }
                })
        return ros_parameters

    def read(self) -> None:
        file_contents = read_yaml(self.full_path)

        for node in file_contents:
            self.parameters.update({node: file_contents[node]['ros__parameters']})

    def update(self, parameters: dict) -> None:
        for node in parameters:
            if node in self.parameters:
                flat_parameters = flatten_dict(parameters[node])
                self_flat_parameters = flatten_dict(self.parameters[node])
                for param in flat_parameters:
                    self_flat_parameters[param] = flat_parameters[param]
                self.parameters[node] = self_flat_parameters


class MoveItParamFile(ParamFile):
    def __init__(self,
                 name: str,
                 node: str = 'node_name',
                 namespace: str = '',
                 path: str = 'config',
                 package: Package = None,
                 parameters: dict = {}
                 ) -> None:
        super().__init__(name, namespace, path, package, parameters)
        self.node = node

    def directory(self) -> str:
        return os.path.dirname(self.full_path)

    def to_ros_parameters(self) -> dict:
        self.add_node_header()
        if self.namespace:
            return {self.namespace: {self.node: {'ros__parameters': self.parameters[self.node]}}}
        else:
            return {self.node: {'ros__parameters': self.parameters[self.node]}}

    def add_node_header(self) -> dict:
        if self.node in self.parameters:
            return
        else:
            self.parameters = {self.node: self.parameters}

    def read(self) -> None:
        self.parameters.update(read_yaml(self.full_path))

    def update(self, parameters: dict) -> None:
        self.parameters = unflatten_dict(merge_dict(
            flatten_dict(parameters),
            flatten_dict(self.parameters)))

    def add_header(self, header: str) -> None:
        self.parameters = {header: self.parameters}

    def replace(self, items: dict) -> None:
        self.parameters = replace_dict_items(self.parameters, items)

    def __add__(self, other):
        self.update(other.parameters)
        return self


class BashFile():
    """
    A bash file we can source.

    :param filename: The name of the file or the absolute path to the file
    :param path: The absolute or relative directory containing the file if filename
        is not a complete path. package must be specified if path is not absolute
    :param package: The ROS package that contains path if it is not absolute
    """

    def __init__(self,
                 filename: str,
                 path: str = None,
                 package: Package = None,
                 ) -> None:
        self.package = package
        self.path = path
        self.file = filename

    @property
    def full_path(self):
        if self.package:
            return os.path.join(
                get_package_share_directory(self.package.name), self.path, self.file)
        elif self.path:
            return os.path.join(self.path, self.file)
        else:
            return self.file


class GenerationDisabled(Exception):
    """The robot configuration explicitly disables file generation."""


class BaseGenerator():
    SENSORS_PATH = 'sensors/'
    PLATFORM_PATH = 'platform/'
    PLATFORM_EXTRAS_PATH = 'platform-extras/'
    MANIPULATORS_PATH = 'manipulators/'
    LAUNCH_PATH = 'launch/'
    PARAM_PATH = 'config/'

    def __init__(self,
                 setup_path: str = '/etc/clearpath/') -> None:
        # Define paths
        self.config_path = os.path.join(setup_path, 'robot.yaml')
        if not os.path.exists(self.config_path):
            raise FileNotFoundError(f'Config path {self.config_path} does not exist')

        self.setup_path = setup_path
        self.sensors_params_path = os.path.join(
            self.setup_path, self.SENSORS_PATH, self.PARAM_PATH)
        self.sensors_launch_path = os.path.join(
            self.setup_path, self.SENSORS_PATH, self.LAUNCH_PATH)
        self.platform_params_path = os.path.join(
            self.setup_path, self.PLATFORM_PATH, self.PARAM_PATH)
        self.platform_launch_path = os.path.join(
            self.setup_path, self.PLATFORM_PATH, self.LAUNCH_PATH)
        self.platform_extras_launch_path = os.path.join(
            self.setup_path, self.PLATFORM_EXTRAS_PATH, self.LAUNCH_PATH)
        self.manipulators_params_path = os.path.join(
            self.setup_path, self.MANIPULATORS_PATH, self.PARAM_PATH)
        self.manipulators_launch_path = os.path.join(
            self.setup_path, self.MANIPULATORS_PATH, self.LAUNCH_PATH)

        # Packages
        self.pkg_clearpath_common = Package('clearpath_common')
        self.pkg_clearpath_manipulators = Package('clearpath_manipulators')
        self.pkg_clearpath_platform_description = Package('clearpath_platform_description')
        self.pkg_clearpath_sensors_description = Package('clearpath_sensors_description')
        self.pkg_clearpath_manipulators_description = Package('clearpath_manipulators_description')

        # Read YAML
        self.config = read_yaml(self.config_path)
        # Parse YAML into config
        self.clearpath_config = ClearpathConfig(self.config)
        if not self.clearpath_config.system.enable_generation:
            raise GenerationDisabled(f'Generation disabled by {self.config_path}; skipping.')

        self.serial_number = self.clearpath_config.serial_number
        self.platform_model = self.clearpath_config.platform.get_platform_model()
        self.namespace = self.clearpath_config.system.namespace

    # This method should be overwritten by the child class
    def generate(self) -> None:
        raise NotImplementedError()

    @staticmethod
    def get_args():
        # Get options
        try:
            last_arg_index = sys.argv.index('--ros-args')
        except ValueError:
            last_arg_index = len(sys.argv)
        argv = sys.argv[1:last_arg_index]

        parser = argparse.ArgumentParser()
        parser.add_argument(
            '-s',
            '--setup_path',
            type=str,
            action='store',
            dest='setup_path',
            default='/etc/clearpath',
            help='Setup path, i.e. the directory containing robot.yaml. Default: /etc/clearpath',
        )

        args = parser.parse_args(argv)
        return args.setup_path
