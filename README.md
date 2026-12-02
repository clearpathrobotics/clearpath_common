# clearpath_common

ROS 2 common packages for Clearpath Robotics platforms.

This repository provides the core platform bringup, control, diagnostics, robot description assets, and generator utilities used across Clearpath robotic platforms.

For supported platforms, sensors and manipulators plus additional details, please see:
<https://docs.clearpathrobotics.com/docs/ros/>

## Where this fits in the Clearpath ROS 2 stack

`clearpath_common` holds the platform-agnostic building blocks shared by both real robots
(`clearpath_robot`) and simulation (`clearpath_simulator`): the URDF descriptions, controllers,
diagnostics, and — importantly — the **common generator** that turns a parsed `robot.yaml` into
launch/description output.

```mermaid
flowchart LR
    yaml["robot.yaml"] --> config["clearpath_config<br/>YAML parser"]
    config --> genc["clearpath_generator_common<br/>(this repo)"]
    config --> genr["clearpath_generator_robot"]
    config --> geng["clearpath_generator_gz"]
    genc --> out["/etc/clearpath<br/>generated launch / params / description"]
    genr --> out
    geng --> out
    out --> common["clearpath_common description + control<br/>(this repo)"]
    out --> robot["clearpath_robot"]
    out --> sim["clearpath_simulator"]
    genc -. "expected output" .-> tests["clearpath_generator_tests"]
```

`clearpath_generator_common` is the shared generator base: `clearpath_generator_robot` and
`clearpath_generator_gz` build on it. Its generators and templates live under
[`clearpath_generator_common/clearpath_generator_common`](clearpath_generator_common/clearpath_generator_common)
and produce bash environment setup, robot description (URDF/xacro), the discovery server config,
and the manipulator SRDF.

## Packages

- `clearpath_common`: Metapackage for core common stack.
- `clearpath_bt_joy`: Bluetooth joystick watchdog. Monitors HID report-rate on `/dev/hidrawN` and publishes a stop flag when link quality drops below threshold. Only for PS5 at the moment.
- `clearpath_control`: Platform controllers, localization, and teleoperation launch files.
- `clearpath_customization`: Templates and generators for project bringup/description customization.
- `clearpath_description`: Clearpath URDF descriptions metapackage.
- `clearpath_diagnostics`: Diagnostic updater and aggregator launch/config.
- `clearpath_generator_common`: Common Python generator utilities and templates.
- `clearpath_manipulators`: Manipulator integration package.
- `clearpath_manipulators_description`: Manipulator description assets.
- `clearpath_mounts_description`: Mount description assets.
- `clearpath_platform_description`: Common platform meshes, URDF, and description launch.
- `clearpath_sensors_description`: Sensor description assets.

## Requirements

- Ubuntu with ROS 2 installed.
- `colcon` and standard ROS 2 build tools.
- A robot setup directory at `/etc/clearpath` (or a custom `setup_path`) for runtime configuration files. For more details, see [docs.clearpathrobotics.com](https://docs.clearpathrobotics.com/).

## Build

From your ROS 2 workspace root:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Mock Hardware

Launch the platform and configured manipulators using mock hardware instead of physical
drivers:

```bash
ros2 launch clearpath_mock_hardware mock.launch.py
```

The setup directory defaults to `~/clearpath/` and must contain `robot.yaml`. To use a
different setup directory:

```bash
ros2 launch clearpath_mock_hardware mock.launch.py setup_path:=/path/to/mock_setup
```

The launch file runs the common description and semantic-description generators, then the
mock launch and parameter generators before including the generated platform, manipulator,
sensor, and platform-extras service launch files.

- Mock hardware uses wall time; no Gazebo simulator or simulation clock is required.
- Sensors are not mocked yet.
- Manipulators configured in `robot.yaml` are brought up automatically with mock hardware
and their configured controllers under `<namespace>/manipulators`.
- MoveIt is started only
when enabled in the manipulator configuration.

Generation replaces generated files in the selected setup directory. Use a separate setup
directory from a physical robot. To launch previously generated mock files without regenerating:

```bash
ros2 launch clearpath_mock_hardware mock.launch.py generate:=false
```

### Mock platform integration tests

All nine Clearpath platforms have their mock bringup tested in the standard `colcon test` workflow:

- Each tests the default drivetrain without manipulators or sensors. `generic` is excluded
  because it defines no drivetrain hardware.
- Tests generate and launch each platform configuration, then verify controllers,
  hardware interfaces, wheel state, generated files, and clean process shutdown.
- Startup allows 180 seconds for generation and controller readiness; each bringup test
  has a 240-second overall timeout.
- Tests run serially with isolated ROS domains and per-run log directories. Failed-run
  artifacts are retained; successful ones are removed.
- A coverage assertion flags platform additions that are missing from the test matrix.

> Find the tests in the [test_platform_bringup.launch.py](clearpath_mock_hardware/test/test_platform_bringup.launch.py), [test_mock_launch.py](clearpath_mock_hardware/test/test_mock_launch.py), and [test_velocity_checks.py](clearpath_mock_hardware/test/test_velocity_checks.py).

### Velocity limit integration tests

Velocity limit launch tests are optional and disabled by default
(`CLEARPATH_MOCK_VELOCITY_TESTS=OFF`). The velocity-helper unit tests remain in the
standard `colcon test` workflow; enabling the option adds nine platform launch tests.

- CI opt-in: add the `ci:mock_velocity` PR label. Adding or removing it reruns CI;
  velocity tests run only on labeled PR runs, not pushes or scheduled runs.
- Platforms: DD100, DD150, DO100, DO150, J100, A200, A300, R100, and W200.
- Checks 40%-limit tracking, positive and negative saturation, and return to rest after
  command timeout. Verifies generated and active velocity, acceleration, feedback, and
  timeout parameters.
- Uses isolated mock command input and raw odometry. Tests run
  serially with a 330-second timeout per platform.
- Failed runs retain ROS logs, generated setup, and a `velocity_trace.csv` of commands
  and odometry.

Test files: [test_platform_bringup.launch.py](clearpath_mock_hardware/test/test_platform_bringup.launch.py),
[velocity_checks.py](clearpath_mock_hardware/test/velocity_checks.py), and
[test_velocity_checks.py](clearpath_mock_hardware/test/test_velocity_checks.py).

## Generator Tests

Changes to the generators in this repository (`clearpath_generator_common`) may affect the
generated output for launch files, parameter files, and descriptions. The
[clearpath_generator_tests](https://github.com/clearpathrobotics/clearpath_generator_tests)
repository versions the expected output and validates it through CI.

Before merging, ensure a corresponding branch with the **same name** exists in
`clearpath_generator_tests` with regenerated samples. See the
[Development Workflow](https://github.com/clearpathrobotics/clearpath_generator_tests#development-workflow)
section of `clearpath_generator_tests` for the full process.

## Documentation

- [Generators](https://docs.clearpathrobotics.com/docs/ros/config/generators) — how `clearpath_generator_common` turns `robot.yaml` into bash/description/launch/param files.
- [Robot YAML overview](https://docs.clearpathrobotics.com/docs/ros/config/yaml/overview) — the input configuration format.
- [Clearpath ROS 2 documentation](https://docs.clearpathrobotics.com/docs/ros/) — full platform documentation.

## License

BSD. See [LICENSE](LICENSE).
