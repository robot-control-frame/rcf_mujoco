# rcf_mujoco

**English** | [简体中文](README.md)

A [MuJoCo](https://github.com/google-deepmind/mujoco) backend for `ros2_control`: real ros2_control
controllers, `controller_manager` and the resource manager run directly on the MuJoCo physics engine,
reusing MuJoCo's own interactive viewer for visualization.

## Packages

| Package | Description |
| --- | --- |
| `rcf_mujoco` | Executable that starts the `controller_manager`; replaces the standard `ros2_control_node` (see “Differences from upstream”) |
| `rcf_mujoco_hardware` | `hardware_interface::SystemInterface` plugin `rcf_mujoco_hardware/RcfMujocoHardware`; loads the MuJoCo model, steps the physics, exports joint/IMU interfaces and starts the viewer |
| `rcf_mujoco_demo` | Self-contained two-joint arm demo: MuJoCo model, URDF, configuration files and launch file |

## Features

- Standard `ros2_control` lifecycle and resource management; controller code is identical to real hardware.
- Same control modes as [rcf_ros2](https://github.com/robot-control-frame/rcf_ros2)
  (`BEGIN` / `POSITION` / `VELOCITY` / `EFFORT` / `PVT`), reusing its transmissions, joint limits and
  hardware abstractions.
- Simulated time comes from the hardware component: every `read()` steps the physics once and publishes
  `/clock`, so controllers can run with `use_sim_time`.
- Reuses MuJoCo's `simulate` viewer for model loading, camera tracking, pause/resume and visualization.
- Without any controller loaded, the built-in PD controller in `BEGIN` mode holds the configured initial pose.

## Requirements

- ROS 2 Jazzy (other distributions are untested)
- `mujoco_vendor >= 0.1.2` (provides the MuJoCo library and the `simulate` sources / CMake targets)
- `libglfw3-dev`
- [rcf_ros2](https://github.com/robot-control-frame/rcf_ros2) >= 0.0.3 (`rcf_common`, `rcf_hardware_interface`,
  `rcf_joint_limits_interface`, `rcf_transmission_interface`, ...)

Install the ROS dependencies:

```bash
sudo apt install ros-jazzy-mujoco-vendor libglfw3-dev
```

> `rcf_ros2` is registered in rosdistro (0.0.3-1) but its binary packages are not available from
> `packages.ros.org` yet, so it has to be built from source for now (see below).


## Install (after the packages are in the ROS 2 repositories)

```bash
# Executable + hardware plugin (enough to use it with your own robot)
sudo apt install ros-jazzy-rcf-mujoco

# Demo robot (optional; pulls the two packages above plus the demo controller)
sudo apt install ros-jazzy-rcf-mujoco-demo
```

After installing, `source /opt/ros/jazzy/setup.bash`. The demo robot needs a graphical session:

```bash
ros2 launch rcf_mujoco_demo bring_up.launch.py
```

> The packages are not in `packages.ros.org` yet, use the source build below for now. See
> [RELEASING.md](RELEASING.md) for the release flow.

## Build from source

```bash
mkdir -p ~/ws_rcf/src
cd ~/ws_rcf/src
git clone https://github.com/robot-control-frame/rcf_mujoco.git
git clone https://github.com/robot-control-frame/rcf_ros2.git   # required until binaries are released
cd ..
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

> `rcf_mujoco_demo` depends on `rcf_mujoco` and `rcf_mujoco_hardware`, both in this repository, so
> `colcon build` builds all of them.

## Quick start

Run the demo (requires a graphical session; a MuJoCo viewer window is opened):

```bash
ros2 launch rcf_mujoco_demo bring_up.launch.py
```

Things worth checking:

```bash
ros2 topic echo /clock --once          # simulated time
ros2 topic list | grep -E 'joint_states|dynamic_joint_states|actuator_states'
ros2 control list_hardware_components  # hardware component state
ros2 control list_controllers          # joint_state_broadcaster and joint2_sine_controller should be active
```

`/joint_states` should advance with the simulated time (i.e. `/clock`), not with wall time.

### Demo controller

The demo ships a sine wave controller `joint2_sine_controller` (plugin `rcf_mujoco_demo/SineJointController`,
source [rcf_mujoco_demo/src/sine_joint_controller.cpp](rcf_mujoco_demo/src/sine_joint_controller.cpp)).
It drives `joint1_joint` and `joint2_joint` through the `rcf_hardware_interface::JointCommandHandle` of rcf_ros2
and writes one position command per joint per cycle:

- mode `MODE_POSITION`, `cmd_position = A * sin(2 pi * 0.25 * t)` rad, all other commands zeroed;
- `joint1_joint` uses an amplitude of 0.5 rad, `joint2_joint` of 1.0 rad, at 0.25 Hz (one cycle every 4 s);
- amplitude, frequency and joint names are hard-coded on purpose, there are no parameters to configure;
- the built-in position loop of the hardware tracks the commands, and the hardware joint limits clamp them to the
  URDF / transmissions limits;
- the controller depends on `rcf_hardware_interface` from rcf_ros2.

The controller `type` goes under `controller_manager.ros__parameters` as `joint2_sine_controller.type`, and the
`spawner` in the launch file loads the plugin from there.

After launch both joints oscillate (with a larger swing on `joint2_joint`), visible in the MuJoCo viewer. To stop
the motion:

```bash
ros2 control set_controller_state joint2_sine_controller inactive
```

## Using your own robot

1. **MuJoCo model**: one or more `.xml` files shipped in the `share` directory of a ROS 2 package
   (example: `rcf_mujoco_demo/model/scene.xml`). Every controlled joint needs a `motor` actuator, and
   sensors are MuJoCo `sensor` elements (example: `framequat` / `gyro` / `accelerometer`).
2. **`mujoco_setup.yaml`**: model, viewer and built-in PD gains.

   ```yaml
   model:
     pkg: your_robot_mujoco    # ROS 2 package that ships the model
     file: model/scene.xml     # path relative to that package's share directory
   rendering:
     track_link: base_link
     distance: 1.5
   joints_setup:
     your_joint:
       init_position: 0.0
       pos_pid: {p: 50.0, i: 0.0, d: 2.0, i_max: 0.0, i_min: 0.0, antiwindup: false}
       vel_pid: {p: 5.0, i: 0.0, d: 0.0, i_max: 0.0, i_min: 0.0, antiwindup: false}
   ```

3. **`transmissions.yaml`**: actuator-to-joint mapping and joint limits.

   ```yaml
   transmissions:
     your_joint_trans:
       type: rcf_transmission_interface/RcfSimpleTransmission
       actuator:
         your_joint_motor: {mechanical_reduction: 1.0}
       joint:
         your_joint:
           offset: 0.0
           limit: {lower: -3.0, upper: 3.0, velocity: 100.0, effort: 30.0}
   ```

4. **`sensors.yaml`**: IMUs are supported; `force_torque_sensors` and `gps_sensors` are not implemented yet.

   ```yaml
   sensors:
     imus:
       body_imu:
         framequat: imu_quat
         gyro: imu_gyro
         accelerometer: imu_accel
     force_torque_sensors: {}
   ```

5. **URDF**: declare the `ros2_control` hardware plugin, the absolute paths of the three configuration
   files (the demo generates them with xacro `$(find <package>)`), and the interfaces used by every joint.

   ```xml
   <ros2_control name="RcfMujocoSystem" type="system">
     <hardware>
       <plugin>rcf_mujoco_hardware/RcfMujocoHardware</plugin>
       <param name="mujoco_setup_config_path">/absolute/path/config/mujoco_setup.yaml</param>
       <param name="transmissions_config_path">/absolute/path/config/transmissions.yaml</param>
       <param name="sensors_config_path">/absolute/path/config/sensors.yaml</param>
     </hardware>
     <joint name="your_joint">
       <command_interface name="control_mode"/>
       <command_interface name="cmd_position"/>
       <command_interface name="cmd_velocity"/>
       <command_interface name="cmd_effort"/>
       <command_interface name="cmd_v1"/>
       <command_interface name="cmd_v2"/>
       <command_interface name="cmd_v3"/>
       <state_interface name="position"/>
       <state_interface name="velocity"/>
       <state_interface name="effort"/>
     </joint>
   </ros2_control>
   ```

   Command interfaces:

   | Interface | Meaning |
   | --- | --- |
   | `control_mode` | Value of `rcf_hardware_interface::ControlMode`: `BEGIN=-1`, `MODE_EFFORT=0`, `MODE_VELOCITY=1`, `MODE_POSITION=2`, `MODE_PVT=3` |
   | `cmd_position` / `cmd_velocity` / `cmd_effort` | Position / velocity / effort commands (units must match the MuJoCo model: rad, rad/s, N·m) |
   | `cmd_v1` … `cmd_v3` | Extra commands for PVT mode; their meaning is defined by the controller |

## Differences from upstream `ros2_control_node`

`rcf_mujoco` is a trimmed-down copy of `controller_manager`'s `ros2_control_node.cpp`:

- Simulated time originates from the hardware component (physics is stepped and `/clock` is published in
  `read()`), so the loop calls `read()` first and only runs `update()` / `write()` once `/clock` has started.
  Waiting for the clock as upstream does would deadlock here.
- Real-time scheduling and memory locking are removed (unrelated to simulation); CPU affinity and overrun
  handling are kept.

## Notes and limitations

- **Simulation speed**: physics is stepped once per control cycle, so simulated time advances at roughly
  `rw_rate × timestep` times real time (`update_rate: 500`, `timestep: 0.002` gives about 1:1).
- **Pause**: pressing space in the viewer stops stepping the physics, and `/clock` stops with it.
- **Lifecycle**: `on_deactivate()` only pauses the physics but keeps the viewer window and thread alive;
  `on_cleanup()` / `on_shutdown()` close the window.
- Only one MuJoCo model / one viewer window is supported; force/torque and GPS sensors are not implemented.
- The viewer requires a graphical session; there is no headless mode yet.

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| `Headers and library have different versions` | The MuJoCo headers and library from `mujoco_vendor` mismatch; upgrade `mujoco_vendor` and rebuild |
| `mujoco_vendor >= 0.1.2 is required` | Older `mujoco_vendor` does not export `mujoco::libmujoco_simulate`; upgrade it |
| Model fails to load | Check `model.pkg` / `model.file` and the relative paths of `<include>` files |
| `... sensor ... not found in the MuJoCo model` | Names in `transmissions.yaml` / `sensors.yaml` do not match the MuJoCo model |
| GLFW error at startup | A X11/Wayland session is required; the viewer cannot be opened from a plain terminal/container |
| spawner fails with `The 'type' param was not defined for 'joint_state_broadcaster'` | The controller type is not declared under `controller_manager.ros__parameters` in `control_node.yaml`; add `joint_state_broadcaster: {type: joint_state_broadcaster/JointStateBroadcaster}` as in the example |
| `kdl_parser: root link base_link has an inertia` | KDL does not accept a root link with inertia; move the root `<inertial>` to a child link (the example URDF already does this) |

## License

[Apache-2.0](LICENSE). Parts of `rcf_mujoco` and `rcf_mujoco_hardware` are derived from MuJoCo and
ros2_control; see [NOTICE](NOTICE) for the third-party attributions.

## Related projects

- [ros2_control](https://github.com/ros-controls/ros2_control)
- [mujoco_vendor](https://github.com/pal-robotics/mujoco_vendor)
- [MuJoCo](https://github.com/google-deepmind/mujoco)
- [rcf_ros2](https://github.com/robot-control-frame/rcf_ros2)
