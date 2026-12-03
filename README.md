# rcf_mujoco

[English](README.en.md) | **简体中文**

基于 [MuJoCo](https://github.com/google-deepmind/mujoco) 的 `ros2_control` 仿真后端，让真实的 ros2_control
控制器、`controller_manager` 与资源管理流程直接跑在 MuJoCo 物理引擎上，同时复用 MuJoCo 自带的交互式查看器。

## 组成

| 包 | 说明 |
| --- | --- |
| `rcf_mujoco` | 启动 `controller_manager` 的可执行程序，用于替代标准的 `ros2_control_node`（见下文“与上游的差异”） |
| `rcf_mujoco_hardware` | `hardware_interface::SystemInterface` 插件 `rcf_mujoco_hardware/RcfMujocoHardware`，负责加载 MuJoCo 模型、步进物理、导出关节/IMU 接口并拉起查看器窗口 |
| `rcf_mujoco_demo` | 自包含的双关节机械臂示例：MuJoCo 模型、URDF、配置与 launch 文件 |

## 特性

- 使用标准 `ros2_control` 生命周期与资源管理，控制器代码与真机完全一致。
- 与 [rcf_ros2](https://github.com/robot-control-frame/rcf_ros2) 的控制模式一致
  （`BEGIN` / `POSITION` / `VELOCITY` / `EFFORT` / `PVT`），并复用其传动、关节限位与通用硬件抽象。
- 仿真时间由硬件组件提供：每次 `read()` 步进一次物理并发布 `/clock`，因此控制器可以使用 `use_sim_time`。
- 复用 MuJoCo `simulate` 查看器：模型加载、相机跟随、暂停/继续、可视化都在同一窗口内完成。
- 无控制器时，`BEGIN` 模式下的内置 PD 控制会让机器人保持在配置的初始姿态。

## 依赖

- ROS 2 Jazzy（其他发行版未测试）
- `mujoco_vendor >= 0.1.2`（提供 MuJoCo 库与 `simulate` 源码/CMake 目标）
- `libglfw3-dev`
- [rcf_ros2](https://github.com/robot-control-frame/rcf_ros2) >= 0.0.3（`rcf_common`、`rcf_hardware_interface`、
  `rcf_joint_limits_interface`、`rcf_transmission_interface` 等）

安装 ROS 依赖：

```bash
sudo apt install ros-jazzy-mujoco-vendor libglfw3-dev
```

> `rcf_ros2` 已登记到 rosdistro（0.0.3-1），但二进制包尚未进入 `packages.ros.org`，
> 因此目前需要从源码构建（见下文）。

## 安装（发布到软件源后）

```bash
# 节点 + 硬件插件（接入自己的机器人只需要这些）
sudo apt install ros-jazzy-rcf-mujoco

# 示例机器人（可选，会一并带上上面两个包与示例控制器）
sudo apt install ros-jazzy-rcf-mujoco-demo
```

安装后 `source /opt/ros/jazzy/setup.bash` 即可使用；示例机器人需要图形界面：

```bash
ros2 launch rcf_mujoco_demo bring_up.launch.py
```

> 目前尚未发布到 `packages.ros.org`，请先用下面的源码方式构建。发布脚本见
> [RELEASING.md](RELEASING.md)。

## 从源码构建

```bash
mkdir -p ~/ws_rcf/src
cd ~/ws_rcf/src
git clone https://github.com/robot-control-frame/rcf_mujoco.git
git clone https://github.com/robot-control-frame/rcf_ros2.git   # 二进制包发布前需要源码构建
cd ..
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

> `rcf_mujoco_demo` 依赖 `rcf_mujoco` 与 `rcf_mujoco_hardware`，都在本仓库里，`colcon build` 会一起编译。

## 快速开始

启动示例（需要图形界面，会弹出 MuJoCo 查看器窗口）：

```bash
ros2 launch rcf_mujoco_demo bring_up.launch.py
```

启动后可以检查：

```bash
ros2 topic echo /clock --once          # 仿真时间
ros2 topic list | grep -E 'joint_states|dynamic_joint_states|actuator_states'
ros2 control list_hardware_components  # 硬件组件状态
ros2 control list_controllers          # 应为 joint_state_broadcaster 与 joint2_sine_controller active
ros2 run tf2_tools view_frames         # 若需要检查 TF
```

查看 `/joint_states` 时关节状态应随仿真时间（`/clock`）推进，而不是系统时间。

### 示例控制器

demo 自带一个正弦运动控制器 `joint2_sine_controller`（插件名 `rcf_mujoco_demo/SineJointController`，
源码 [rcf_mujoco_demo/src/sine_joint_controller.cpp](rcf_mujoco_demo/src/sine_joint_controller.cpp)）。
它用 rcf_ros2 的 `rcf_hardware_interface::JointCommandHandle` 驱动 `joint1_joint` 和 `joint2_joint`，
每周期给两个关节各下发一次位置指令：

- 模式 `MODE_POSITION`，`cmd_position = A × sin(2π × 0.25 × t)` rad，其余指令清零；
- `joint1_joint` 幅值 0.5 rad，`joint2_joint` 幅值 1.0 rad，频率 0.25 Hz（4 s 一个来回）；
- 幅值、频率、关节名都直接写死在源码里，不做参数配置；
- 硬件的内置位置环跟踪该指令，超出 URDF / transmissions 限位时由硬件关节限位截断；
- 控制器依赖 rcf_ros2 的 `rcf_hardware_interface`。

控制器的 `type` 写在 `controller_manager.ros__parameters` 下的 `joint2_sine_controller.type`，`launch` 文件里的
`spawner` 据此加载插件。

启动后两个关节一起做正弦运动（`joint2_joint` 摆幅更大），可以直接在 MuJoCo 查看器中看到。
取消这个运动可以用：

```bash
ros2 control set_controller_state joint2_sine_controller inactive
```

## 接入自己的机器人

1. **MuJoCo 模型**：一组 `.xml` 模型文件，放到某个 ROS 2 包的 `share` 目录中（示例：`rcf_mujoco_demo/model/scene.xml`）。
   每个被控关节需要一个 `motor` 执行器，传感器使用 MuJoCo 的 `sensor` 元素（示例：`framequat` / `gyro` / `accelerometer`）。
2. **`mujoco_setup.yaml`**：指定模型、查看器与内置 PD 参数。

   ```yaml
   model:
     pkg: your_robot_mujoco    # 模型所在的 ROS 2 包
     file: model/scene.xml     # 相对该包 share 目录的路径
   rendering:
     track_link: base_link
     distance: 1.5
   joints_setup:
     your_joint:
       init_position: 0.0
       pos_pid: {p: 50.0, i: 0.0, d: 2.0, i_max: 0.0, i_min: 0.0, antiwindup: false}
       vel_pid: {p: 5.0, i: 0.0, d: 0.0, i_max: 0.0, i_min: 0.0, antiwindup: false}
   ```

3. **`transmissions.yaml`**：执行器到关节的映射与关节限位。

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

4. **`sensors.yaml`**：目前支持 IMU；`force_torque_sensors` 与 `gps_sensors` 尚未实现。

   ```yaml
   sensors:
     imus:
       body_imu:
         framequat: imu_quat
         gyro: imu_gyro
         accelerometer: imu_accel
     force_torque_sensors: {}
   ```

5. **URDF**：声明 `ros2_control` 硬件插件、三个配置文件的绝对路径（示例用 xacro 的 `$(find 包名)` 生成），
   以及每个关节要用到的接口。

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

   命令接口含义：

   | 接口 | 说明 |
   | --- | --- |
   | `control_mode` | `rcf_hardware_interface::ControlMode` 的数值：`BEGIN=-1`、`MODE_EFFORT=0`、`MODE_VELOCITY=1`、`MODE_POSITION=2`、`MODE_PVT=3` |
   | `cmd_position` / `cmd_velocity` / `cmd_effort` | 位置 / 速度 / 力矩指令（单位与 MuJoCo 模型一致：rad、rad/s、N·m） |
   | `cmd_v1` … `cmd_v3` | PVT 模式下的附加指令，含义由使用方的控制器约定 |

## 与上游 `ros2_control_node` 的差异

`rcf_mujoco` 可执行程序由 `controller_manager` 的 `ros2_control_node.cpp` 精简而来，主要区别是：

- 仿真时间来自硬件组件（`read()` 中步进物理并发布 `/clock`），因此循环先 `read()`，
  待 `/clock` 启动后再执行 `update()` / `write()`；上游等待时钟启动的逻辑会在此处死锁。
- 去掉了实时调度、内存锁定等与仿真无关的部分，保留 CPU 亲和性设置与超时（overrun）处理。

## 说明与限制

- **仿真速度**：每个控制周期步进一次物理，仿真的实时倍率约为 `rw_rate × timestep` 倍；
  `update_rate: 500`、`timestep: 0.002` 时仿真时间与墙钟时间大致 1:1。
- **暂停**：查看器中暂停（space）会停止物理步进，`/clock` 随之停止。
- **生命周期**：`on_deactivate()` 只暂停物理，查看器窗口与线程保留；`on_cleanup()` / `on_shutdown()` 关闭窗口。
- 目前仅支持一个 MuJoCo 模型、一个查看器窗口；力/力矩传感器与 GPS 传感器尚未实现。
- 只支持图形界面下的查看器，尚未提供无头（headless）模式。

## 故障排查

| 现象 | 处理 |
| --- | --- |
| `Headers and library have different versions` | `mujoco_vendor` 提供的 MuJoCo 头文件与库版本不一致，升级 `mujoco_vendor` 后重新编译 |
| `mujoco_vendor >= 0.1.2 is required` | 旧版本 `mujoco_vendor` 没有导出 `mujoco::libmujoco_simulate`，升级后重试 |
| 模型加载失败 | 检查 `model.pkg` / `model.file`，以及模型 `<include>` 的相对路径 |
| `... sensor ... not found in the MuJoCo model` | `transmissions.yaml` / `sensors.yaml` 中的名称与 MuJoCo 模型中的名称不一致 |
| 启动时 GLFW 报错 | 需要 X11/Wayland 图形环境；纯终端/容器内无法弹出查看器窗口 |
| spawner 报 `The 'type' param was not defined for 'joint_state_broadcaster'` | `control_node.yaml` 的 `controller_manager.ros__parameters` 下没有声明控制器类型；按示例补上 `joint_state_broadcaster: {type: joint_state_broadcaster/JointStateBroadcaster}` |
| `kdl_parser: root link base_link has an inertia` | KDL 不允许根 link 带惯性；把根 link 的 `<inertial>` 移到子 link 即可（示例 URDF 已处理） |

## 许可证

本项目使用 [Apache-2.0](LICENSE) 许可证。`rcf_mujoco` 与 `rcf_mujoco_hardware` 中的部分代码改编自
MuJoCo 与 ros2_control 项目，第三方归属见 [NOTICE](NOTICE)。

## 相关项目

- [ros2_control](https://github.com/ros-controls/ros2_control)
- [mujoco_vendor](https://github.com/pal-robotics/mujoco_vendor)
- [MuJoCo](https://github.com/google-deepmind/mujoco)
- [rcf_ros2](https://github.com/robot-control-frame/rcf_ros2)
