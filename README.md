# rcf_mujoco

在 MuJoCo 物理仿真里运行 RCF 机器人的 `ros2_control` 支撑包。

| 包 | 作用 |
|---|---|
| `rcf_mujoco` | 只包含一个 `rcf_mujoco` 可执行文件：带 CPU 亲和性/超时管理的 `controller_manager` 循环，用于在仿真里以固定周期驱动控制器。 |
| `rcf_mujoco_hardware` | `ros2_control` 的 `SystemInterface` 插件（`rcf_mujoco_hardware/RcfMujocoHardware`），把 MuJoCo 里的关节状态送进控制器、把控制指令写回仿真器，并复用 `rcf_*` 系列接口的限位、传动与控制模式逻辑。 |

## 依赖

- ROS 2 Jazzy
- `rcf_ros2` 提供的包：`rcf_common`、`rcf_hardware_interface`、`rcf_joint_limits_interface`、`rcf_standard_driver_interface`、`rcf_transmission_interface`
- `mujoco_vendor`（MuJoCo 本体）
- `libglfw3-dev`（MuJoCo 的 simulate 窗口）

```bash
rosdep install --from-paths . -y --ignore-src
```

## 编译

```bash
colcon build --symlink-install --packages-up-to rcf_mujoco rcf_mujoco_hardware
source install/setup.bash
```

## 使用

`rcf_mujoco_hardware` 通过 pluginlib 导出，在 URDF/xacro 的 `<ros2_control>` 段落里这样引用：

```xml
<plugin>rcf_mujoco_hardware/RcfMujocoHardware</plugin>
```

`rcf_mujoco` 只负责跑控制循环，模型文件、控制器参数由使用方（例如 `dameng_v1_mujoco`）提供：

```bash
ros2 launch dameng_v1_mujoco bring_up.launch.py
```

## 许可证

本项目采用 [Apache-2.0](LICENSE) 许可证，各软件包的 `package.xml` 中声明 `<license>Apache-2.0</license>`。

## CHANGELOG

变更记录见各包下的 `CHANGELOG.rst`。
