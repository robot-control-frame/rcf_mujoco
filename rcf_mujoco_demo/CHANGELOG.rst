^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rcf_mujoco_demo
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.0.1 (2026-12-03)
------------------
* 首个版本：自包含的双关节 MuJoCo 示例（模型、URDF、配置与 launch）。
* 新增示例控制器 `SineController`（原 `SineJointController`，同时驱动 joint1_joint 与 joint2_joint）：通过 rcf_ros2 的 `rcf_hardware_interface::JointCommandHandle` 驱动
  `joint1_joint` 与 `joint2_joint`，在关节限位内做正弦往复运动（幅值与频率写死在源码中）。
* Contributors: 廖伦稼
