# Seeed B601-DM

默认使用 `Seeed-B601-DM` 与标准夹爪，工具坐标系为 `end_link`，安装软指时可选 `Seeed-B601-DM-Soft` 与估算的 `soft_gripper_tcp`，两个 Profile 对应同一类设备，分别保存配置与验收记录，切换前断开原会话

两个版本只控制从 `base_link` 出发的 `joint1` 至 `joint6`，动力学将夹指锁在中立位，模型不会随实机开度更新，夹爪电机 7 不参与主臂控制，两个 Profile 均提供可选的 ROS2 Control 和 MoveIt 入口

初次打开为离线模式，两款装配使用同一套六轴 MIT 增益，重力确认和接入记录按装配分别保存，停放默认关闭，连接设备前需核对实际装配、设备路径、反馈 ID、编码量程、方向、零位和动作限制

## 接入和验收

接入流程分别显示当前路径的参数齐备度和接入检查进度，两个机型预设均提供 MIT 七个必需任务的基础配置，操作员记录与实测证据仅由当前设备产生

| 项目 | 预置内容 | 留给实机核对的部分 |
| --- | --- | --- |
| 关节和通信 | 六轴顺序、驱动型号、发送及反馈 ID、串口桥 921600 波特率 | 设备路径、接线、反馈、逐轴方向和零点 |
| 模型和重力 | 重力向量沿负 Z 轴，大小 9.81 m/s²，六轴补偿倍率为 1 | 安装方向、夹爪、负载、重力残差与拖拽释放 |
| 保持和运动 | 共用的 MIT 增益及基础运动限制 | 逐轴保持、跟踪、停止、失能、故障恢复和上层接管 |
| CSP 与停放 | 保留独立路径，零位只作为模型参考，停放默认关闭 | 跟踪容差、外力和导纳标定、停放路径及支撑条件 |

[官方控制示例](https://github.com/Seeed-Projects/reBotArm_control_py/blob/131dcf2c252802be54903e3f14c3222e16ce4125/config/rebotarm_dm.yaml) 的前三轴 MIT 阻尼为 8，超过本项目达妙协议支持的 5，内置配置采用 B601-DM-Soft 的刚性、柔性和拖拽增益，POS_VEL 的电机环参数与 MIT 增益、导纳参数分开配置

## 可选上层接入

使用项目的 ROS2 适配层时，两版共用 200 Hz 六轴控制器，按 Profile 加载各自 Xacro、URDF、SRDF 和工具坐标系，ROS 模型将两指固定在中立位，原始 URDF 不变

MoveIt 的 `arm` 组采用 [Seeed 规划限制](https://github.com/Seeed-Projects/reBotArmController_ROS2/blob/4a2b31b569d7856ea310b90f24f7de82374dbc75/src/rebotarm_moveit_config/config/joint_limits.yaml)，每轴速度上限 1 rad/s、加速度上限 1 rad/s²，两项默认缩放均为 0.2

两款内置 Profile 的 `safety_policy.max_acc` 初值均取六轴规划上限 1 rad/s²，用于 Core 关节参考和轨迹限幅，硬件峰值需另行核实，MoveIt 的 0.2 缩放仅用于规划

已修改过的本地配置保留原值，可在「参数配置 → 运动边界」将高于参考值的关节下调至 1 rad/s²，再审阅并保存，已连接的会话沿用原参数

MoveIt 在原有 SRDF 上仅对固定装配补充腕端相邻接触和标准夹爪固定中立位的齿条接触，保留非相邻干涉检测，原生模型仍显示齿条接触

独立版可在「上层集成 → RL 适配」用当前预览姿态或模型零位对照正运动学和雅可比矩阵，运行时不需要 ROS2

## 电机与量程

两版均按 [Seeed B601-DM 的 V4 物料清单](https://github.com/Seeed-Projects/reBot-DevArm/blob/15a080e22dd70275007104c50e4ba69719f5afb7/hardware/reBot_B601_DM/readme.md) 配置，J1–J3 的目标型号为 [DM-J4340P-2EC V1.1](https://www.damiaokeji.com/index.php?c=show&id=134)，J4–J6 为 DM4310，版本来自目标配置，软件未自动识别实机型号

| 关节 | 离线型号 | PMAX（rad） | VMAX（rad/s） | TMAX（N·m） |
| --- | --- | ---: | ---: | ---: |
| J1–J3 | [DM4340P](https://files.seeedstudio.com/wiki/robotics/projects/rebot_arm/DM4340P_Default_Parameters.txt) | 12.5 | 10 | 28 |
| J4–J6 | [DM4310](https://files.seeedstudio.com/wiki/robotics/projects/rebot_arm/DM4310_Default_Parameters.txt) | 12.5 | 30 | 10 |

表中为 Seeed 参数快照提供的协议编解码初值，连接时逐轴读取设备量程，实际执行还受 URDF、硬件能力和控制策略共同约束，例如 J1–J3 的协议 TMAX 为 28 N·m，目标型号的标称峰值扭矩为 40 N·m，模型中的关节力矩上限为 27 N·m，不能用物理峰值替换协议量程或上调控制限值

## 模型来源与修改

Hardware Design © 2026 Seeed Studio Co., Ltd

- 标准模型原样取自 [Seeed reBot-DevArm 的 DM 目录](https://github.com/Seeed-Projects/reBot-DevArm/tree/15a080e22dd70275007104c50e4ba69719f5afb7/Rebot_Arm_description/DM)，两份 URDF 共用内容相同的网格，仅收录实际引用的文件
- 软指模型由本项目于 2026-11-29 在上述标准模型基础上按 [Seeed 软指装配资料](https://github.com/Seeed-Projects/reBot-DevArm/tree/15a080e22dd70275007104c50e4ba69719f5afb7/hardware/reBot_B601_DM/3D_Printed_Parts/Soft_Gripper) 修改，替换夹指网格与惯量，增加固定 TCP，2026-12-12 加入两版配置与碰撞排除对，按滑块孔位修正软指朝向和惯量，模型和衍生文件使用随附的 [CERN-OHL-W-2.0](LICENSE-CERN-OHL-W-2.0.txt)
- 软指以三孔定位并假设安装面与原夹指根部重合，PLA 安装座按实心、TPU95 软指按 30% 等效填充估算，包含滑块与紧固件后约 70.029 g/侧，刚性碰撞模型未模拟形变，详细假设与源文件摘要见 [惯量估算](model/inertial-estimates.json)
- 安装座的 10 × 15 mm 四孔组与滑块安装面配准，两侧夹指均沿 `end_link` 的正 X 方向伸出，URDF 的 `origin` 对软指与安装座的显示和碰撞网格应用同一变换，原滑块、齿条和限位件保持原位
- 以中立位两片指腹内侧平面的中点估算 `soft_gripper_tcp`，在 `end_link` 中为 `[0.02383, 0, 0] m`，原先基于反向装配的 TCP 及其派生目标需重新核对，实际装配、行程、工作点与负载仍需测量
- 电机分组和反馈 ID 参考 [Seeed 控制示例](https://github.com/Seeed-Projects/reBotArm_control_py/blob/131dcf2c252802be54903e3f14c3222e16ce4125/config/rebotarm_dm.yaml)，可用 `--serial-port` 覆盖默认设备

## 碰撞模型

两个版本均排除底座至 `link5` 沿途的五对相邻装配接触，保留底座与 `link2`、`link3` 的非相邻干涉检测，不按姿态样本批量忽略碰撞

两个版本均排除左右滑块与夹爪底座的导轨接触，标准版中立位的交叉齿条仍有重叠，保留该提示

软指版分别保留滑块和软指总成检查七组姿态，只有滑块与底座导轨接触，安装座和软指未与底座或腕部相交，保留两侧夹指与 `link6` 的干涉检测
