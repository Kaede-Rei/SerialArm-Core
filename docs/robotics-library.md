# Robotics Library 适配层

SerialArm-Core 通过可选的 C++17 库 `serial_arm::rl` 提供两种接入方式

- 从 Core 的 `DynamicsCfg` 建立 RL 运动学模型，用于正运动学、雅可比矩阵和外部 RL 求解器
- 用 RL HAL 的关节设备接口读取 `ControlRuntime` 快照，需要提交位置参考时由控制循环的所有者显式接入命令回调

Studio 和命令行使用第一种方式做离线对照，不连接电机，也不创建控制会话

## 安装

各预设默认关闭 RL，已安装含 `rl::mdl` 和 `rl::hal` 的 Robotics Library 开发包时，可在原有安装命令上加 `--with-rl`，自定义位置用 `--rl-prefix` 指定包含 `lib` 和 `include` 的安装目录，该选项会同时开启适配层

```bash
./install.sh --preset standalone --with-rl --with-python --robot dm_arm --yes
```

### 从源码准备 RL

已验证的上游版本为 [Robotics Library 91df9f2](https://github.com/roboticslibrary/rl/tree/91df9f231ba08dfd6c540edee2838d75508ca848)，报告版本号为 `0.7.0`，以下示例在仓库根目录执行，将依赖放在当前项目的私有目录，保留 Core 现有的 Pinocchio 等依赖

```bash
sudo apt-get install build-essential cmake git libboost-dev libeigen3-dev \
    libxml2-dev libxslt1-dev liburdfdom-dev nlohmann-json3-dev

sdk="$PWD/.install/deps/robotics-library-91df9f2"
src="$PWD/build/rl-src"
git clone https://github.com/roboticslibrary/rl.git "$src"
git -C "$src" checkout --detach 91df9f231ba08dfd6c540edee2838d75508ca848
cmake -S "$src" -B build/rl-sdk -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$sdk" -DRL_BUILD_HAL=ON -DRL_BUILD_MDL=ON \
    -DRL_BUILD_TESTS=OFF -DRL_BUILD_DEMOS=OFF -DRL_BUILD_EXTRAS=OFF \
    -DRL_BUILD_KIN=OFF -DRL_BUILD_PLAN=OFF -DRL_BUILD_SG=OFF \
    -DRL_BUILD_MDL_NLOPT=OFF -DRL_BUILD_HAL_LIBDC1394=OFF
cmake --build build/rl-sdk --parallel 2
cmake --install build/rl-sdk
./install.sh --preset standalone --with-python --robot dm_arm --rl-prefix "$sdk" --yes
```

安装器将开启 RL 的组件放在单独的 `-rl` 目录，重新安装原生组件时保留 `--with-rl` 或 `--rl-prefix`，只更新 Studio 可用 `--gui-only`，关闭 RL 可用 `--without-rl`

## 对照当前模型

启动 `./launch.sh` 并选择机械臂，进入「上层集成 → RL 适配」，确认当前控制链后点击「RL 离线对照」，默认对照模型零位，已有预览时使用当前预览姿态

也可以打开「模型查看」并展开「关节预览」，调整关节后直接点击「RL 离线对照」，运行控制会话时暂停对照

命令行支持 Profile 名称或直接指定 Core YAML，多控制链 Profile 要用 `--chain` 选择其中一条，省略 `--positions` 时使用零位

```bash
./.install/run serial_arm_rl_probe --profile DM-Arm
./.install/run serial_arm_rl_probe --profile Seeed-B601-DM --positions 0,-0.2,0.3,0,0,0
./.install/run serial_arm_rl_probe --profile Seeed-B601-DM-Soft --positions 0,-0.2,0.3,0,0,0
./.install/run serial_arm_rl_probe --help
```

输出 JSON 中的关节顺序与 Core 配置一致，转动关节用 rad，移动关节用 m，位姿为工具坐标系相对于基座的变换，四元数按 xyzw 排列，雅可比矩阵的前三行是 TCP 线速度，后三行是角速度，均沿基座轴表达

| 字段 | 含义 |
| --- | --- |
| `position_error_m` | 工具原点位置差的欧氏范数，单位 m |
| `rotation_error_rad` | 两姿态的最小旋转角，单位 rad |
| `jacobian_error` | 两个雅可比矩阵对应元素之差的最大绝对值 |
| `within_tolerance` | 三项误差都不超过 `1e-7` 时为真 |

退出码 `0` 表示通过，`1` 表示输入或计算失败，`2` 表示计算完成但误差超限，对照只检验同一模型的计算一致性，不能验证实际装配、零位或软指 TCP 的精度

## 在 C++ 中使用

先执行 `source .install/setup.bash`，在同一终端配置下游 CMake 项目

```cmake
cmake_minimum_required(VERSION 3.20)
project(arm_example LANGUAGES CXX)
find_package(serial_arm_rl CONFIG REQUIRED)
add_executable(arm_example main.cpp)
target_link_libraries(arm_example PRIVATE serial_arm::rl)
```

```cpp
#include <rl/mdl/Kinematic.h>
#include <serial_arm/rl/kinematics.hpp>
#include <serial_arm/config/robot_profile.hpp>
#include <serial_arm/config/config.hpp>
#include <iostream>

int main() {
    auto profile = serial_arm::load_robot_profile_core("Seeed-B601-DM-Soft");
    if (!profile) return 1;
    auto cfg = serial_arm::load_dynamics_cfg(profile->core_config_path);
    if (!cfg) return 1;
    serial_arm::robotics_library::Kinematics chain(*cfg);
    serial_arm::JointVector q(cfg->joint_names.size(), 0.0);
    auto result = chain.forward(q);
    std::cout << result.pose.matrix() << '\n' << result.jacobian << '\n';
}
```

适配层仅沿 URDF 中 `base_frame` 到 `tool_frame` 的路径建模，两端必须是 Link，路径支持固定、旋转、连续和直线关节，未选中的独立关节固定在零位，夹指等旁支不加入主链，路径上的 mimic 关节和路径外的受控关节会触发错误

直接使用 RL 求解器时，先于 Eigen 包含 `<rl/mdl/Kinematic.h>`，用 `chain.model()` 获取原生模型，操作末端索引为 0，使用 `to_rl(q)` 和 `from_rl(q_rl)` 在配置顺序与 RL 路径顺序之间转换，同一实例要串行访问并保持模型拓扑与基座变换不变

### 读取关节反馈与提交参考

`<serial_arm/rl/joint_device.hpp>` 中的 `JointDevice` 实现 RL HAL 周期设备、关节位置、速度、力矩传感器和位置执行器接口，构造时传入与运行时相同的 `RobotCfg` 和快照回调，默认只读

```cpp
using serial_arm::robotics_library::JointDevice;
JointDevice device(cfg, [&] { return runtime.snapshot(); });
device.open();
device.start();
// 每次 Core 更新快照后，由同一个串行执行者调用一次
device.step();
auto q = device.getJointPosition();
auto dq = device.getJointVelocity();
auto tau = device.getJointTorque();
// 结束读取时释放适配器状态
device.stop();
device.close();
```

`open/start/stop/close` 只改变适配器状态，连接、激活、停机和控制周期仍由 Core 的调用方管理，`step()` 在 INACTIVE 时读取 observation，在 ACTIVE 时读取 cycle，快照必须有递增序号、有效的单调时间和反馈年龄，重复、超时、离线或故障反馈会抛出异常并清除缓存

需要单次位置参考时，配置必须允许写入，构造函数第三个参数接收返回 bool 的回调，回调应将命令和提交时刻送入同一执行者的 `runtime.submit_reference(robot, cmd, now, serial_arm::MotionSource::POINT)`，并返回提交是否成功

`setJointPosition(q)` 只暂存一个目标，下一次 `step()` 检查新反馈、激活与使能状态、命令时效和运动来源后至多提交一次，失败时抛出异常并丢弃目标，调用方应处理异常并依据 Core 状态决定是否继续，接口不承担连续轨迹流或总线控制
