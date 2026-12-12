#pragma once

#include <memory>

#include <Eigen/Geometry>

#include "serial_arm/core/types.hpp"

namespace rl::mdl {
class Kinematic;
}

namespace serial_arm {
struct DynamicsCfg;
}

namespace serial_arm::robotics_library {

struct KinematicsResult {
    Eigen::Isometry3d pose;     ///< tool_frame 相对于 base_frame 的位姿
    Eigen::MatrixXd jacobian;   ///< TCP 处的线速度与角速度，以 base_frame 轴表达，列顺序与配置一致
};

/**
 * @brief 单条控制链的 RL 运动学模型
 *
 * base_frame 和 tool_frame 必须是 URDF Link
 * 路径上未选中的独立关节取中立位，其余支链不加入模型
 * 每个实例保留独立的 RL 状态，同一实例的访问应串行化
 */
class Kinematics {
public:
    explicit Kinematics(const DynamicsCfg& cfg);
    ~Kinematics();
    Kinematics(Kinematics&&) noexcept;
    Kinematics& operator=(Kinematics&&) noexcept;

    KinematicsResult forward(const JointVector& positions);

    /// 配置顺序与 RL 关节顺序间的转换，旋转轴使用 rad，移动轴使用 m
    Eigen::VectorXd to_rl(const JointVector& positions) const;
    JointVector from_rl(const Eigen::VectorXd& positions) const;

    /// 供 RL 求解器使用，保留原模型拓扑与基座变换，末端索引为 0
    /// 直接使用 RL 时，应先于 Eigen 头文件包含 <rl/mdl/Kinematic.h>
    rl::mdl::Kinematic& model() noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace serial_arm::robotics_library
