// RL 的 Eigen 插件必须在首次包含 Eigen 前声明
#include <rl/mdl/Kinematic.h>
#include <rl/mdl/Fixed.h>
#include <rl/mdl/Frame.h>
#include <rl/mdl/Prismatic.h>
#include <rl/mdl/Revolute.h>
#include <rl/mdl/World.h>

#include "serial_arm/rl/kinematics.hpp"
#include "serial_arm/config/config.hpp"

#include <urdf_parser/urdf_parser.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace serial_arm::robotics_library {
namespace {

using Chain = std::vector<urdf::JointConstSharedPtr>;

Chain extract_chain(const DynamicsCfg& cfg) {
    const auto robot = urdf::parseURDFFile(cfg.urdf_path);
    if(!robot) throw std::invalid_argument("Cannot load URDF " + cfg.urdf_path);
    auto link = robot->getLink(cfg.tool_frame);
    const auto base = robot->getLink(cfg.base_frame);
    if(!base || !link || base == link) {
        throw std::invalid_argument("Expected distinct URDF base and tool links");
    }
    if(robot->joints_.size() + 1 != robot->links_.size()) {
        throw std::invalid_argument("URDF links must form a tree");
    }

    Chain chain;
    while(link != base) {
        if(!link || !link->parent_joint || chain.size() >= robot->joints_.size()) {
            throw std::invalid_argument("Tool link is not a descendant of the base link");
        }
        const auto& joint = link->parent_joint;
        if(joint->mimic || (joint->type != urdf::Joint::FIXED && joint->type != urdf::Joint::REVOLUTE &&
                           joint->type != urdf::Joint::CONTINUOUS && joint->type != urdf::Joint::PRISMATIC)) {
            throw std::invalid_argument("Unsupported or dependent joint on tool path " + joint->name);
        }
        chain.push_back(joint);
        link = link->getParent();
    }
    std::reverse(chain.begin(), chain.end());
    return chain;
}

std::shared_ptr<rl::mdl::Fixed> make_origin(const urdf::Joint& joint) {
    const auto& pose = joint.parent_to_joint_origin_transform;
    const auto& r = pose.rotation;
    const Eigen::Quaterniond rotation(r.w, r.x, r.y, r.z);
    const Eigen::Vector3d translation(pose.position.x, pose.position.y, pose.position.z);
    if(!translation.allFinite() || !std::isfinite(rotation.norm()) || rotation.norm() == 0) {
        throw std::invalid_argument("Invalid URDF joint origin " + joint.name);
    }
    auto origin = std::make_shared<rl::mdl::Fixed>();
    origin->x.translation() = translation;
    origin->x.linear() = rotation.normalized().toRotationMatrix();
    return origin;
}

std::shared_ptr<rl::mdl::Joint> make_joint(const urdf::Joint& joint) {
    if(joint.type == urdf::Joint::FIXED) {
        throw std::invalid_argument("Cannot control fixed joint " + joint.name);
    }
    const Eigen::Vector3d axis(joint.axis.x, joint.axis.y, joint.axis.z);
    const double length = axis.norm();
    if(!std::isfinite(length) || length == 0) {
        throw std::invalid_argument("Invalid URDF axis " + joint.name);
    }
    std::shared_ptr<rl::mdl::Joint> result;
    const bool linear = joint.type == urdf::Joint::PRISMATIC;
    if(linear) result = std::make_shared<rl::mdl::Prismatic>();
    else result = std::make_shared<rl::mdl::Revolute>();
    result->setName(joint.name);
    // RL 的运动子空间先角后线，构造函数预置的 Z 轴必须覆盖
    result->S.setZero();
    result->S.block<3, 1>(linear ? 3 : 0, 0) = axis / length;

    const auto& limits = joint.limits;
    if(joint.type == urdf::Joint::CONTINUOUS) {
        result->max(0) = std::acos(-1.0);
        result->min(0) = -result->max(0);
        result->wraparound(0) = true;
    } else {
        if(!limits || !std::isfinite(limits->lower) || !std::isfinite(limits->upper) || limits->lower > limits->upper) {
            throw std::invalid_argument("Invalid URDF position limits " + joint.name);
        }
        result->min(0) = limits->lower;
        result->max(0) = limits->upper;
    }
    if(limits) {
        if(!std::isfinite(limits->velocity) || limits->velocity < 0) {
            throw std::invalid_argument("Invalid URDF velocity limit " + joint.name);
        }
        result->speed(0) = limits->velocity;
    }
    return result;
}

}  // namespace

struct Kinematics::Impl {
    rl::mdl::Kinematic model;
    std::vector<std::size_t> rl_to_config;
};

Kinematics::Kinematics(const DynamicsCfg& cfg) : impl_(std::make_unique<Impl>()) {
    if(cfg.urdf_path.empty() || cfg.base_frame.empty() || cfg.tool_frame.empty() || cfg.joint_names.empty()) {
        throw std::invalid_argument("Expected URDF path, base link, tool link and controlled joints");
    }
    std::unordered_map<std::string, std::size_t> indices;
    for(std::size_t i = 0; i < cfg.joint_names.size(); ++i) {
        const auto& name = cfg.joint_names[i];
        if(name.empty() || !indices.emplace(name, i).second) {
            throw std::invalid_argument("Empty or duplicate controlled joint " + name);
        }
    }

    // RL 只把叶节点视为操作末端，按指定的工具路径建模，避免将夹爪或相机选作末端
    auto& kinematics = impl_->model;
    std::shared_ptr<rl::mdl::Frame> parent = std::make_shared<rl::mdl::World>();
    parent->setName(cfg.base_frame);
    kinematics.add(parent);
    for(const auto& joint : extract_chain(cfg)) {
        auto child = std::make_shared<rl::mdl::Frame>();
        child->setName(joint->child_link_name);
        kinematics.add(child);
        auto origin = make_origin(*joint);
        if(indices.count(joint->name)) {
            auto pivot = std::make_shared<rl::mdl::Frame>();
            kinematics.add(pivot);
            kinematics.add(origin, parent.get(), pivot.get());
            kinematics.add(make_joint(*joint), pivot.get(), child.get());
        } else {
            origin->setName(joint->name);
            kinematics.add(origin, parent.get(), child.get());
        }
        parent = child;
    }
    kinematics.update();
    for(std::size_t i = 0; i < kinematics.getJoints(); ++i) {
        const auto& name = kinematics.getJoint(i)->getName();
        impl_->rl_to_config.push_back(indices.at(name));
        indices.erase(name);
    }
    if(!indices.empty()) {
        throw std::invalid_argument("Controlled joint missing from base-to-tool path " + indices.begin()->first);
    }
    if(kinematics.getOperationalDof() != 1 || kinematics.getDof() != cfg.joint_names.size() ||
       kinematics.getDofPosition() != cfg.joint_names.size()) {
        throw std::runtime_error("Invalid RL chain dimensions");
    }
}

Kinematics::~Kinematics() = default;
Kinematics::Kinematics(Kinematics&&) noexcept = default;
Kinematics& Kinematics::operator=(Kinematics&&) noexcept = default;

rl::mdl::Kinematic& Kinematics::model() noexcept { return impl_->model; }

Eigen::VectorXd Kinematics::to_rl(const JointVector& positions) const {
    const auto& order = impl_->rl_to_config;
    if(positions.size() != order.size()) throw std::invalid_argument("Unexpected joint vector length");
    Eigen::VectorXd q(order.size());
    for(std::size_t i = 0; i < order.size(); ++i) q[i] = positions[order[i]];
    if(!q.allFinite()) throw std::invalid_argument("Non-finite joint positions");
    return q;
}

JointVector Kinematics::from_rl(const Eigen::VectorXd& positions) const {
    const auto& order = impl_->rl_to_config;
    if(positions.size() != static_cast<Eigen::Index>(order.size()) || !positions.allFinite()) {
        throw std::invalid_argument("Invalid RL joint vector");
    }
    JointVector q(order.size());
    for(std::size_t i = 0; i < order.size(); ++i) q[order[i]] = positions[i];
    return q;
}

KinematicsResult Kinematics::forward(const JointVector& positions) {
    auto& kinematics = impl_->model;
    kinematics.setPosition(to_rl(positions));
    kinematics.forwardPosition();
    // RL 用单位速度逐列计算 Jacobian，恢复调用者的关节速度和各坐标系速度
    const auto velocity = kinematics.getVelocity();
    kinematics.calculateJacobian(true);
    kinematics.setVelocity(velocity);
    kinematics.forwardVelocity();

    KinematicsResult result;
    result.pose.matrix() = kinematics.getOperationalPosition(0).matrix();
    const auto& jacobian = kinematics.getJacobian();
    result.jacobian.resize(6, jacobian.cols());
    for(std::size_t i = 0; i < impl_->rl_to_config.size(); ++i) {
        result.jacobian.col(impl_->rl_to_config[i]) = jacobian.col(i);
    }
    if(!result.pose.matrix().allFinite() || !result.jacobian.allFinite()) {
        throw std::runtime_error("Non-finite RL kinematics result");
    }
    return result;
}

}  // namespace serial_arm::robotics_library
