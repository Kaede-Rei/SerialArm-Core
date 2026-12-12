#pragma once

#include <rl/hal/CyclicDevice.h>
#include <rl/hal/JointPositionActuator.h>
#include <rl/hal/JointPositionSensor.h>
#include <rl/hal/JointTorqueSensor.h>
#include <rl/hal/JointVelocitySensor.h>
#include <serial_arm/runtime/control_runtime.hpp>

#include <functional>
#include <optional>

namespace serial_arm::robotics_library {

// Call from one serialized owner. The adapter never opens a bus, activates a
// robot or advances its control loop. Axis order and units follow RobotCfg
class JointDevice final : public ::rl::hal::CyclicDevice,
                          public ::rl::hal::JointPositionSensor,
                          public ::rl::hal::JointVelocitySensor,
                          public ::rl::hal::JointTorqueSensor,
                          public ::rl::hal::JointPositionActuator {
public:
    using SnapshotSource = std::function<RuntimeSnapshot()>;
    using PositionSink = std::function<bool(const JointPosCmd&, Robot::TimePoint)>;

    // A missing sink means observation only. An explicit sink must submit
    // through the owning runtime, which retains command arbitration and limits
    JointDevice(const RobotCfg& config, SnapshotSource source, PositionSink sink = {});
    JointDevice(const JointDevice&) = delete;
    JointDevice& operator=(const JointDevice&) = delete;

    void open() override;
    void close() override;
    void start() override;
    void stop() override;
    void step() override;

    ::rl::math::Vector getJointPosition() const override;
    ::rl::math::Vector getJointVelocity() const override;
    ::rl::math::Vector getJointTorque() const override;
    void setJointPosition(const ::rl::math::Vector& position) override;

    const std::vector<std::string>& joint_names() const noexcept { return names_; }
    std::uint64_t sequence() const noexcept { return sequence_; }

private:
    const JointState& measurement() const;
    void reset();

    std::vector<std::string> names_;
    SnapshotSource source_;
    PositionSink sink_;
    double state_timeout_s_, command_timeout_s_;
    std::uint64_t sequence_{0};
    std::optional<JointState> sample_;
    Robot::TimePoint sample_time_{};
    bool active_{false};
    struct Target { JointPosCmd command; Robot::TimePoint received_at; };
    std::optional<Target> pending_;
};

} // namespace serial_arm::robotics_library
