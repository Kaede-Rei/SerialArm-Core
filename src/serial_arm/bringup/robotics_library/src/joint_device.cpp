#include "serial_arm/rl/joint_device.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

namespace serial_arm::robotics_library {
namespace {
std::chrono::nanoseconds period(double hz) {
    const double ns = 1e9 / hz;
    if (!std::isfinite(ns) || ns < 1 || ns >= double(std::numeric_limits<std::int64_t>::max()))
        throw std::invalid_argument("Invalid control frequency");
    return std::chrono::nanoseconds(std::llround(ns));
}

bool valid(const JointVector& values, std::size_t size) {
    return values.size() == size &&
           std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

::rl::math::Vector vector_copy(const JointVector& values) {
    return Eigen::Map<const Eigen::VectorXd>(values.data(), values.size());
}

double seconds(Robot::Clock::duration duration) {
    return std::chrono::duration<double>(duration).count();
}
} // namespace

JointDevice::JointDevice(const RobotCfg& config, SnapshotSource source, PositionSink sink)
    : AxisController(config.joint_names.size()),
      CyclicDevice(period(config.runtime.ctrl_frequency_hz)),
      JointPositionSensor(config.joint_names.size()),
      JointVelocitySensor(config.joint_names.size()),
      JointTorqueSensor(config.joint_names.size()),
      JointPositionActuator(config.joint_names.size()),
      names_(config.joint_names), source_(std::move(source)), sink_(std::move(sink)),
      state_timeout_s_(config.safety.state_timeout_s), command_timeout_s_(config.safety.cmd_timeout_s) {
    const std::set<std::string> axes(names_.begin(), names_.end());
    if (!source_ || axes.empty() || axes.count("") || axes.size() != names_.size())
        throw std::invalid_argument("Expected a snapshot source and unique joint names");
    if (!std::isfinite(state_timeout_s_) || state_timeout_s_ <= 0 ||
        (sink_ && (!config.runtime.write_enabled || !std::isfinite(command_timeout_s_) || command_timeout_s_ <= 0)))
        throw std::invalid_argument("Invalid feedback timeout or position sink not permitted by configuration");
}

void JointDevice::reset() {
    pending_.reset();
    sample_.reset();
    active_ = false;
}

void JointDevice::open() {
    if (isConnected()) throw std::logic_error("RL adapter is already open");
    setConnected(true);
}

void JointDevice::start() {
    if (!isConnected() || isRunning()) throw std::logic_error("RL adapter must be open and stopped");
    reset();
    sequence_ = 0;
    setRunning(true);
}

void JointDevice::stop() {
    reset();
    setRunning(false);
}

void JointDevice::close() {
    stop();
    setConnected(false);
}

void JointDevice::step() {
    if (!isRunning()) throw std::logic_error("RL adapter is stopped");
    // Consume once, including on a failed read or a rejected reference
    const auto target = std::move(pending_);
    reset();
    const auto snapshot = source_();
    const auto now = Robot::Clock::now();
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
    const bool active = snapshot.state == RobotState::ACTIVE;
    const auto& output = active ? snapshot.cycle : snapshot.observation;
    if ((!active && snapshot.state != RobotState::INACTIVE) || snapshot.fault || !output ||
        !snapshot.sequence || snapshot.sequence <= sequence_ || !snapshot.monotonic_ns ||
        snapshot.monotonic_ns > static_cast<std::uint64_t>(now_ns))
        throw std::runtime_error("Expected a fresh Core measurement without a fault");

    const auto& status = output->actuator_state;
    if (status.online.size() != getDof() || status.err_code.size() != getDof() ||
        std::any_of(status.online.begin(), status.online.end(), [](auto value) { return !value; }) ||
        std::any_of(status.err_code.begin(), status.err_code.end(), [](int code) { return code != 0; }))
        throw std::runtime_error("Missing, offline or faulted actuator");

    const auto& state = output->joint_state;
    const double age = output->feedback_age_ms / 1000.0;
    if (!valid(state.pos, getDof()) || !valid(state.vel, getDof()) || !valid(state.tor, getDof()) ||
        !std::isfinite(age) || age < 0 || age > snapshot.monotonic_ns * 1e-9 ||
        age + (now_ns - snapshot.monotonic_ns) * 1e-9 > state_timeout_s_)
        throw std::runtime_error("Invalid, missing or expired joint feedback");

    sequence_ = snapshot.sequence;
    if (target) {
        if (!active || snapshot.source != MotionSource::NONE || status.enabled.size() != getDof() ||
            std::any_of(status.enabled.begin(), status.enabled.end(), [](auto value) { return !value; }) ||
            seconds(now - target->received_at) > command_timeout_s_ ||
            !sink_(target->command, now))
            throw std::runtime_error("Position reference expired, busy or rejected");
    }
    sample_time_ = Robot::TimePoint(std::chrono::nanoseconds(snapshot.monotonic_ns)) -
                   std::chrono::duration_cast<Robot::Clock::duration>(std::chrono::duration<double>(age));
    sample_ = state;
    active_ = active;
}

const JointState& JointDevice::measurement() const {
    if (!isRunning() || !sample_ || seconds(Robot::Clock::now() - sample_time_) > state_timeout_s_)
        throw std::logic_error("No current joint measurement");
    return *sample_;
}

::rl::math::Vector JointDevice::getJointPosition() const { return vector_copy(measurement().pos); }
::rl::math::Vector JointDevice::getJointVelocity() const { return vector_copy(measurement().vel); }
::rl::math::Vector JointDevice::getJointTorque() const { return vector_copy(measurement().tor); }

void JointDevice::setJointPosition(const ::rl::math::Vector& position) {
    pending_.reset();
    if (!sink_ || !active_) throw std::logic_error("No active position sink");
    measurement();
    if (position.size() != static_cast<Eigen::Index>(getDof()) || !position.allFinite())
        throw std::invalid_argument("Expected one finite position per joint");
    pending_ = Target{JointPosCmd{JointVector(position.data(), position.data() + position.size())}, Robot::Clock::now()};
}
} // namespace serial_arm::robotics_library
