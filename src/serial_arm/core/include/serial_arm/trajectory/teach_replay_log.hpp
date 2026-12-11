#pragma once

#include "serial_arm/robot.hpp"

#include <array>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>

namespace serial_arm::teach_record {

struct LoggedPass {
    std::size_t comparable{}, missing{}, dropped{}, joint_comparable{};
    JointVector accepted_feedback_max;
    std::optional<double> tcp_tracking_peak_m, tcp_contour_peak_m;
    bool ready{};
};
struct ReplayLogStatus {
    std::string path,error;
    std::size_t dropped{};
    std::map<int,LoggedPass> passes;
    bool ready{};
};

// One producer (after_step), one background writer. Only start/close may block
// for disk or model operations. The calling session serializes start/push/finish.
class ReplayLogger {
public:
    ReplayLogger();
    ~ReplayLogger();
    ReplayLogger(const ReplayLogger&)=delete;
    ReplayLogger& operator=(const ReplayLogger&)=delete;
    void start(const std::filesystem::path& directory,const std::string& plan_id,
               const std::string& session_id,const RobotCfg& cfg,
               std::optional<std::array<double,3>> tcp_in_tool);
    void push(std::uint64_t cycle_ns,std::uint64_t cycle,double source_s,int pass,bool reverse,
              std::size_t source_index,const std::string& event_id,const std::string& substate,
              const JointVector& q,const JointVector& v,const JointVector& a,const RobotCycleOutput& out);
    void finish() noexcept;
    void close();
    ReplayLogStatus status() const;
private:
    struct Impl;
    std::unique_ptr<Impl> state_;
};

} // namespace serial_arm::teach_record
