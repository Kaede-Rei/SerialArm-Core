#pragma once

#include "serial_arm/robot.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <string>

namespace serial_arm {

struct JointMotionStatus {
    std::uint64_t id{0};
    std::string state{"idle"};
    JointVector target,position_tolerance,velocity_tolerance;
    std::vector<std::string> units;
    bool reference_complete{false};
    bool target_reached{false};
    JointVector position_error;
    double settled_s{0.0};
    std::string reason;
};

// A stationary interval depends only on measured positions and receive times
// Point targets and operator verification have separate completion rules
class JointStabilityWindow {
public:
    struct Reading { bool valid{}, fresh{}, settled{}; double dt{}; };
    void configure(std::size_t n,const std::vector<std::string>& joint_types) {
        positions_.resize(n);
        position_tolerance_.resize(n);
        velocity_tolerance_.resize(n);
        for(std::size_t i=0;i<n;++i) {
            const bool linear=i<joint_types.size()&&joint_types[i]=="prismatic";
            position_tolerance_[i]=linear?0.0001:0.001;
            velocity_tolerance_[i]=linear?0.001:0.01;
        }
        reset();
    }
    void reset() {
        last_stamps_.clear();
        for(auto& history:positions_)history.clear();
        settled_=false;
    }
    const JointVector& position_tolerance() const {return position_tolerance_;}
    const JointVector& velocity_tolerance() const {return velocity_tolerance_;}
    bool settled() const {return settled_;}
    Reading update(const RobotCycleOutput& cycle,double max_age_ms) {
        const auto n=positions_.size();
        const auto& stamps=cycle.actuator_state.feedback_received_ns;
        const auto& timing=cycle.actuator_state.feedback_timing_valid;
        if(!n || !std::isfinite(cycle.feedback_age_ms) || cycle.feedback_age_ms<0 ||
           cycle.feedback_age_ms>max_age_ms || stamps.size()!=n || timing.size()!=n ||
           cycle.joint_state.pos.size()!=n || cycle.joint_state.vel.size()!=n) {
            reset();return {};
        }
        bool duplicate=false,gap=false;
        for(std::size_t i=0;i<n;++i) {
            if(!timing[i] || !stamps[i] || !std::isfinite(cycle.joint_state.pos[i]) ||
               !std::isfinite(cycle.joint_state.vel[i])) {reset();return {};}
            if(last_stamps_.empty())continue;
            if(stamps[i]<last_stamps_[i]) {reset();return {};}
            duplicate|=stamps[i]==last_stamps_[i];
            gap|=static_cast<double>(stamps[i]-last_stamps_[i])>max_age_ms*1e6;
        }
        if(gap)reset();
        else if(duplicate) {
            if(stamps!=last_stamps_)settled_=false;
            return {true,false,settled_,0.};
        }
        const double dt=last_stamps_.empty()?0.:
            static_cast<double>(*std::min_element(stamps.begin(),stamps.end())-
                                *std::min_element(last_stamps_.begin(),last_stamps_.end()))/1e9;
        last_stamps_=stamps;
        bool settled=true;
        for(std::size_t i=0;i<n;++i) {
            const double q=cycle.joint_state.pos[i];
            auto& history=positions_[i];history.push_back({stamps[i],q});
            constexpr std::uint64_t window_ns=250000000;
            while(history.size()>2 && stamps[i]-history[1].stamp>=window_ns)history.pop_front();
            const double span_s=static_cast<double>(stamps[i]-history.front().stamp)/1e9;
            if(span_s<.25){settled=false;continue;}
            double sum_t=0,sum_q=0,sum_tt=0,sum_tq=0,lo=q,hi=q;
            for(const auto& sample:history) {
                const double t=static_cast<double>(sample.stamp-history.front().stamp)/1e9;
                sum_t+=t;sum_q+=sample.position;sum_tt+=t*t;sum_tq+=t*sample.position;
                lo=std::min(lo,sample.position);hi=std::max(hi,sample.position);
            }
            const double count=static_cast<double>(history.size()),denominator=count*sum_tt-sum_t*sum_t;
            const double speed=denominator>0?(count*sum_tq-sum_t*sum_q)/denominator:std::numeric_limits<double>::infinity();
            // Quantized raw velocity may be nonzero at rest, while an
            // oscillating position can produce a zero regression slope
            settled=settled&&std::abs(speed)<=velocity_tolerance_[i]&&
                hi-lo<=std::max(2*position_tolerance_[i],velocity_tolerance_[i]*span_s);
        }
        settled_=settled;
        return {true,true,settled,dt};
    }
private:
    struct PositionSample {std::uint64_t stamp;double position;};
    JointVector position_tolerance_,velocity_tolerance_;
    std::vector<std::uint64_t> last_stamps_;
    std::vector<std::deque<PositionSample>> positions_;
    bool settled_{false};
};

// Tracks a point-to-point request using the existing reference generator and
// measured cycles; it never generates commands or owns a control loop
class JointMotionTracker {
public:
    std::uint64_t begin(const JointVector& target,const std::vector<std::string>& joint_types) {
        status_=JointMotionStatus{};status_.id=++sequence_;status_.state="running";status_.target=target;
        window_.configure(target.size(),joint_types);
        status_.position_tolerance=window_.position_tolerance();
        status_.velocity_tolerance=window_.velocity_tolerance();
        for(std::size_t i=0;i<target.size();++i)
            status_.units.push_back(i<joint_types.size()&&joint_types[i]=="prismatic"?"m":"rad");
        was_settled_=false;return status_.id;
    }
    void reference_complete(bool complete) {if(status_.state=="running")status_.reference_complete=complete;}
    void finish(const std::string& state,const std::string& reason) {
        if(status_.state!="running")return;
        status_.state=state;status_.reason=reason;status_.settled_s=0.0;
    }
    void update(const RobotCycleOutput& cycle,double max_age_ms) {
        if(status_.state!="running")return;
        const auto reading=window_.update(cycle,max_age_ms);
        if(!reading.valid) {
            status_.settled_s=0;status_.position_error.clear();was_settled_=false;return;
        }
        if(!reading.fresh)return;
        status_.position_error.resize(status_.target.size());
        bool at_target=true;
        for(std::size_t i=0;i<status_.target.size();++i) {
            status_.position_error[i]=cycle.joint_state.pos[i]-status_.target[i];
            at_target=at_target&&std::abs(status_.position_error[i])<=status_.position_tolerance[i];
        }
        if(!status_.reference_complete||!reading.settled){status_.settled_s=0.0;was_settled_=false;return;}
        if(was_settled_)status_.settled_s+=reading.dt;
        else status_.settled_s=0.0;
        was_settled_=true;
        if(status_.settled_s>=0.15) {
            status_.state="completed";status_.target_reached=at_target;
            status_.reason=at_target?"target_reached":"settled_with_position_offset";
        }
    }
    const JointMotionStatus& status() const {return status_;}
private:
    JointMotionStatus status_;
    JointStabilityWindow window_;
    std::uint64_t sequence_{0};
    bool was_settled_{false};
};

struct TeachReplayPlan {
    std::string direction;
    int cycles{1},total_passes{1};
    bool first_reverse{false};
};
inline TeachReplayPlan teach_replay_plan(const std::string& direction,int cycles) {
    const bool cyclic=direction=="cycle"||direction=="contact_cycle";
    return {direction,cyclic?cycles:1,cyclic?2*cycles:1,
        direction=="reverse"||direction=="return"||direction=="contact_cycle"};
}
} // namespace serial_arm
