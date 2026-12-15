#pragma once

#include "serial_arm/dynamics/calibration_replay_supervisor.hpp"
#include "serial_arm/trajectory/plan.hpp"
#include "serial_arm/robot.hpp"

#include <chrono>
#include <memory>
#include <sstream>

namespace serial_arm::trajectory {

struct ArrivalLimits {
    JointVector position, velocity;
    double stable_s{}, timeout_s{}, feedback_timeout_s{}, max_dt_s{};
    std::array<bool,4> supplied{};
};

struct PassReview {
    std::size_t samples{}, missing{};
    JointVector request_nominal, nominal_accepted, accepted_feedback;
    JointVector motion_peak, endpoint_error, endpoint_speed;
    std::size_t outside_position{}, outside_velocity{};
};

inline void replay_scaled_state(State& q, double alpha, double d_alpha, double dd_alpha) {
    for(std::size_t j=0;j<q.q.size();++j) {
        q.jerk[j]=q.jerk[j]*alpha*alpha*alpha+3*q.a[j]*alpha*d_alpha+q.v[j]*dd_alpha;
        q.a[j]=q.a[j]*alpha*alpha+q.v[j]*d_alpha;
        q.v[j]*=alpha;
    }
}

// A rest-to-rest quintic change of multiplier. Its integral, not the
// end-of-tick multiplier, gives the exact advancement of the source clock.
struct ReplayRamp {
    double start{1},target{1},duration{},elapsed{};
    double fraction(double t) const {return duration>0?std::clamp(t/duration,0.,1.):1.;}
    double alpha(double t) const {
        double x=fraction(t);return start+(target-start)*x*x*x*(10+x*(-15+6*x));
    }
    double rate(double t) const {
        double x=fraction(t);return duration>0?(target-start)*30*x*x*(1-x)*(1-x)/duration:0.;
    }
    double acceleration(double t) const {
        double x=fraction(t);return duration>0?(target-start)*60*x*(1-x)*(1-2*x)/(duration*duration):0.;
    }
    double integral(double t) const {
        double x=fraction(t);
        return start*std::min(t,duration)+(target-start)*duration*x*x*x*x*(2.5+x*(-3+x))
            +target*std::max(0.,t-duration);
    }
    double advance(double dt) {
        const double before=integral(elapsed);
        elapsed+=dt;
        return integral(elapsed)-before;
    }
    bool changing() const {return elapsed<duration;}
};

class ReplaySession {
public:
    using Time=std::chrono::steady_clock::time_point;
    ReplaySession(std::shared_ptr<const ReplayPlan> p,ArrivalLimits limits,const JointVector& velocity,
                  const JointVector& acceleration,std::string id,bool compliant,bool reverse_first)
        : plan(std::move(p)),arrival(std::move(limits)),session_id(std::move(id)),first_reverse(reverse_first),
          max_velocity_(velocity),compliant_(compliant) {
        if(arrival.position.size()!=velocity.size() || arrival.velocity.size()!=velocity.size() ||
           !std::isfinite(arrival.stable_s) || arrival.stable_s<0 || !std::isfinite(arrival.timeout_s) ||
           arrival.timeout_s<=0 || arrival.feedback_timeout_s<=0 || arrival.max_dt_s<=0)
            throw std::invalid_argument("invalid replay arrival settings");
        for(std::size_t i=0;i<velocity.size();++i)
            if(!std::isfinite(arrival.position[i]) || arrival.position[i]<=0 ||
               !std::isfinite(arrival.velocity[i]) || arrival.velocity[i]<=0)
                throw std::invalid_argument("invalid per-axis replay arrival settings");
        if(!plan->endpoint_position.empty() && (plan->endpoint_position.size()!=velocity.size() ||
           std::any_of(plan->endpoint_position.begin(),plan->endpoint_position.end(),[](double v){return !std::isfinite(v) || v<=0;})))
            throw std::invalid_argument("invalid replay endpoint tolerance");
        for(const auto& b:plan->boundaries) {
            targets_.push_back(plan->at(b.time_s).state.q);
            if(b.pass_end) reviews.resize(std::max(reviews.size(),b.pass+1));
        }
        for(auto& review:reviews) {
            review.motion_peak.reserve(velocity.size());
            review.endpoint_error.reserve(velocity.size());
            review.endpoint_speed.reserve(velocity.size());
        }
        // Bound all candidate 1→0/0→1 transitions once. If a path consumes
        // the entire acceleration/jerk budget only the existing protective
        // stop is available; never assume residual braking authority.
        for(double duration=std::max(2*arrival.max_dt_s,.01);duration<=arrival.timeout_s;duration*=1.5) {
            bool possible=plan->peak_velocity.size()==velocity.size() && plan->peak_acceleration.size()==velocity.size();
            for(std::size_t j=0;possible && j<velocity.size();++j) {
                const double da=1.875/duration,dda=(10/std::sqrt(3.))/(duration*duration);
                possible=plan->peak_acceleration[j]+da*plan->peak_velocity[j]<=acceleration[j]*(1+1e-12);
                if(possible && !plan->max_jerk.empty()) possible=plan->peak_jerk[j]+3*da*plan->peak_acceleration[j]+
                    dda*plan->peak_velocity[j]<=plan->max_jerk[j]*(1+1e-12);
            }
            if(possible){ramp_s_=duration;break;}
        }
    }

    std::shared_ptr<const ReplayPlan> plan;
    ArrivalLimits arrival;
    std::string session_id,substate{"starting"},reason,detail;
    bool first_reverse{};
    double source_time{},wall_s{};
    std::optional<double> reference_end, arrived, dwell_end;
    std::vector<PassReview> reviews;
    std::size_t completed{};
    Frame requested;
    bool sent{};
    const char* timing_interruption{};
    bool active() const {return substate!="completed" && substate!="failed" && substate!="cancelled";}
    void fail(std::string why){substate="failed";reason=std::move(why);}
    void cancel(){substate="cancelled";reason="operator_cancelled";}

    // before_cycle owns sampling, after_step owns measurement/arrival decisions.
    // Both execute under the existing control serialization mutex.
    bool tick(Time now) {
        if(!active())return false;
        if(!started_) {started_=last_=now;substate="running";source_time=0;}
        wall_s=seconds(now,*started_);
        const double dt=seconds(now,*last_);last_=now;
        if(sent && seconds(now,last_fresh_.value_or(*started_))>arrival.feedback_timeout_s) {
            fail("replay_feedback_timeout");return false;
        }
        if(dt<0 || dt>arrival.max_dt_s) {
            if(plan->strict){fail("timed_replay_cycle_deadline_missed");return false;}
            overdue_=true;
        } else overdue_=false;
        const auto* previous=next_boundary();
        if(plan->strict && at_boundary_ && previous && !previous->require_arrival && !previous->pass_end &&
           wall_s+1e-12>=previous->time_s+previous->dwell_s) {
            // No measurement is needed to leave an unmarked, specified hold.
            // Sample the following span at its original wall time in this cycle.
            dwell_end=wall_s;pending_exit_=true;
        }
        if(pending_exit_) finish_boundary();
        if(!active())return false;
        const auto* boundary=next_boundary();
        if(boundary && source_time>=boundary->time_s && !at_boundary_) {
            at_boundary_=true;boundary_start_=wall_s;substate="waiting_for_arrival";
            if(boundary->pass_end && boundary->pass+1==reviews.size() && !reference_end) reference_end=wall_s;
        }
        if(at_boundary_) {
            if(boundary && (boundary->legacy_dwell || !boundary->require_arrival)) {
                if(!dwell_start_)dwell_start_=wall_s;
                substate="dwelling";
            }
            const double held=dwell_start_?std::max(0.,wall_s-*dwell_start_):0.;
            if(boundary && !plan->strict && !boundary->require_arrival && !boundary->pass_end && dwell_start_ &&
               held+1e-12>=boundary->dwell_s) {
                dwell_end=wall_s;pending_exit_=true;
            }
            if(!dwell_start_ && wall_s-boundary_start_>arrival.timeout_s){fail_at_boundary("replay_arrival_timeout");return false;}
            if(plan->strict)source_time=std::clamp(wall_s,boundary->time_s,boundary->time_s+boundary->dwell_s);
        } else if(soft_paused_) {
            if(plan->strict){fail("timed_replay_following_pause_required");return false;}
            substate="paused";
            if(wall_s-pause_start_>(compliant_?3.:1.2)){fail("replay_soft_recovery_timeout");return false;}
        } else if(!overdue_ && !first_tick_) {
            if(plan->strict)source_time=std::min(plan->duration_s,wall_s);
            else source_time=std::min(plan->duration_s,source_time+ramp_.advance(dt));
            if(boundary && source_time>=boundary->time_s) {
                source_time=boundary->time_s;at_boundary_=true;boundary_start_=wall_s;
                if(boundary->pass_end && boundary->pass+1==reviews.size() && !reference_end)reference_end=wall_s;
                substate="waiting_for_arrival";
            } else substate=ramp_.changing()?(ramp_.target==0?"decelerating":"resuming"):
                    ramp_.alpha(ramp_.elapsed)==0?"paused":"running";
        }
        first_tick_=false;
        requested=plan->at(source_time);
        if(at_boundary_ && boundary){
            requested.pass=boundary->pass;
            requested.source_index=boundary->source_index;
            requested.event_id=boundary->event_id;
            requested.holding=true;
            if(boundary->legacy_dwell && !dwell_start_)dwell_start_=wall_s;
        }
        if(overdue_)substate="cycle_overrun_hold";
        const bool hold=at_boundary_ || soft_paused_ || overdue_;
        // Latch deviations from the recorded clock separately from planned holds.
        if(!timing_interruption && plan->timing_policy=="recorded") {
            if(overdue_)timing_interruption="cycle_overrun_hold";
            else if(soft_paused_ || ramp_.changing() || ramp_.target==0)timing_interruption="tracking_recovery";
        }
        replay_scaled_state(requested.state,hold?0:ramp_.alpha(ramp_.elapsed),hold?0:ramp_.rate(ramp_.elapsed),
                            hold?0:ramp_.acceleration(ramp_.elapsed));
        sent=true;
        return true;
    }

    void observe(const RobotCycleOutput& out,Time now) {
        if(!active() || !sent)return;
        wall_s=seconds(now,*started_);
        const auto& stamps=out.actuator_state.feedback_received_ns;
        const auto& valid=out.actuator_state.feedback_timing_valid;
        const auto n=requested.state.q.size();
        bool usable=stamps.size()==n && valid.size()==n && out.joint_state.pos.size()==n && out.joint_state.vel.size()==n &&
            out.nominal_ref_pos.size()==n && out.accepted_ref_pos.size()==n &&
            std::isfinite(out.feedback_age_ms) && out.feedback_age_ms>=0 && out.feedback_age_ms<=1000*arrival.feedback_timeout_s;
        if(usable)for(std::size_t j=0;j<n;++j) usable=usable && valid[j] && stamps[j] &&
            std::isfinite(out.joint_state.pos[j]) && std::isfinite(out.joint_state.vel[j]);
        bool fresh=usable;
        if(fresh && !last_stamps_.empty())for(std::size_t j=0;j<n;++j)fresh=fresh && stamps[j]>last_stamps_[j];
        auto& review=reviews.at(requested.pass);
        if(!fresh) {
            if(!usable){
                stable_since_.reset();dwell_measure_.reset();
                if(next_boundary() && !next_boundary()->legacy_dwell && next_boundary()->require_arrival)restart_arrival();
            }
            ++review.missing;
            return;
        }
        last_fresh_=now;last_stamps_=stamps;
        ++review.samples;
        const auto update=[](JointVector& peak,const JointVector& a,const JointVector& b){
            if(peak.empty())peak.resize(a.size());
            for(std::size_t j=0;j<a.size();++j)peak[j]=std::max(peak[j],std::abs(a[j]-b[j]));
        };
        update(review.request_nominal,requested.state.q,out.nominal_ref_pos);
        update(review.nominal_accepted,out.nominal_ref_pos,out.accepted_ref_pos);
        update(review.accepted_feedback,out.accepted_ref_pos,out.joint_state.pos);
        if(!at_boundary_ && !requested.holding && !soft_paused_ && !overdue_)
            update(review.motion_peak,out.accepted_ref_pos,out.joint_state.pos);
        namespace supervisor=serial_arm::calibration_replay_supervisor;
        const double ratio=compliant_?1.5:1.;
        auto check=out.admittance_active ? supervisor::evaluate_reference_layers(requested.state.q,out.nominal_ref_pos,
            out.accepted_ref_pos,out.joint_state.pos,out.joint_state.vel,max_velocity_,ratio)
            : supervisor::evaluate(requested.state.q,out.joint_state.pos,out.joint_state.vel,max_velocity_,ratio);
        if(!check.valid || check.hard_violation) {
            std::ostringstream why;why<<"replay_hard_following:axis="<<check.worst_joint<<" source="<<requested.source_index
                <<" error="<<check.max_error;
            if(check.valid)why<<" limit="<<check.hard_limit[check.worst_joint];
            fail(why.str());return;
        }
        if(check.state==supervisor::State::PAUSE_FOR_FEEDBACK) {
            if(plan->strict){fail("timed_replay_following_pause_required");return;}
            if(!soft_paused_){soft_paused_=true;pause_start_=wall_s;}
            ramp_={0,0,0,0};
        } else if(soft_paused_ && check.peak_velocity<=check.recovery_velocity_limit) {
            soft_paused_=false;ramp_=ramp_s_>0?ReplayRamp{0,1,ramp_s_,0}:ReplayRamp{};
        } else if(!plan->strict && !at_boundary_ && !soft_paused_ && !ramp_.changing() && ramp_s_>0) {
            const auto j=check.worst_joint;
            const double limit=std::min(check.soft_limit[j]*ratio,.8*check.hard_limit[j]);
            const double distance=.5*ramp_s_;
            const auto* next=next_boundary();
            bool can_brake=next && next->time_s-source_time>=distance;
            for(std::size_t axis=0;can_brake && axis<n;++axis) {
                const double gap=std::abs(requested.state.q[axis]-out.joint_state.pos[axis]);
                can_brake=gap+plan->peak_velocity[axis]*distance<check.soft_limit[axis]*ratio;
            }
            // Finish any admitted braking ramp before accepting a recovery.
            // Both normal transitions therefore meet at zero alpha derivatives.
            // The independent hard/soft protections above can interrupt at any cycle.
            if(ramp_.target>0 && check.max_error>.5*limit && can_brake){ramp_={1,0,ramp_s_,0};pause_start_=wall_s;}
            else if(ramp_.target==0 && check.max_error<.35*limit)ramp_={0,1,ramp_s_,0};
            else if(ramp_.target==0 && wall_s-pause_start_>arrival.timeout_s){fail("replay_soft_recovery_timeout");return;}
        }
        const auto* b=next_boundary();
        if(!b || (!b->require_arrival && !b->pass_end))return;
        const double measure=static_cast<double>(*std::min_element(stamps.begin(),stamps.end()))*1e-9;
        bool settled=true;
        const auto& position=boundary_position();
        const bool endpoint=at_boundary_ && b->pass_end;
        if(endpoint) {
            review.endpoint_error.resize(n);
            review.endpoint_speed.resize(n);
            review.outside_position=review.outside_velocity=0;
        }
        double worst_ratio=-1.;
        for(std::size_t j=0;j<n;++j) {
            const double error=std::abs(out.joint_state.pos[j]-targets_[cursor_][j]);
            const double speed=std::abs(out.joint_state.vel[j]);
            if(endpoint) {
                review.endpoint_error[j]=error;
                review.endpoint_speed[j]=speed;
                review.outside_position+=error>position[j];
                review.outside_velocity+=speed>arrival.velocity[j];
            }
            const double ratio=std::max(error/position[j],speed/arrival.velocity[j]);
            if(ratio>worst_ratio){worst_ratio=ratio;arrival_axis_=j;arrival_error_=error;arrival_speed_=speed;}
            if(ratio>1.)settled=false;
        }
        if(!settled || (last_measure_ && measure-*last_measure_>arrival.feedback_timeout_s)) {
            stable_since_.reset();
            dwell_measure_.reset();
            if(!b->legacy_dwell && b->require_arrival)restart_arrival();
        }
        last_measure_=measure;
        if(settled && !stable_since_)stable_since_=measure;
        if(!at_boundary_)return;
        const bool reached=settled && stable_since_ && measure-*stable_since_+1e-12>=arrival.stable_s;
        const double origin=std::chrono::duration<double>(started_->time_since_epoch()).count();
        if(reached && !dwell_measure_){
            // Feedback may straddle the exact scheduled instant. Credit only
            // time after both the stable interval and the programmed arrival.
            dwell_measure_=plan->strict?std::max(*stable_since_+arrival.stable_s,origin+b->time_s):measure;
            if(b->pass_end && b->pass+1==reviews.size())arrived=wall_s;
            if(!dwell_start_)dwell_start_=wall_s;
            substate="dwelling";
        }
        const double qualified=reached && dwell_measure_ ? std::max(0.,measure-*dwell_measure_) : 0.;
        const double scheduled_end=b->time_s+b->dwell_s;
        const double required=b->require_arrival && !b->legacy_dwell ? b->required_dwell_s : 0.;
        // Timed events may use the available slack, but cannot extend a specified departure.
        const bool too_late=dwell_measure_ && *dwell_measure_-origin+required>scheduled_end+1e-8;
        const bool no_fresh_confirmation=(!reached || qualified+1e-9<required) &&
            wall_s+std::max(0.,required-qualified)>scheduled_end+arrival.max_dt_s;
        if(plan->strict && b->require_arrival && !b->legacy_dwell && (b->dwell_s>0 || !b->pass_end) &&
           (too_late || no_fresh_confirmation)) {
            fail_at_boundary("timed_dwell_departure_missed");return;
        }
        const bool clock_complete=plan->strict ? wall_s+1e-12>=scheduled_end :
            !b->legacy_dwell || (dwell_start_ && wall_s-*dwell_start_+1e-12>=b->dwell_s);
        if(reached && qualified+1e-9>=required && clock_complete) {
            if(b->dwell_s>0)dwell_end=wall_s;
            pending_exit_=true;
        }
        if(b->pass_end && !reached && (b->legacy_dwell || !b->require_arrival) &&
           wall_s-boundary_start_>=b->dwell_s) {
            pending_exit_=false;substate="waiting_for_arrival";
            if(wall_s-boundary_start_>b->dwell_s+arrival.timeout_s)fail_at_boundary("replay_endpoint_timeout");
        }
        if(!b->legacy_dwell && !settled)pending_exit_=false;
    }

private:
    static double seconds(Time now,Time before){return std::chrono::duration<double>(now-before).count();}
    const Boundary* next_boundary() const {return cursor_<plan->boundaries.size()?&plan->boundaries[cursor_]:nullptr;}
    const JointVector& boundary_position() const {
        return !plan->endpoint_position.empty() && cursor_+1==plan->boundaries.size()
            ? plan->endpoint_position : arrival.position;
    }
    void fail_at_boundary(const char* code) {
        fail(code);
        const auto& b=plan->boundaries[cursor_];
        std::ostringstream out;
        out<<"pass="<<b.pass<<" event="<<b.event_id<<" source="<<b.source_index<<" axis="<<arrival_axis_
           <<" position_error="<<arrival_error_<<" position_limit="<<boundary_position()[arrival_axis_]
           <<" speed="<<arrival_speed_<<" speed_limit="<<arrival.velocity[arrival_axis_]
           <<" wall_s="<<wall_s<<" scheduled_departure_s="<<b.time_s+b.dwell_s<<" required_dwell_s="<<b.required_dwell_s;
        out<<" wait_s="<<wall_s-boundary_start_<<" endpoint="<<b.pass_end;
        const auto& review=reviews.at(b.pass);
        if(b.pass_end && !review.endpoint_error.empty())
            out<<" position_failures="<<review.outside_position<<" speed_failures="<<review.outside_velocity;
        detail=out.str();
    }
    void restart_arrival() {
        if(!dwell_start_)return;
        dwell_start_.reset();
        if(at_boundary_){boundary_start_=wall_s;substate="waiting_for_arrival";}
    }
    void finish_boundary() {
        const auto& b=plan->boundaries[cursor_++];
        if(b.pass_end)++completed;
        source_time=b.time_s+b.dwell_s;
        dwell_start_.reset();dwell_measure_.reset();stable_since_.reset();pending_exit_=false;at_boundary_=false;
        if(cursor_>=plan->boundaries.size() && source_time>=plan->duration_s-1e-9){
            substate="completed";reason="target_reached";return;
        }
        substate="running";
    }
    JointVector max_velocity_;
    bool compliant_{},first_tick_{true},at_boundary_{},pending_exit_{},soft_paused_{},overdue_{};
    std::size_t cursor_{},arrival_axis_{};
    double arrival_error_{},arrival_speed_{};
    std::optional<Time> started_,last_,last_fresh_;
    std::optional<double> stable_since_,last_measure_,dwell_start_,dwell_measure_;
    double boundary_start_{},pause_start_{},ramp_s_{};
    std::vector<std::uint64_t> last_stamps_;
    std::vector<JointVector> targets_;
    ReplayRamp ramp_;
};

} // namespace serial_arm::trajectory
