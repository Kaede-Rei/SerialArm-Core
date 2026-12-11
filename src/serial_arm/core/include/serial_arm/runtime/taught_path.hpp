#pragma once

#include <string>

#include "serial_arm/dynamics/calibration_retime.hpp"

namespace serial_arm::taught_path {

using Positions = std::vector<std::vector<double>>;

inline std::vector<double> default_tolerances(const std::vector<std::string>& joint_types,
                                               const std::vector<double>& max_velocity, double frequency) {
    if(joint_types.size()!=max_velocity.size() || !std::isfinite(frequency) || frequency<=0)
        throw std::invalid_argument("invalid teaching joint types or control frequency");
    std::vector<double> tolerance(max_velocity.size());
    for(std::size_t j=0;j<tolerance.size();++j) {
        // One tick of permitted travel, in this axis's units. Retain the
        // previous angular upper bound without applying radians to a slide.
        tolerance[j]=max_velocity[j]/frequency;
        if(joint_types[j]!="prismatic") tolerance[j]=std::min(tolerance[j],0.003);
    }
    return tolerance;
}

inline std::vector<std::size_t> ordered_indices(const Positions& source, const std::vector<double>& tolerance,
                                                const std::vector<std::size_t>& required={}) {
    if(source.empty() || tolerance.empty()) throw std::invalid_argument("empty teaching path");
    const auto n=source.size(), axes=tolerance.size();
    for(double value:tolerance) if(!std::isfinite(value) || value<=0)
        throw std::invalid_argument("teaching path needs a positive tolerance per joint");
    std::vector<double> distance(n,0.0);
    for(std::size_t i=0;i<n;++i) {
        if(source[i].size()!=axes) throw std::invalid_argument("teaching joint count mismatch");
        double length=0;
        for(std::size_t j=0;j<axes;++j) {
            if(!std::isfinite(source[i][j])) throw std::invalid_argument("nonfinite teaching position");
            if(i) length=std::hypot(length,(source[i][j]-source[i-1][j])/tolerance[j]);
        }
        if(i) distance[i]=distance[i-1]+length;
        if(!std::isfinite(distance[i])) throw std::invalid_argument("teaching path length is not finite");
    }
    std::vector<bool> keep(n,false);
    keep.front()=keep.back()=true;
    for(auto index:required) {
        if(index>=n) throw std::invalid_argument("teaching visit index is outside the recording");
        keep[index]=true;
    }
    // A reversal belongs to a particular visit, even when another moving
    // joint keeps the motion progressing along the endpoint chord.
    for(std::size_t j=0;j<axes;++j) {
        std::size_t low=0,high=0;
        int direction=0;
        for(std::size_t i=1;i<n;++i) {
            const double q=source[i][j];
            if(q<source[low][j]) low=i;
            if(q>source[high][j]) high=i;
            if(direction<=0 && q-source[low][j]>tolerance[j]) {
                keep[low]=true;
                direction=1;
                high=i;
            } else if(direction>=0 && source[high][j]-q>tolerance[j]) {
                keep[high]=true;
                direction=-1;
                low=i;
            }
        }
    }
    std::vector<std::pair<std::size_t,std::size_t>> pending;
    std::size_t previous=0;
    for(std::size_t i=1;i<n;++i) if(keep[i]) {
        pending.emplace_back(previous,i);
        previous=i;
    }
    while(!pending.empty()) {
        const auto [first,last]=pending.back();
        pending.pop_back();
        const double length=distance[last]-distance[first];
        if(length<=0) continue;
        double worst=1.0;
        std::size_t split=first;
        for(std::size_t i=first+1;i<last;++i) {
            const double u=(distance[i]-distance[first])/length;
            for(std::size_t j=0;j<axes;++j) {
                const double chord=source[first][j]+u*(source[last][j]-source[first][j]);
                const double error=std::abs(source[i][j]-chord)/tolerance[j];
                if(error>worst) { worst=error; split=i; }
            }
        }
        if(split!=first) {
            keep[split]=true;
            pending.emplace_back(first,split);
            pending.emplace_back(split,last);
        }
    }
    std::vector<std::size_t> indices;
    for(std::size_t i=0;i<n;++i) if(keep[i]) indices.push_back(i);
    return indices;
}

struct Plan {
    Positions positions;
    Positions velocity;
    std::vector<double> times;
    // Multiple source visits at an identical stationary pose can share one knot.
    std::vector<std::size_t> source_indices;
    std::vector<std::size_t> visit_knots;
};

inline Plan plan(const Positions& source, const std::vector<double>& max_vel, const std::vector<double>& max_acc,
                 const std::vector<double>& tolerance, const std::vector<std::size_t>& required_stops={}) {
    const auto axes=tolerance.size();
    if(max_vel.size()!=axes || max_acc.size()!=axes) throw std::invalid_argument("teaching limit count mismatch");
    for(std::size_t j=0;j<axes;++j)
        if(!std::isfinite(max_vel[j]) || max_vel[j]<=0 || !std::isfinite(max_acc[j]) || max_acc[j]<=0)
            throw std::invalid_argument("teaching requires positive speed and acceleration limits");
    Plan result;
    result.source_indices=ordered_indices(source,tolerance,required_stops);
    std::vector<bool> stop(source.size(),false);
    for(auto index:required_stops) stop[index]=true;
    std::vector<bool> knot_stop;
    for(auto index:result.source_indices) {
        if(result.positions.empty() || result.positions.back()!=source[index]) {
            result.positions.push_back(source[index]);
            knot_stop.push_back(false);
        }
        result.visit_knots.push_back(result.positions.size()-1);
        if(stop[index]) knot_stop.back()=true;
    }
    const auto count=result.positions.size();
    result.velocity.assign(count,std::vector<double>(axes,0.0));
    result.times.assign(count,0.0);
    if(count==1) return result;

    // The common distance unit is the shortest constant-velocity travel
    // time allowed by the axes. Forward/backward braking supplies seed times.
    std::vector<double> length(count),acceleration(count),speed(count,1.0);
    speed.front()=speed.back()=0.0;
    for(std::size_t i=1;i<count;++i) {
        for(std::size_t j=0;j<axes;++j)
            length[i]=std::max(length[i],std::abs(result.positions[i][j]-result.positions[i-1][j])/max_vel[j]);
        acceleration[i]=std::numeric_limits<double>::infinity();
        for(std::size_t j=0;j<axes;++j) {
            const double d=std::abs(result.positions[i][j]-result.positions[i-1][j]);
            if(d>0) acceleration[i]=std::min(acceleration[i],max_acc[j]*length[i]/d);
        }
        bool through=false;
        if(i+1<count) for(std::size_t j=0;j<axes;++j) {
            const double left=result.positions[i][j]-result.positions[i-1][j];
            const double right=result.positions[i+1][j]-result.positions[i][j];
            through=through || (left>0 && right>0) || (left<0 && right<0);
        }
        if(!through || knot_stop[i]) speed[i]=0;
        speed[i]=std::min(speed[i],std::sqrt(speed[i-1]*speed[i-1]+2*acceleration[i]*length[i]));
    }
    for(std::size_t i=count-1;i>0;--i)
        speed[i-1]=std::min(speed[i-1],std::sqrt(speed[i]*speed[i]+2*acceleration[i]*length[i]));
    for(std::size_t i=1;i<count;++i) {
        const double combined=speed[i-1]+speed[i];
        const double dt=combined>0 ? 2*length[i]/combined : std::max(length[i],2*std::sqrt(length[i]/acceleration[i]));
        result.times[i]=result.times[i-1]+dt;
        if(!std::isfinite(result.times[i]) || result.times[i]<=result.times[i-1])
            throw std::invalid_argument("invalid teaching traversal time");
    }
    for(std::size_t i=1;i+1<count;++i) if(speed[i]>0) {
        for(std::size_t j=0;j<axes;++j) {
            const double left=(result.positions[i][j]-result.positions[i-1][j])/(result.times[i]-result.times[i-1]);
            const double right=(result.positions[i+1][j]-result.positions[i][j])/(result.times[i+1]-result.times[i]);
            if(left!=0 && right!=0 && (left>0)==(right>0))
                result.velocity[i][j]=std::abs(left)<=std::abs(right) ? left/(.5+.5*left/right) : right/(.5+.5*right/left);
        }
    }
    // Preserve exact knot times while bounding the Hermite evaluator itself.
    double stretch=1;
    for(std::size_t i=1;i<count;++i) {
        const double dt=result.times[i]-result.times[i-1];
        for(std::size_t j=0;j<axes;++j) {
            const double secant=(result.positions[i][j]-result.positions[i-1][j])/dt;
            const double v0=result.velocity[i-1][j],v1=result.velocity[i][j],middle=3*secant-v0-v1;
            stretch=std::max({stretch,std::abs(v0)/max_vel[j],std::abs(v1)/max_vel[j],std::abs(middle)/max_vel[j],
                std::sqrt(2*std::max(std::abs(middle-v0),std::abs(v1-middle))/(dt*max_acc[j]))});
        }
    }
    for(double& time:result.times) time*=stretch;
    for(auto& row:result.velocity) for(double& v:row) v/=stretch;
    if(!std::isfinite(result.times.back())) throw std::invalid_argument("invalid teaching traversal duration");
    return result;
}

inline calibration_retime::Sample sample(const Plan& path,double elapsed,bool reverse=false,double rate=1.0) {
    const double duration=path.times.back();
    const double t=std::clamp(reverse ? duration-elapsed : elapsed,0.0,duration);
    if(t==0 || t==duration) return {t==0 ? path.positions.front() : path.positions.back(),
                                    std::vector<double>(path.positions.front().size(),0.0)};
    const auto upper=std::upper_bound(path.times.begin(),path.times.end(),t);
    const auto i=static_cast<std::size_t>(upper-path.times.begin()-1);
    const double dt=path.times[i+1]-path.times[i],u=(t-path.times[i])/dt;
    calibration_retime::Sample result{path.positions[i],path.velocity[i]};
    for(std::size_t j=0;j<result.position.size();++j) {
        const double d=path.positions[i+1][j]-path.positions[i][j];
        const double m0=dt*path.velocity[i][j],m1=dt*path.velocity[i+1][j];
        const double b=3*d-2*m0-m1,c=m0+m1-2*d;
        result.position[j]+=u*(m0+u*(b+u*c));
        result.velocity[j]=(m0+u*(2*b+3*u*c))*(reverse ? -rate : rate)/dt;
    }
    return result;
}

} // namespace serial_arm::taught_path
