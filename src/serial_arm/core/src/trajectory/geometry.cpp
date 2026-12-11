#include "serial_arm/trajectory/geometry.hpp"
#include "serial_arm/runtime/taught_path.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace serial_arm::trajectory {

State Cubic::at(double s) const {
    const double h = end - begin, u = std::clamp((s - begin) / h, 0.0, 1.0), w = 1-u;
    State out;
    for(std::size_t j=0; j<control[0].size(); ++j) {
        const double a=control[0][j], b=control[1][j], c=control[2][j], d=control[3][j];
        out.q.push_back(w*w*w*a + 3*w*w*u*b + 3*w*u*u*c + u*u*u*d);
        out.v.push_back(3*(w*w*(b-a)+2*w*u*(c-b)+u*u*(d-c))/h);
        out.a.push_back(6*(w*(c-2*b+a)+u*(d-2*c+b))/(h*h));
        out.jerk.push_back(6*(d-3*c+3*b-a)/(h*h*h));
    }
    return out;
}

State Geometry::at(double station) const {
    auto it=std::lower_bound(pieces.begin(),pieces.end(),station,
        [](const Cubic& piece,double s){return piece.end<s;});
    return (it==pieces.end()?pieces.back():*it).at(station);
}

std::size_t Geometry::source_index(double station) const {
    auto it=std::upper_bound(source_station.begin(),source_station.end(),station);
    return source_begin + static_cast<std::size_t>(std::max<std::ptrdiff_t>(0,it-source_station.begin()-1));
}

namespace {
using Path = std::vector<JointVector>;

// Solve the nonuniform natural spline tridiagonal system, sharing its factorization across axes.
std::vector<Cubic> natural(const Path& q, const std::vector<double>& s) {
    const auto count=q.size(), axes=q.front().size();
    Path second(count,JointVector(axes));
    std::vector<double> diagonal(count,1.0), upper(count,0.0);
    for(std::size_t i=1;i+1<count;++i) {
        const double left=s[i]-s[i-1], right=s[i+1]-s[i];
        const double multiplier=left/diagonal[i-1];
        diagonal[i]=2*(right+left)-multiplier*upper[i-1];
        upper[i]=right;
        for(std::size_t j=0;j<axes;++j)
            second[i][j]=6*((q[i+1][j]-q[i][j])/right-(q[i][j]-q[i-1][j])/left)-multiplier*second[i-1][j];
    }
    for(std::size_t i=count-1;i-->1;)
        for(std::size_t j=0;j<axes;++j)
            second[i][j]=(second[i][j]-upper[i]*second[i+1][j])/diagonal[i];
    std::vector<Cubic> out;
    for(std::size_t i=1;i<count;++i) {
        const double h=s[i]-s[i-1];
        Cubic p{s[i-1],s[i],{q[i-1],q[i-1],q[i],q[i]}};
        for(std::size_t j=0;j<axes;++j) {
            const double delta=q[i][j]-q[i-1][j];
            p.control[1][j]+=delta/3-h*h*(2*second[i-1][j]+second[i][j])/18;
            p.control[2][j]-=delta/3+h*h*(2*second[i][j]+second[i-1][j])/18;
        }
        out.push_back(std::move(p));
    }
    return out;
}

// C2 shape-preserving fallback. A triangular acceleration smoothly joins the two
// endpoint tangents to a constant interior slope. Shrinking the transition width
// approaches the source chord without stopping the other axes at an axis extremum.
std::vector<Cubic> rounded(const Path& q,const std::vector<double>& s,double width) {
    const std::size_t n=q.front().size();
    Path tangent(q.size(),JointVector(n));
    for(std::size_t i=0;i<q.size();++i) for(std::size_t j=0;j<n;++j) {
        const auto secant=[&](std::size_t k){return (q[k+1][j]-q[k][j])/(s[k+1]-s[k]);};
        if(!i) tangent[i][j]=secant(0);
        else if(i+1==q.size()) tangent[i][j]=secant(i-1);
        else {
            const double a=secant(i-1), b=secant(i);
            if(a*b>0) tangent[i][j]=2*a*b/(a+b);
        }
    }
    std::vector<Cubic> out;
    for(std::size_t i=1;i<q.size();++i) {
        const double h=s[i]-s[i-1], part=h*width;
        std::array<double,6> knots{s[i-1],s[i-1]+part/2,s[i-1]+part,s[i]-part,s[i]-part/2,s[i]};
        std::array<JointVector,6> v;
        for(auto& row:v) row.resize(n);
        for(std::size_t j=0;j<n;++j) {
            const double start=tangent[i-1][j], finish=tangent[i][j];
            const double middle=((q[i][j]-q[i-1][j])/h-width*(start+finish)/2)/(1-width);
            v[0][j]=start; v[1][j]=(start+middle)/2; v[2][j]=v[3][j]=middle;
            v[4][j]=(middle+finish)/2; v[5][j]=finish;
        }
        JointVector current=q[i-1];
        for(std::size_t k=0;k<5;++k) {
            const double dt=knots[k+1]-knots[k];
            if(!(dt>0)) throw std::runtime_error("insufficient path station resolution at source knot");
            Cubic p{knots[k],knots[k+1],{current,current,current,current}};
            for(std::size_t j=0;j<n;++j) {
                // Integral of the quadratic velocity with zero acceleration on the outer side.
                const double a=v[k][j], b=v[k+1][j];
                const double mean=(k==0||k==3)?(2*a+b)/3:(a+2*b)/3;
                current[j]=k==4?q[i][j]:current[j]+dt*mean;
                p.control[1][j]+=dt*a/3;
                p.control[2][j]=current[j]-dt*b/3;
                p.control[3][j]=current[j];
            }
            out.push_back(std::move(p));
        }
    }
    return out;
}

bool shape_preserved(const std::vector<Cubic>& pieces,const Path& q,const std::vector<double>& s) {
    std::size_t k=1;
    for(const auto& p:pieces) {
        while(k+1<s.size() && p.begin>=s[k]) ++k;
        for(std::size_t j=0;j<q.front().size();++j) {
            const double sign=q[k][j]>=q[k-1][j]?1:-1;
            for(int v=1;v<4;++v)
                if((p.control[v][j]-p.control[v-1][j])*sign < -1e-12 ||
                   (q[k][j]==q[k-1][j] && std::abs(p.control[v][j]-q[k][j])>1e-12)) return false;
        }
    }
    return true;
}

Eigen::Isometry3d tcp(Dynamics& model,const JointVector& q,const Eigen::Isometry3d& offset) {
    const JointVector zero(q.size());
    if(!model.update_state({q,zero,zero},zero)) throw std::runtime_error("tool forward kinematics failed");
    return model.get_tool_pose()*offset;
}

GeometryReport assess(const Geometry& curve,const Path& q,const GeometryOptions& options,Dynamics& model) {
    GeometryReport report;
    const auto& info=model.get_info();
    report.position_certified=info.fixed_base_tool_reach_m.has_value();
    double reach=info.fixed_base_tool_reach_m.value_or(0)+options.tool_offset.translation().norm();
    for(std::size_t j=0;j<q.front().size();++j) if(info.joint_types[j]=="prismatic") {
        double travel=0;
        for(const auto& row:q) travel=std::max(travel,std::abs(row[j]));
        reach+=travel;
    }
    std::size_t piece=0;
    for(std::size_t i=1;i<q.size();++i) {
        const double start=curve.source_station[i-1],end=curve.source_station[i];
        if(end==start) continue;
        while(piece+1<curve.pieces.size() && curve.pieces[piece].end<=start) ++piece;
        for(std::size_t k=piece;k<curve.pieces.size() && curve.pieces[k].begin<end;++k) {
            const auto& p=curve.pieces[k];
            const double lo=std::max(start,p.begin),hi=std::min(end,p.end);
            const auto a=p.at(lo),b=p.at(hi);
            const auto reference=[&](double s){
                JointVector r=q[i-1];const double u=(s-start)/(end-start);
                for(std::size_t j=0;j<r.size();++j) r[j]+=u*(q[i][j]-q[i-1][j]);
                return r;
            };
            const auto left=reference(lo),right=reference(hi);
            double position_bound=0,angle_bound=0;
            for(std::size_t j=0;j<left.size();++j) {
                // Bernstein hull of (candidate cubic - ordered source chord) on this overlap.
                const double d0=a.q[j]-left[j], d3=b.q[j]-right[j], delta=right[j]-left[j];
                const double d1=d0+(a.v[j]*(hi-lo)-delta)/3;
                const double d2=d3-(b.v[j]*(hi-lo)-delta)/3;
                const double e=std::max({std::abs(d0),std::abs(d1),std::abs(d2),std::abs(d3)});
                report.joint_ratio=std::max(report.joint_ratio,e/options.tolerance[j]);
                if(info.joint_types[j]=="prismatic") position_bound+=e;
                else {position_bound+=reach*e;angle_bound+=e;}
            }
            report.position_bound_m=std::max(report.position_bound_m,position_bound);
            report.orientation_bound_rad=std::max(report.orientation_bound_rad,angle_bound);
            if(position_bound==0 && angle_bound==0) continue;
            for(double s:{lo,(lo+hi)*.5,hi}) {
                const auto actual=tcp(model,p.at(s).q,options.tool_offset);
                const auto expected=tcp(model,reference(s),options.tool_offset);
                const double distance=(actual.translation()-expected.translation()).norm();
                const double angle=Eigen::AngleAxisd(actual.linear().transpose()*expected.linear()).angle();
                if(distance>report.position_m){report.position_m=distance;report.worst_position_source=curve.source_begin+i-1;}
                if(angle>report.orientation_rad){report.orientation_rad=angle;report.worst_orientation_source=curve.source_begin+i-1;}
            }
        }
    }
    return report;
}
} // namespace

Geometry build_geometry(const std::vector<JointVector>& positions,std::size_t source_begin,
                        const std::vector<std::size_t>& required,const GeometryOptions& options,Dynamics& model) {
    const auto n=model.get_info().joints_count;
    if(positions.size()<2 || !n || options.tolerance.size()!=n || options.lower.size()!=n || options.upper.size()!=n)
        throw std::invalid_argument("invalid geometry dimensions");
    Geometry curve;curve.source_begin=source_begin;curve.source_station.resize(positions.size());
    for(std::size_t i=0;i<positions.size();++i) {
        if(positions[i].size()!=n) throw std::invalid_argument("invalid source dimension");
        double ds=0;
        for(std::size_t j=0;j<n;++j){
            const double value=positions[i][j],tol=options.tolerance[j];
            if(!std::isfinite(value)||!std::isfinite(tol)||tol<=0||value<options.lower[j]||value>options.upper[j])
                throw std::invalid_argument("invalid geometry or joint range at source "+std::to_string(source_begin+i));
            if(i) ds=std::hypot(ds,(value-positions[i-1][j])/tol);
        }
        if(i) curve.source_station[i]=curve.source_station[i-1]+ds;
    }
    if(!(curve.length()>0) || !std::isfinite(curve.length())) throw std::invalid_argument("motion block has no resolvable length");
    auto indices=taught_path::ordered_indices(positions,options.tolerance,required);
    double width=.2;
    for(int attempt=0;attempt<10;++attempt) {
        if(attempt==1) {indices.resize(positions.size());std::iota(indices.begin(),indices.end(),0);}
        Path q;std::vector<double> s;
        for(auto i:indices) if(s.empty() || curve.source_station[i]>s.back()) {
            s.push_back(curve.source_station[i]);q.push_back(positions[i]);
        }
        if(attempt<2) curve.pieces=natural(q,s);
        if(attempt>=2 || !shape_preserved(curve.pieces,q,s)) curve.pieces=rounded(q,s,width);
        curve.report=assess(curve,positions,options,model);
        if(curve.report.joint_ratio<=1+1e-10 &&
           (!options.tcp_tolerance_m || (curve.report.position_certified && curve.report.position_bound_m<=*options.tcp_tolerance_m)) &&
           (!options.orientation_tolerance_rad || curve.report.orientation_bound_rad<=*options.orientation_tolerance_rad))
            return curve;
        if(attempt>=2) width*=.25;
        if(options.tcp_tolerance_m && !curve.report.position_certified)
            throw std::invalid_argument("continuous TCP error bound unavailable for a moving base");
    }
    throw std::runtime_error("tool or joint path tolerance unresolved in source interval "+
        std::to_string(source_begin)+".."+std::to_string(source_begin+positions.size()-1));
}
std::vector<std::size_t> full_reversals(const std::vector<JointVector>& positions,
                                        const JointVector& tolerance) {
    std::vector<std::size_t> result;
    const auto knots=taught_path::ordered_indices(positions,tolerance);
    JointVector incoming;
    for(std::size_t i=1;i<knots.size();++i) {
        JointVector direction(tolerance.size());
        double length=0;
        for(std::size_t j=0;j<direction.size();++j) {
            direction[j]=(positions[knots[i]][j]-positions[knots[i-1]][j])/tolerance[j];
            length=std::hypot(length,direction[j]);
        }
        if(length==0) continue;
        for(double& x:direction) x/=length;
        if(!incoming.empty() && std::inner_product(incoming.begin(),incoming.end(),direction.begin(),0.0)<-1+1e-10)
            result.push_back(knots[i-1]);
        incoming=std::move(direction);
    }
    return result;
}
} // namespace serial_arm::trajectory
