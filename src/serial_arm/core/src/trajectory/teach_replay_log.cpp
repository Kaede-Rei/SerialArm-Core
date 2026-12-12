#include "serial_arm/trajectory/teach_replay_log.hpp"
#include "serial_arm/dynamics/gravity_correction.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace serial_arm::teach_record {
namespace {

using Point=std::array<double,3>;
constexpr std::size_t capacity=512;
constexpr int max_passes=201; // ordinary replay supports up to 100 round trips

struct Frame {
    std::uint64_t ns{},cycle{},written{};
    std::size_t index{};
    int pass{};
    bool reverse{};
    double source{};
    std::string event,state;
    JointVector q,v,a,nominal_q,nominal_v,nominal_a,virtual_q,virtual_v,virtual_a;
    JointVector accepted_q,accepted_v,accepted_a,measured_q,measured_v,measured_a;
    std::vector<std::uint64_t> stamps;
    std::vector<std::uint8_t> valid,limited,torque_limited;
};
void field(std::ostream& stream,const std::string& value) {
    stream<<'"';
    for(char c:value){if(c=='"')stream<<'"';stream<<c;}
    stream<<'"';
}
double distance2(const Point& a,const Point& b) {
    double sum=0;for(std::size_t i=0;i<3;++i)sum+=(a[i]-b[i])*(a[i]-b[i]);return sum;
}
void observe(std::optional<double>& peak,double value) {peak=peak?std::max(*peak,value):value;}

// Both cursors read the same anonymous on-disk spool. The ordered comparison
// keeps a few adjacent points in memory even for an hours-long replay.
struct Trace {
    std::uint64_t section{};
    int pass{};
    bool measured{};
    Point request{},actual{};
};
struct Spool {
    std::FILE* file{std::tmpfile()};
    std::size_t count{};
    ~Spool(){if(file)std::fclose(file);}
    void append(const Trace& point) {
        if(!file || std::fwrite(&point,sizeof(point),1,file)!=1)throw std::runtime_error("cannot write TCP review spool");
        ++count;
    }
    Trace at(std::size_t i) {
        Trace row;
        if(::fseeko(file,static_cast<off_t>(i)*sizeof(row),SEEK_SET)!=0 || std::fread(&row,sizeof(row),1,file)!=1)
            throw std::runtime_error("cannot read TCP review spool");
        return row;
    }
};
struct Projection { double u{},d2{}; };
Projection project(const Point& point,const Point& a,const Point& b,double minimum) {
    double dot=0,norm=0;
    for(unsigned i=0;i<3;++i) {dot+=(point[i]-a[i])*(b[i]-a[i]);norm+=(b[i]-a[i])*(b[i]-a[i]);}
    const double u=norm>0?std::clamp(dot/norm,minimum,1.):1.;
    Point p;for(unsigned i=0;i<3;++i)p[i]=a[i]+u*(b[i]-a[i]);
    return {u,distance2(point,p)};
}
void contour(Spool& trace,std::map<int,LoggedPass>& passes) {
    if(!trace.count)return;
    if(std::fflush(trace.file)!=0)throw std::runtime_error("cannot flush TCP review spool");
    std::size_t cursor=0;double minimum=0;std::uint64_t section=0;
    Trace a=trace.at(0),b=a;
    const auto load=[&](){a=trace.at(cursor);b=cursor+1<trace.count?trace.at(cursor+1):a;};
    load();
    for(std::size_t i=0;i<trace.count;++i) {
        const auto row=trace.at(i);
        if(i==0 || row.section!=section){section=row.section;cursor=i;minimum=0.;load();}
        if(!row.measured)continue;
        auto candidate=project(row.actual,a.request,b.section==section?b.request:a.request,minimum);
        // Follow the first connected local minimum in visit order. A geometric
        // crossing or later visit cannot replace an earlier valid local fit.
        while(candidate.u>=1. && cursor+2<trace.count && b.section==section) {
            const auto next=trace.at(cursor+2);
            if(next.section!=section)break;
            auto following=project(row.actual,b.request,next.request,0.);
            if(!(following.d2<candidate.d2 || (candidate.u>=1. && following.d2==candidate.d2)))break;
            a=b;b=next;++cursor;candidate=following;
        }
        minimum=candidate.u;
        observe(passes[row.pass].tcp_contour_peak_m,std::sqrt(candidate.d2));
    }
}

template<class Values> void values(std::ostream& out,const Values& data,std::size_t n) {
    for(std::size_t i=0;i<n;++i){out<<',';if(i<data.size())out<<+data[i];}
}
void write_header(std::ostream& out,const std::vector<std::string>& names) {
    out<<"session_id,plan_id,cycle,cycle_ns,bus_write_ns,source_time_s,pass,reverse,source_index,event_id,substate";
    for(auto group:{"request_q","request_v","request_a","nominal_q","nominal_v","nominal_a","virtual_q","virtual_v","virtual_a",
                    "accepted_q","accepted_v","accepted_a","feedback_q","feedback_v","feedback_a","feedback_received_ns","timing_valid",
                    "reference_limited","torque_limited"})
        for(const auto& name:names){out<<',';field(out,std::string(group)+"."+name);}
    out<<'\n';
}
void write_frame(std::ostream& out,const Frame& f,const std::string& session,const std::string& plan,std::size_t n) {
    field(out,session);out<<',';field(out,plan);
    out<<','<<f.cycle<<','<<f.ns<<','<<f.written<<','<<f.source<<','<<f.pass<<','<<f.reverse<<','<<f.index<<',';
    field(out,f.event);out<<',';field(out,f.state);
    for(const auto* x:{&f.q,&f.v,&f.a,&f.nominal_q,&f.nominal_v,&f.nominal_a,&f.virtual_q,&f.virtual_v,&f.virtual_a,
                       &f.accepted_q,&f.accepted_v,&f.accepted_a,&f.measured_q,&f.measured_v,&f.measured_a})values(out,*x,n);
    values(out,f.stamps,n);values(out,f.valid,n);values(out,f.limited,n);values(out,f.torque_limited,n);out<<'\n';
}
using AxisHistory=std::deque<std::pair<std::uint64_t,double>>;
bool aligned(AxisHistory& history,std::uint64_t time,double& result) {
    while(history.size()>1 && history[1].first<=time)history.pop_front();
    if(history.empty() || history.front().first>time)return false;
    if(history.front().first==time){result=history.front().second;return true;}
    if(history.size()<2 || history[1].first<time)return false;
    const double u=static_cast<double>(time-history[0].first)/static_cast<double>(history[1].first-history[0].first);
    result=history[0].second+u*(history[1].second-history[0].second);return true;
}
class Alignment {
    std::vector<AxisHistory> measurements_,commands_;
    std::uint64_t previous_{};
public:
    explicit Alignment(std::size_t n):measurements_(n),commands_(n){}
    bool invalid() {
        for(auto& history:measurements_)history.clear();
        for(auto& history:commands_)history.clear();
        previous_=0;return false;
    }
    bool sample(const Frame& f,std::uint64_t max_age,JointVector& actual,JointVector& accepted) {
        const auto n=measurements_.size();
        if(f.stamps.size()!=n || f.valid.size()!=n || f.accepted_q.size()!=n || f.measured_q.size()!=n || !f.written)return invalid();
        for(std::size_t j=0;j<n;++j)if(!f.valid[j] || !f.stamps[j] || f.stamps[j]>f.written ||
              f.written-f.stamps[j]>max_age || !std::isfinite(f.accepted_q[j]) || !std::isfinite(f.measured_q[j]))return invalid();
        const auto common=*std::min_element(f.stamps.begin(),f.stamps.end());
        // Bound memory even when one actuator repeats an old measurement.
        const auto trim=[&](AxisHistory& h){while(h.size()>1 && h[1].first+max_age<common)h.pop_front();};
        for(std::size_t j=0;j<n;++j) {
            auto& m=measurements_[j];auto& c=commands_[j];
            if((!m.empty() && m.back().first>f.stamps[j]) || (!c.empty() && c.back().first>=f.written))return invalid();
            if(m.empty() || m.back().first<f.stamps[j])m.emplace_back(f.stamps[j],f.measured_q[j]);
            c.emplace_back(f.written,f.accepted_q[j]);trim(m);trim(c);
        }
        if(common<=previous_)return false;
        previous_=common;actual.resize(n);accepted.resize(n);
        for(std::size_t j=0;j<n;++j)if(!aligned(measurements_[j],common,actual[j]) || !aligned(commands_[j],common,accepted[j]))return false;
        return true;
    }
};
} // namespace

struct ReplayLogger::Impl {
    std::array<Frame,capacity> ring;
    std::atomic<std::size_t> produced{0},consumed{0},lost{0};
    std::array<std::atomic<std::size_t>,max_passes> loss{};
    std::atomic<bool> ending{true};
    std::mutex wake_mutex,status_mutex;
    std::condition_variable wake;
    std::thread writer;
    ReplayLogStatus status;
    std::ofstream out;
    std::string session,plan;
    void work(RobotCfg cfg,std::optional<Point> tcp) {
        try {
            Spool trace;
            Dynamics model;
            bool model_ready=tcp && bool(configure_robot_dynamics(cfg,model));
            const auto n=cfg.joint_names.size();
            const auto max_age=static_cast<std::uint64_t>(cfg.safety.state_timeout_s*1e9);
            JointVector zero(n,0.);
            const auto fk=[&](const JointVector& q,Point& target){
                if(!model_ready || !model.update_state(JointState{q,zero,zero},zero))return false;
                const Eigen::Vector3d p=model.get_tool_pose()*Eigen::Vector3d((*tcp)[0],(*tcp)[1],(*tcp)[2]);
                target={p[0],p[1],p[2]};return p.allFinite();
            };
            Alignment alignment(n);std::map<int,LoggedPass> passes;
            std::uint64_t cycle=0,section=0;int last_pass=-1;std::string last_event;
            for(;;) {
                const auto head=consumed.load(std::memory_order_relaxed);
                if(head==produced.load(std::memory_order_acquire)) {
                    if(ending.load(std::memory_order_acquire) && head==produced.load(std::memory_order_acquire))break;
                    std::unique_lock<std::mutex> guard(wake_mutex);
                    wake.wait_for(guard,std::chrono::milliseconds(20),[&]{return ending || head!=produced;});
                    continue;
                }
                const auto& f=ring[head%capacity];
                write_frame(out,f,session,plan,n);
                if(!out)throw std::runtime_error("cannot write replay frames");
                const bool gap=cycle && f.cycle!=cycle+1;
                if(last_pass!=f.pass || gap)alignment=Alignment(n);
                if(last_pass!=f.pass || gap || last_event!=f.event)++section;
                cycle=f.cycle;last_pass=f.pass;last_event=f.event;
                auto& metrics=passes[f.pass];
                JointVector actual,accepted;Point accepted_tcp;
                Trace row;row.section=section;row.pass=f.pass;
                const bool synchronized=alignment.sample(f,max_age,actual,accepted);
                if(synchronized) {
                    if(metrics.accepted_feedback_max.empty())metrics.accepted_feedback_max.assign(n,0.);
                    for(std::size_t j=0;j<n;++j)metrics.accepted_feedback_max[j]=std::max(metrics.accepted_feedback_max[j],std::abs(actual[j]-accepted[j]));
                    ++metrics.joint_comparable;
                }
                if(model_ready && fk(f.q,row.request)) {
                    row.measured=synchronized && fk(accepted,accepted_tcp) && fk(actual,row.actual);
                    if(row.measured){++metrics.comparable;observe(metrics.tcp_tracking_peak_m,std::sqrt(distance2(row.actual,accepted_tcp)));}
                    else ++metrics.missing;
                    trace.append(row);
                } else ++metrics.missing;
                consumed.store(head+1,std::memory_order_release);
            }
            out.close();if(!out)throw std::runtime_error("cannot flush replay frames");
            contour(trace,passes);
            for(int pass=0;pass<max_passes;++pass)
                if(loss[pass].load())passes[pass].dropped=loss[pass].load();
            for(auto& kv:passes) {
                auto& m=kv.second;m.ready=true;

            }
            std::ofstream report(std::filesystem::path(status.path).parent_path()/"replay-review.json");
            report<<std::setprecision(17)<<"{\"recorded_frames\":"<<consumed.load()
                  <<",\"dropped_frames\":"<<lost.load()<<",\"passes\":[";
            bool first=true;
            for(const auto& [pass,m]:passes) {
                if(!first)report<<',';
                first=false;
                report<<"{\"pass\":"<<pass<<",\"joint_comparable\":"<<m.joint_comparable<<",\"accepted_feedback_max\":[";
                for(std::size_t j=0;j<m.accepted_feedback_max.size();++j){if(j)report<<',';report<<m.accepted_feedback_max[j];}
                report<<"],\"comparable\":"<<m.comparable<<",\"missing\":"<<m.missing
                      <<",\"dropped\":"<<m.dropped<<",\"tcp_tracking_peak_m\":";
                if(m.tcp_tracking_peak_m)report<<*m.tcp_tracking_peak_m;else report<<"null";
                report<<",\"tcp_contour_peak_m\":";
                if(m.tcp_contour_peak_m)report<<*m.tcp_contour_peak_m;else report<<"null";
                report<<'}';
            }
            report<<"]}";report.close();if(!report)throw std::runtime_error("cannot persist TCP replay review");
            std::lock_guard<std::mutex> guard(status_mutex);
            status.passes=std::move(passes);status.ready=true;
        } catch(const std::exception& e) {
            ending=true;out.close();std::lock_guard<std::mutex> guard(status_mutex);
            status.error=e.what();status.ready=true;
        }
    }
};

ReplayLogger::ReplayLogger():state_(std::make_unique<Impl>()){}
ReplayLogger::~ReplayLogger(){close();}
void ReplayLogger::start(const std::filesystem::path& dir,const std::string& plan,const std::string& session,
                         const RobotCfg& cfg,std::optional<Point> tcp) {
    close();auto& s=*state_;std::filesystem::create_directories(dir);
    const auto path=dir/"replay-frames.csv";
    if(std::filesystem::exists(path))throw std::runtime_error("replay session record already exists");
    s.out.clear();s.out.open(path);write_header(s.out,cfg.joint_names);
    if(!s.out)throw std::runtime_error("cannot open replay session recording");
    s.out<<std::setprecision(17);
    s.session=session;s.plan=plan;s.produced=0;s.consumed=0;s.lost=0;
    for(auto& counter:s.loss)counter=0;
    const auto n=cfg.joint_names.size();
    for(auto& f:s.ring) {
        for(auto* v:{&f.q,&f.v,&f.a,&f.nominal_q,&f.nominal_v,&f.nominal_a,&f.virtual_q,&f.virtual_v,&f.virtual_a,
                    &f.accepted_q,&f.accepted_v,&f.accepted_a,&f.measured_q,&f.measured_v,&f.measured_a})v->reserve(n);
        f.stamps.reserve(n);f.valid.reserve(n);f.limited.reserve(n);f.torque_limited.reserve(n);
        f.event.reserve(64);f.state.reserve(32);
    }
    {std::lock_guard<std::mutex> guard(s.status_mutex);s.status={};s.status.path=path.string();}
    s.ending=false;
    try{s.writer=std::thread([&s,cfg,tcp]{s.work(cfg,tcp);});}
    catch(...){s.ending=true;s.out.close();throw;}
}
void ReplayLogger::push(std::uint64_t ns,std::uint64_t cycle,double source,int pass,bool reverse,std::size_t index,
                        const std::string& event,const std::string& substate,const JointVector& q,const JointVector& v,
                        const JointVector& a,const RobotCycleOutput& out) {
    auto& s=*state_;if(s.ending.load(std::memory_order_acquire))return;
    const auto tail=s.produced.load(std::memory_order_relaxed);
    if(tail-s.consumed.load(std::memory_order_acquire)>=capacity) {
        ++s.lost;if(pass>=0 && pass<max_passes)++s.loss[pass];return;
    }
    auto& f=s.ring[tail%capacity];
    f.ns=ns;f.cycle=cycle;f.written=out.command_written_ns;f.source=source;f.pass=pass;f.reverse=reverse;f.index=index;f.event=event;f.state=substate;
    f.q=q;f.v=v;f.a=a;f.nominal_q=out.nominal_ref_pos;f.nominal_v=out.nominal_ref_vel;f.nominal_a=out.nominal_ref_acc;
    f.virtual_q=out.virtual_ref_pos;f.virtual_v=out.virtual_ref_vel;f.virtual_a=out.virtual_ref_acc;
    f.accepted_q=out.accepted_ref_pos;f.accepted_v=out.accepted_ref_vel;f.accepted_a=out.accepted_ref_acc;
    f.measured_q=out.joint_state.pos;f.measured_v=out.joint_state.vel;f.measured_a=out.joint_acc;
    f.stamps=out.actuator_state.feedback_received_ns;f.valid=out.actuator_state.feedback_timing_valid;f.limited=out.reference_limited;f.torque_limited=out.torque_limited;
    s.produced.store(tail+1,std::memory_order_release);s.wake.notify_one();
}
void ReplayLogger::finish() noexcept {state_->ending.store(true,std::memory_order_release);state_->wake.notify_one();}
void ReplayLogger::close(){finish();if(state_->writer.joinable())state_->writer.join();}
ReplayLogStatus ReplayLogger::status() const {
    std::lock_guard<std::mutex> guard(state_->status_mutex);auto s=state_->status;s.dropped=state_->lost.load();return s;
}
} // namespace serial_arm::teach_record
