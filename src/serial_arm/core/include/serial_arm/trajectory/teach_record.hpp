#pragma once

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace serial_arm::teach_record {

using Rows = std::vector<std::vector<double>>;
struct Event {
    std::string id, type;
    std::size_t first{}, last{}, visit{};
    double duration_s{};
    std::string origin{"operator"};
};
struct Timing {
    std::uint64_t ns{}, cycle{};
    std::vector<std::int64_t> receive_ns;
    std::vector<std::uint8_t> valid;
    std::uint8_t source{}; // bit 0 begin, bit 1 sampled cycle, bit 2 end, bit 3 operator mark
};
struct Record {
    std::string input_type{"teaching"}, time_source{"nominal"}, pause_policy{"geometry"};
    Rows positions, velocities, accelerations;
    std::vector<double> times_s;
    std::vector<Event> events;
    std::vector<Timing> timing;
    double sample_dt{0.02};
    std::string algorithm;
    double blend_radius_mm{};
};
inline constexpr std::size_t max_samples = 300000;
inline void require(bool condition, const std::string& message) {
    if(!condition) throw std::runtime_error(message);
}

inline void validate_event(const Event& e, std::size_t count) {
    require(!e.id.empty() && e.visit>0 && e.first<=e.last && e.last<count, "invalid event sample range: "+e.id);
    require(e.type=="waypoint" || e.type=="stop" || e.type=="dwell" || e.type=="remove_pause", "invalid event type: "+e.id);
    require(std::isfinite(e.duration_s) && e.duration_s>=0 &&
            (e.type=="dwell" ? e.duration_s>0 : e.duration_s==0), "invalid event duration: "+e.id);
    if(e.type=="stop" || e.type=="waypoint") require(e.first==e.last,"point event requires a single sample: "+e.id);
    if(e.type=="remove_pause") require(e.last>e.first,"pause removal requires an interval: "+e.id);
}
// Use exact stationarity when the recording has no calibrated noise model.
inline void detect_recorded_pauses(Record& r) {
    if(r.pause_policy!="preserve" || r.timing.size()!=r.positions.size() || r.timing.empty())return;
    std::size_t start=0,visit=0;
    for(const auto& e:r.events)visit=std::max(visit,e.visit);
    const auto finish=[&](std::size_t end) {
        if(end<=start || r.times_s[end]-r.times_s[start]<.25)return;
        for(const auto& e:r.events) if((e.type=="dwell" || e.type=="remove_pause") && e.first<=end && start<=e.last)return;
        Event e{"candidate-"+std::to_string(start)+"-"+std::to_string(end),"dwell",start,end,++visit,r.times_s[end]-r.times_s[start],"pause_candidate"};
        r.events.push_back(std::move(e));
    };
    bool tracking=false;
    for(std::size_t i=0;i<r.positions.size();++i) {
        const auto& row=r.timing[i];
        bool fresh=std::all_of(row.valid.begin(),row.valid.end(),[](auto bit){return bit!=0;});
        if(i) {
            const auto& prior=r.timing[i-1];
            fresh=fresh && row.cycle-prior.cycle<=4;
            for(std::size_t j=0;j<row.receive_ns.size();++j)fresh=fresh && row.receive_ns[j]>prior.receive_ns[j];
        }
        if(!fresh) {if(tracking)finish(i-1);tracking=false;continue;}
        if(!tracking){start=i;tracking=true;}
        else if(r.positions[i]!=r.positions[start]){finish(i-1);start=i;}
    }
    if(tracking)finish(r.positions.size()-1);
    std::stable_sort(r.events.begin(),r.events.end(),[](const auto& a,const auto& b){return a.first<b.first;});
}

inline void put_le(std::ostream& out, std::uint64_t value, unsigned width) {
    for(unsigned k=0;k<width;++k)out.put(static_cast<char>((value>>(8*k))&255u));
}
inline std::uint64_t get_le(std::istream& input, unsigned width) {
    std::uint64_t result=0;
    for(unsigned k=0;k<width;++k) {
        const int ch=input.get();
        require(ch!=EOF,"truncated timing.bin");
        result |= static_cast<std::uint64_t>(ch)<<(8*k);
    }
    return result;
}
inline void write_timing(const std::filesystem::path& path,const std::vector<Timing>& rows,std::size_t axes) {
    std::ofstream out(path,std::ios::binary);
    out.write("SATIME02",8); put_le(out,axes,4); put_le(out,rows.size(),4);
    for(const auto& row:rows) {
        require(row.receive_ns.size()==axes && row.valid.size()==axes,"invalid timing dimensions");
        put_le(out,row.ns,8);put_le(out,row.cycle,8);out.put(static_cast<char>(row.source));
        for(auto ns:row.receive_ns) put_le(out,static_cast<std::uint64_t>(ns),8);
        for(std::size_t start=0;start<axes;start+=8) {
            unsigned bits=0;
            for(std::size_t j=start;j<std::min(start+8,axes);++j) if(row.valid[j])bits|=1u<<(j-start);
            out.put(static_cast<char>(bits));
        }
    }
    out.close();require(bool(out),"failed to write timing.bin");
}
inline void read_timing(const std::filesystem::path& path,std::size_t axes,Record& record) {
    std::ifstream in(path,std::ios::binary);
    char magic[8]{};in.read(magic,8);
    const auto count=record.positions.size();
    require(std::string(magic,8)=="SATIME02" && get_le(in,4)==axes && get_le(in,4)==count,"timing.bin dimensions/header mismatch");
    require(std::filesystem::file_size(path)==16+count*(17+8*axes+(axes+7)/8),"timing.bin length mismatch");
    record.times_s.clear();
    for(std::size_t i=0;i<count;++i) {
        Timing row;row.ns=get_le(in,8);row.cycle=get_le(in,8);row.source=static_cast<std::uint8_t>(get_le(in,1));
        require((i==0 ? row.ns==0 : row.ns>record.timing.back().ns && row.cycle>record.timing.back().cycle) &&
                row.source>0 && row.source<=15,"invalid timing at sample "+std::to_string(i));
        for(std::size_t j=0;j<axes;++j) {
            const auto raw=get_le(in,8);
            row.receive_ns.push_back(raw<=static_cast<std::uint64_t>(INT64_MAX)?static_cast<std::int64_t>(raw):-1-static_cast<std::int64_t>(~raw));
        }
        for(std::size_t j=0;j<axes;j+=8) {
            const auto bits=get_le(in,1);
            const auto width=std::min<std::size_t>(8,axes-j);
            require((bits>>width)==0,"invalid timing mask at sample "+std::to_string(i));
            for(std::size_t k=j;k<std::min(j+8,axes);++k)row.valid.push_back(static_cast<std::uint8_t>((bits>>(k-j))&1));
        }
        if(i)for(std::size_t j=0;j<axes;++j) {
            const auto& previous=record.timing.back();
            require(!row.valid[j] || !previous.valid[j] || row.receive_ns[j]>=previous.receive_ns[j],
                    "feedback time regressed at sample "+std::to_string(i)+" axis "+std::to_string(j));
        }
        record.times_s.push_back(static_cast<double>(row.ns)*1e-9);record.timing.push_back(std::move(row));
    }
}

inline std::vector<std::string> split_csv(std::string line) {
    if(!line.empty() && line.back()=='\r')line.pop_back();
    std::vector<std::string> out;std::size_t begin=0;
    for(;;) {
        const auto comma=line.find(',',begin);
        out.push_back(line.substr(begin,comma==std::string::npos?comma:comma-begin));
        if(comma==std::string::npos)break;
        begin=comma+1;
    }
    return out;
}
inline double number(const std::string& value,const std::string& context) {
    std::size_t n=0;double d=0;
    try {d=std::stod(value,&n);} catch(const std::exception&) {throw std::runtime_error("invalid number at "+context);}
    require(n==value.size() && std::isfinite(d),"nonfinite or invalid number at "+context);
    return d;
}
inline Record read_record(const std::filesystem::path& csv_path,const std::filesystem::path& manifest_path,
                          const std::vector<std::string>& joint_names,const std::vector<std::string>& joint_types) {
    Record r;YAML::Node meta;
    const bool versioned=!manifest_path.empty();
    const auto n=joint_names.size();
    require(n>0,"missing trajectory joints");
    if(versioned) {
        meta=YAML::LoadFile(manifest_path.string());
        require(meta["format_version"].as<int>()==2,"unsupported trajectory version");
        r.input_type=meta["input_type"].as<std::string>();
        if(r.input_type=="waypoints" && meta["visits"]) {
            r.algorithm=meta["algorithm"].as<std::string>("");
            require(!r.algorithm.empty(),"invalid saved waypoint algorithm");
            if (meta["blend_radius_mm"]) r.blend_radius_mm=meta["blend_radius_mm"].as<double>();
        }
        const auto filename=r.input_type=="teaching"?"trajectory.csv":r.input_type=="waypoints"?"waypoints.csv":r.input_type=="timed"?"timed.csv":"";
        require(*filename && meta["data_file"].as<std::string>()==filename && csv_path.filename()==filename,"trajectory manifest type/file mismatch");
        require(meta["scope"]["joints"].as<std::vector<std::string>>()==joint_names,"trajectory joint order mismatch");
        const auto units=meta["units"].as<std::vector<std::string>>();
        require(units.size()==n && joint_types.size()==n,"invalid trajectory joint units");
        for(std::size_t j=0;j<n;++j)require(units[j]==(joint_types[j]=="prismatic"?"m":"rad"),"incorrect unit for "+joint_names[j]);
        r.time_source=meta["time_source"].as<std::string>();
        r.pause_policy=meta["pause_policy"].as<std::string>("geometry");
        require(r.pause_policy=="geometry" || r.pause_policy=="preserve","unknown pause policy");
        require((r.input_type=="teaching" && (r.time_source=="observed" || r.time_source=="nominal")) ||
                (r.input_type=="timed" && r.time_source=="specified") || (r.input_type=="waypoints" && r.time_source=="untimed"),
                "invalid input time source");
    }
    std::ifstream data(csv_path);require(bool(data),"trajectory file unavailable");
    std::string line;
    if(r.input_type=="teaching") {
        require(bool(std::getline(data,line)),"missing sample interval");const auto dt=split_csv(line);
        require(dt.size()==2 && dt[0]=="sample_dt","invalid sample interval header");
        r.sample_dt=number(dt[1],"sample_dt");require(r.sample_dt>=.001&&r.sample_dt<=1.0,"unsupported sample interval");
    }
    require(bool(std::getline(data,line)),"missing joint header");
    const auto header=split_csv(line);
    auto expected=joint_names;
    const bool timed=r.input_type=="timed";
    if(timed)expected.insert(expected.begin(),"time_from_start_s");
    const auto base=expected.size();
    bool has_v=false,has_a=false;
    if(timed && header.size()>base){for(const auto& name:joint_names)expected.push_back("dq:"+name);has_v=true;}
    if(timed && header.size()>base+n){for(const auto& name:joint_names)expected.push_back("ddq:"+name);has_a=true;}
    require(header==expected,"trajectory header differs from active joint names, order or derivative groups");
    while(std::getline(data,line)) {
        const auto k=r.positions.size();
        require(k<max_samples,"trajectory exceeds 300000 samples");
        const auto row=split_csv(line);const auto where="sample "+std::to_string(k);
        require(row.size()==header.size(),"invalid column count at "+where);
        std::size_t col=0;
        if(timed) {
            const auto t=number(row[col++],where);
            require(k?t>r.times_s.back():t==0.0,"invalid execution time at "+where);r.times_s.push_back(t);
        } else if(r.input_type=="teaching")r.times_s.push_back(k*r.sample_dt);
        const auto read_axes=[&](Rows& rows) {
            std::vector<double> q;q.reserve(n);
            for(std::size_t j=0;j<n;++j)q.push_back(number(row[col++],where));
            rows.push_back(std::move(q));
        };
        read_axes(r.positions);if(has_v)read_axes(r.velocities);if(has_a)read_axes(r.accelerations);
    }
    require(r.positions.size()>=(r.input_type=="teaching"?20U:2U),"trajectory has too few samples");
    if(versioned) {
        if(r.time_source=="observed") {
            require(meta["timing_file"].as<std::string>()=="timing.bin","invalid trajectory timing file");
            read_timing(csv_path.parent_path()/"timing.bin",n,r);
        } else require(!meta["timing_file"],"unexpected timing file");
        auto events=meta["events"];
        require(!events || events.IsSequence(),"invalid trajectory events");
        std::set<std::string> ids;std::set<std::size_t> visits;
        for(const auto& node:events) {
            Event e{node["id"].as<std::string>(),node["type"].as<std::string>(),node["first"].as<std::size_t>(),
                    node["last"].as<std::size_t>(),node["visit"].as<std::size_t>(),node["duration_s"].as<double>(0.0)};
            e.origin=node["origin"].as<std::string>("operator");
            validate_event(e,r.positions.size());
            require(ids.insert(e.id).second && visits.insert(e.visit).second,"duplicate trajectory event: "+e.id);
            r.events.push_back(std::move(e));
        }
        std::stable_sort(r.events.begin(),r.events.end(),[](const Event& a,const Event& b){return a.first<b.first;});
    }
    return r;
}
} // namespace serial_arm::teach_record
