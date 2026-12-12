#include "serial_arm_hardware_damiao/damiao_motor_bus.hpp"
#include "serial_arm/core/joint_actuator_mapper.hpp"

#include <cmath>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <map>
#include <stdexcept>
#include <thread>

namespace {
using namespace serial_arm;
using namespace serial_arm::transport;

void require(bool ok,const char* message) { if(!ok)throw std::runtime_error(message); }

std::uint64_t clock_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The production registry/channel/MotorControl/DamiaoMotorBus chain is used;
// only the physical receiver is replaced. No tty is opened or robot commanded.
class FakeCanBus final : public CanBus {
public:
    tl::expected<void,CanErr> open() override { return {}; }
    void close() noexcept override {}
    bool is_open() const noexcept override { return true; }
    tl::expected<void,CanErr> send(const CanFrame& frame) override {
        sent_frames.push_back(frame);
        if(fail_send || (fail_next_position && frame.id == 0x101)) {
            fail_next_position = false;
            return tl::make_unexpected(CanErr::WRITE_FAILED);
        }
        if(frame.id==0x7ff && frame.data[2]==damiao::PARAM_READ_CMD) {
            if(frame.data[0]==2 && frame.data[3]==missing_register)return {};
            auto reply=frame;reply.id=master_base+frame.data[0];
            const float value=frame.data[3]==damiao::PMAX?12.5f:
                frame.data[3]==damiao::VMAX?(master_base?10.0f+frame.data[0]:10.0f):torque_limits.at(frame.data[0]);
            std::memcpy(reply.data.data()+4,&value,sizeof(value));
            reply.received_ns=clock_ns();reply.receive_timing_valid=true;
            frames.push_back(reply);
        } else if(frame.id==0x7ff && frame.data[2]==damiao::PARAM_WRITE_CMD) {
            auto reply=frame;reply.id=frame.data[0];reply.received_ns=clock_ns();reply.receive_timing_valid=true;
            frames.push_back(reply);
            if(frame.data[3]==damiao::CTRL_MODE) {
                ++mode_writes;
                last_mode = frame.data[4];
                mode_write_while_enabled |= statuses[frame.data[0]] != 0;
            }
        } else if(frame.id==0x7ff && frame.data[2]==0xcc) {
            ++refresh_requests;feedback(frame.data[0],32768,2048,2048,statuses[frame.data[0]]);
        } else if(frame.data[7]==0xfc || frame.data[7]==0xfd) {
            statuses[frame.id]=frame.data[7]==0xfc?1:0;
            feedback(frame.id,32768,2048,2048,statuses[frame.id]);
        }
        return {};
    }
    tl::expected<CanFrame,CanErr> receive(std::chrono::milliseconds timeout) override {
        ++polls;
        if(timeout.count()>0)++blocking_polls;
        if(frames.empty())return tl::make_unexpected(CanErr::TIMEOUT);
        auto frame=frames.front();frames.pop_front();return frame;
    }
    void flush() noexcept override { frames.clear(); }
    void feedback(std::uint32_t id,std::uint16_t q,std::uint16_t v,std::uint16_t tau,
                  std::uint8_t status=1,std::uint64_t stamp=0,bool timing=true) {
        CanFrame frame;frame.id=master_base?master_base+id:0;frame.size=8;
        frame.data={static_cast<std::uint8_t>((status<<4)|id),static_cast<std::uint8_t>(q>>8),static_cast<std::uint8_t>(q),
            static_cast<std::uint8_t>(v>>4),static_cast<std::uint8_t>((v<<4)|(tau>>8)),static_cast<std::uint8_t>(tau),0,0};
        frame.received_ns=stamp?stamp:clock_ns();frame.receive_timing_valid=timing;
        frames.push_back(frame);
    }
    void reset_counts() { polls=blocking_polls=0; }
    std::size_t polls=0,blocking_polls=0;
    std::size_t mode_writes=0,refresh_requests=0;
    std::uint8_t last_mode=0;
    std::uint32_t master_base=0;
    int missing_register=-1;
    bool mode_write_while_enabled=false, fail_send=false, fail_next_position=false;
    std::vector<CanFrame> sent_frames;
    std::deque<CanFrame> frames;
    std::map<std::uint32_t,std::uint8_t> statuses;
    std::map<std::uint32_t,float> torque_limits;
};

void check_joint_quantum_mapping(const HardwareCapabilities& capabilities) {
    std::vector<std::string> names;
    for(auto it=capabilities.rbegin();it!=capabilities.rend();++it)names.push_back(it->joint_name);
    const auto ordered=capabilities_for_joint_order(capabilities,names);
    require(bool(ordered),"joint capability reordering failed");
    JointActuatorMapCfg map;map.joints_count=ordered->size();
    JointCtrlCmd command;
    command.pos.assign(map.joints_count,0.0);command.vel.assign(map.joints_count,0.0);
    command.tor.assign(map.joints_count,0.0);command.kp.assign(map.joints_count,0.0);
    command.kd.assign(map.joints_count,0.0);
    for(std::size_t i=0;i<map.joints_count;++i) {
        const auto& source=capabilities[capabilities.size()-1-i];
        require((*ordered)[i].effort_resolution==source.effort_resolution &&
            (*ordered)[i].actuator_name==source.actuator_name,
            "torque quantum lost its joint identity during capability reordering");
        map.pos_ratio.push_back(2.5+i);
        map.tor_ratio.push_back(1.5+0.5*i);
        map.direction.push_back(i%2==0?-1:1);
        map.joint_zero_offset.push_back(0.0);map.actuator_zero_offset.push_back(0.0);
        command.tor[i]=(*ordered)[i].effort_resolution*map.tor_ratio[i];
    }
    JointActuatorMapper mapper;
    require(bool(mapper.configure(map)),"nonunit torque mapping configuration failed");
    command.path=ControlPath::CSP;
    command.position_speed_limit.assign(map.joints_count,0.5);
    const auto actuator=mapper.to_actuator_cmd(command);
    require(bool(actuator),"joint torque quantum mapping failed");
    require(actuator->path==ControlPath::CSP,"mapper lost the selected control path");
    require(std::abs(actuator->position_speed_limit.front()-map.pos_ratio.front()*0.5)<1e-14,"POS_VEL speed limit mapping changed");
    for(std::size_t i=0;i<map.joints_count;++i)
        require(std::abs(actuator->tor[i]-map.direction[i]*(*ordered)[i].effort_resolution)<1e-14,
            "one joint torque code must map to one motor torque code independent of pos_ratio");
}

void check_axis_count(std::size_t count,bool b601=false) {
    DamiaoBusCfg cfg;cfg.bus="offline-runtime-feedback-"+std::to_string(count);
    cfg.serial_port="/offline/damiao-runtime-"+std::to_string(count);
    cfg.refresh_state_in_read=false;
    for(std::size_t i=0;i<count;++i)
        cfg.actuators.push_back({"motor"+std::to_string(i),"joint"+std::to_string(i),
            static_cast<std::uint32_t>(i+1),b601?static_cast<std::uint32_t>(0x11+i):0,
            b601?(i<3?"DM4340P":"DM4310"):(i%2==0?"DM4340":"DM4310")});
    auto physical=std::make_shared<FakeCanBus>();
    if(b601)physical->master_base=0x10;
    for(std::size_t i=0;i<count;++i)physical->torque_limits[i+1]=10.0f+static_cast<float>(i);
    BusResourceDescriptor resource{BusResourceKind::CAN,cfg.serial_port,
        "damiao_usb2can|baudrate="+std::to_string(cfg.baudrate),tty_ownership_key(cfg.serial_port)};
    auto registration=acquire_can_channel(cfg.bus,resource,[&]{return physical;});
    require(bool(registration),"fake physical bus registration failed");
    if(count==1) {
        damiao::Motor motor(damiao::DMJH11,1,0);
        damiao::MotorControl sdk(*registration);
        sdk.add_motor(&motor);
        require(sdk.control_pos_vel(motor,1.25f,0.5f,false),"POS_VEL send failed");
        const auto frame=physical->sent_frames.back();
        float pos=0,vel=0;
        std::memcpy(&pos,frame.data.data(),sizeof(pos));
        std::memcpy(&vel,frame.data.data()+4,sizeof(vel));
        require(frame.id==0x101 && pos==1.25f && vel==0.5f,"POS_VEL frame encoding changed");
        physical->fail_send=true;
        require(!sdk.control_pos_vel(motor,1.25f,0.5f,false),"POS_VEL send failure was swallowed");
        physical->fail_send=false;
    }
    {
        DamiaoMotorBus observer;
        require(bool(observer.configure(cfg)) && bool(observer.connect()),"read-only connection failed");
        const auto modes=physical->mode_writes;
        const auto observation=observer.observe();
        require(bool(observation),"disabled observation failed");
        for(auto enabled:observation->enabled)require(enabled==0,"observation enabled an actuator");
        const auto frames=physical->sent_frames.size();
        observer.cleanup();
        require(physical->mode_writes==modes && physical->sent_frames.size()==frames,
            "closing read-only hardware connection sent a control command");
    }
    DamiaoMotorBus bus;
    require(bool(bus.configure(cfg)),"hardware configuration failed");
    if(b601) {
        for(auto reg:{damiao::PMAX,damiao::VMAX,damiao::TMAX}) {
            physical->missing_register=reg;
            require(!bus.connect(),"missing range register did not fail the connection");
            require(bus.capabilities().front().max_effort==28 && bus.capabilities().front().max_vel==10,
                "partial range readback overwrote a previously configured axis");
        }
        physical->missing_register=-1;
    }
    for(std::size_t i=0;i<count;++i) {
        const double configured_tau=(b601?i<3:i%2==0)?28.0:10.0;
        const double configured_vel=b601?(i<3?10.:30.):(i%2==0?8.:30.);
        require(bus.capabilities()[i].max_vel==configured_vel && bus.capabilities()[i].max_pos==12.5,
            "configured motor protocol bounds are incorrect");
        require(std::abs(bus.capabilities()[i].effort_resolution-2.0*configured_tau/4095.0)<1e-14,
            "configured model torque quantum was not exposed");
    }
    require(bool(bus.connect()),"hardware parameter handshake failed");
    for(const auto& frame:physical->sent_frames)
        require(frame.id!=0x7ff || frame.data[2]!=damiao::PARAM_WRITE_CMD,"readback sent a register write");
    require(bus.capabilities().front().supports_csp,"position mode capability missing");
    require(!bus.select_control_path(ControlPath::CSP),"missing speed limit must be rejected");
    require(bool(bus.select_control_path(ControlPath::CSP, ActuatorVector(count, 0.5))),"position mode selection failed");
    require(bool(bus.select_control_path(ControlPath::MIT)),"MIT selection failed");
    for(std::size_t i=0;i<count;++i) {
        const auto& cap=bus.capabilities()[i];const double confirmed_tau=10.0+i;
        const double confirmed_vel=b601?11.0+i:10.0;
        require(cap.max_vel==confirmed_vel && std::abs(cap.velocity_resolution-2*confirmed_vel/4095.)<1e-14,
            "confirmed VMAX did not refresh velocity range and resolution");
        require(cap.max_effort==confirmed_tau &&
            std::abs(cap.effort_resolution-2.0*confirmed_tau/4095.0)<1e-14,
            "confirmed TMAX did not refresh the torque quantum");
        require(cap.kp_resolution==500.0/4095.0 && cap.kd_resolution==5.0/4095.0,
            "torque resolution changed existing PD protocol resolutions");
    }
    check_joint_quantum_mapping(bus.capabilities());

    physical->reset_counts();
    for(std::size_t i=0;i<count;++i)physical->feedback(i+1,33000+i,2200+i,2100+i);
    const auto latest=clock_ns();
    physical->feedback(1,34000,2250,2150,1,latest,false);
    auto state=bus.read();
    require(bool(state),"runtime read failed");
    require(physical->blocking_polls==0,"runtime read waited for motor replies");
    require(physical->frames.empty(),"runtime read did not drain queued feedback");
    require(physical->polls==count+2,"runtime drain did not stop at first empty poll");
    require(state->feedback_received_ns.front()==latest,"latest real feedback timestamp was not retained");
    require(state->feedback_timing_valid.front()==0,"invalid feedback timing was promoted to valid");
    require(std::abs(state->pos.front()-(34000.0*25.0/65535.0-12.5))<2e-6,"position codec or latest-frame selection changed");
    const auto first_vel=bus.capabilities().front().max_vel;
    require(std::abs(state->vel.front()-(2250.0*2*first_vel/4095.0-first_vel))<2e-6,"confirmed velocity codec changed");
    if(b601) {
        for(std::size_t i=1;i<count;++i)
            require(std::abs(state->pos[i]-((33000.+i)*25./65535.-12.5))<2e-6,"incorrect Master ID feedback route");
        physical->feedback(1,30500,2020,2050);
        physical->frames.back().id=0x12;
        const auto mismatched=bus.read();
        require(mismatched && mismatched->feedback_received_ns==state->feedback_received_ns,
            "mismatched motor and Master IDs were accepted");
        std::cout<<"PASS B601 V4 (V1.1) DM4340P / DM4310, Master IDs, register failure and atomic range refresh\n";
    }
    for(auto online:state->online)require(online==1,"fresh motor was marked offline");

    const auto before=*state;
    physical->reset_counts();
    auto empty=bus.read();
    require(bool(empty),"empty runtime poll failed");
    require(physical->blocking_polls==0 && physical->polls==1,"empty runtime poll blocked or busy-looped");
    require(empty->feedback_received_ns==before.feedback_received_ns && empty->pos==before.pos &&
        empty->feedback_timing_valid==before.feedback_timing_valid,"cached feedback was rewritten as fresh");
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    auto stale=bus.read();
    require(bool(stale),"stale read must preserve timestamps for Safety");
    for(auto online:stale->online)require(online==0,"original feedback timeout was bypassed");
    require(stale->feedback_received_ns==before.feedback_received_ns,"stale timestamp was refreshed");
    std::cout<<"PASS "<<count<<" axes: nonblocking drain, real timing, empty cache and unchanged stale timeout\n";
    std::cout<<"PASS "<<count<<" axes: configured/confirmed torque quantum, joint order and nonunit torque mapping\n";
    if(count==1) {
        ActuatorCtrlCmd initial;
        initial.path=ControlPath::MIT;initial.pos={1.0};initial.vel={0};initial.tor={.2};initial.kp={10};initial.kd={.4};
        const auto before_mit_activation=physical->sent_frames.size();
        require(bool(bus.activate(initial)),"current-position MIT activation failed");
        const auto& mit_frames=physical->sent_frames;
        const auto mit_enable=std::find_if(mit_frames.begin()+before_mit_activation,mit_frames.end(),[](const auto& f){return f.id==1 && f.data[7]==0xfc;});
        require(mit_enable!=mit_frames.end() && std::next(mit_enable)!=mit_frames.end() && std::next(mit_enable)->id==1 && std::next(mit_enable)->data[7]!=0xfc,
            "MIT current-position command must immediately follow enable");
        const auto& first_mit=*std::next(mit_enable);
        const auto encoded_anchor=(static_cast<unsigned>(first_mit.data[0])<<8)|first_mit.data[1];
        require(encoded_anchor>=32767 && encoded_anchor<=32769,"MIT startup reused an old target instead of disabled feedback");
        const auto encoded_kp=(static_cast<unsigned>(first_mit.data[3]&0x0f)<<8)|first_mit.data[4];
        require(encoded_kp>0,"MIT startup omitted Core's prevalidated holding gains");
        require(physical->mode_writes==1,"activation skipped MIT mode confirmation");
        require(!physical->mode_write_while_enabled,"mode switched while enabled");
        require(!bus.select_control_path(ControlPath::MIT),"active path change must be rejected");
        physical->reset_counts();
        require(bool(bus.read()) && physical->blocking_polls==0,"first read after startup blocked");
        const auto before_disable=physical->sent_frames.size();
        require(bool(bus.deactivate()),"explicit disable/status confirmation changed");
        require(physical->sent_frames.size()>before_disable,"deactivation omitted disable");
        for(auto it=physical->sent_frames.begin()+before_disable;it!=physical->sent_frames.end();++it)
            require(((it->id==1 && it->data[7]==0xfd) || (it->id==0x7ff && it->data[2]==0xcc)),"deactivation inserted a private PD command");
        require(bool(bus.select_control_path(ControlPath::CSP, ActuatorVector(count, 0.5))),"position path selection failed");
        const auto before_activation=physical->sent_frames.size();
        require(!bus.activate() && physical->sent_frames.size()==before_activation,"bare activation enabled without an explicit first command");
        ActuatorCtrlCmd first_position;first_position.path=ControlPath::CSP;
        first_position.pos={0};first_position.vel={0};first_position.tor={0};first_position.kp={0};first_position.kd={0};first_position.position_speed_limit={.5};
        require(bool(bus.activate(first_position)),"position mode activation failed");
        const auto& frames=physical->sent_frames;
        auto enable_it=std::find_if(frames.begin()+before_activation,frames.end(),[](const auto& f) {
            return f.id==1 && f.data[7]==0xfc;
        });
        require(enable_it!=frames.end() && std::next(enable_it)!=frames.end() && std::next(enable_it)->id==0x101,
            "position hold must immediately follow enable");
        float anchor=0;std::memcpy(&anchor,std::next(enable_it)->data.data(),sizeof(anchor));
        require(std::abs(anchor-(32768.0*25.0/65535.0-12.5))<2e-6,"hold was not anchored to disabled feedback");
        float anchor_speed=0;std::memcpy(&anchor_speed,std::next(enable_it)->data.data()+4,sizeof(anchor_speed));
        require(anchor_speed==0.5f,"initial hold exceeded selected position speed limit");
        require(physical->mode_writes==2 && physical->last_mode==damiao::POS_VEL_MODE && !physical->mode_write_while_enabled,"position mode was not selected while disabled");
        ActuatorCtrlCmd position;
        position.path=ControlPath::CSP;
        position.pos={0.25};position.vel={0.0};position.kp={0.0};position.kd={0.0};position.tor={0.0};
        position.position_speed_limit={0.5};
        physical->reset_counts();
        require(bool(bus.write(position)),"position command failed");
        require(physical->sent_frames.back().id==0x101 && physical->polls==0,"position frame or asynchronous send changed");
        physical->fail_send=true;
        require(!bus.write(position),"position transport error was swallowed");
        physical->fail_send=false;
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        const auto before_stop=physical->sent_frames.size();
        require(bool(bus.stop()),"direct disable fallback failed with stale feedback");
        require(physical->statuses[1]==0,"stop fallback left the motor enabled");
        for(auto it=physical->sent_frames.begin()+before_stop;it!=physical->sent_frames.end();++it)
            require(((it->id==1 && it->data[7]==0xfd) || (it->id==0x7ff && it->data[2]==0xcc)),"stop fallback transmitted an independent hold command");
        const auto before_failed_activation=physical->sent_frames.size();
        physical->fail_next_position=true;
        require(!bus.activate(first_position),"failed initial position hold must abort activation");
        require(physical->statuses[1]==0,"failed initial position hold must disable the motor");
        const auto& failed_frames=physical->sent_frames;
        auto failed_enable=std::find_if(failed_frames.begin()+before_failed_activation,failed_frames.end(),[](const auto& f) {
            return f.id==1 && f.data[7]==0xfc;
        });
        require(failed_enable!=failed_frames.end() && std::next(failed_enable)!=failed_frames.end() &&
            std::next(failed_enable)->id==0x101 && std::next(failed_enable,2)!=failed_frames.end() &&
            std::next(failed_enable,2)->id==1 && std::next(failed_enable,2)->data[7]==0xfd,
            "failed first hold must immediately send disable");
        cfg.refresh_state_in_read=true;
        require(bool(bus.configure(cfg)) && bool(bus.connect()),"explicit-refresh configuration failed");
        const auto requests=physical->refresh_requests;
        auto refreshed=bus.read();
        require(bool(refreshed) && physical->refresh_requests==requests+1 && refreshed->online.front(),
            "explicit refresh no longer performs its target-specific query");
        std::cout<<"PASS explicit activation, confirmed MIT switch, disable and requested synchronous refresh\n";
    }
}
}

void check_yaml_configuration() {
    const auto path=std::filesystem::temp_directory_path()/("damiao-config-"+std::to_string(clock_ns())+".yaml");
    const auto base=YAML::Load(R"(damiao:
  serial_port: /offline/config-only
  baudrate: 921600
  refresh_state_in_read: false
  feedback_timeout_s: 0.05
  activation_retries: 3
  startup_read_cycles: 5
  actuators:
    joint: {name: motor, motor_id: 1, master_id: 0, motor_type: DM4310}
)");
    const auto configure=[&](const YAML::Node& node){std::ofstream(path)<<node;DamiaoMotorBus bus;return bool(bus.configure(path.string()));};
    require(configure(base),"configuration without removed stop fields was rejected");
    for(const auto* type:{"DM4340","DM4340P","DM4340_48V","UNKNOWN"}) {
        auto changed=YAML::Clone(base);changed["damiao"]["actuators"]["joint"]["motor_type"]=type;
        require(configure(changed)==(std::string(type)!="UNKNOWN"),"motor type validation mismatch");
    }
    for(const char* key:{"stop_kp","stop_kd","stop_cycles"}) {
        auto changed=YAML::Clone(base);changed["damiao"][key]=1;
        require(!configure(changed),"removed backend stop field was accepted");
    }
    for(const char* key:{"activation_retries","startup_read_cycles"}) {
        for(const double value:{0.0,-1.0,1.5}) {
            auto changed=YAML::Clone(base);changed["damiao"][key]=value;
            require(!configure(changed),"backend retry/read count accepted a non-positive integer");
        }
    }
    std::filesystem::remove(path);
}

int main() {
    try {
        require(ActuatorCapability{}.effort_resolution==0.0,"undeclared torque resolution must remain unknown");
        check_yaml_configuration();check_axis_count(1);check_axis_count(6);check_axis_count(6,true);
    }
    catch(const std::exception& error) { std::cerr<<error.what()<<'\n';return 1; }
}
