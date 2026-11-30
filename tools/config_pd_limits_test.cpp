// Offline configuration/protocol checks; the only bus below lives in memory.
#include "serial_arm/robot.hpp"
#include "serial_arm/core/gain_quantization.hpp"
#include "dm_hw/damiao.hpp"
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <thread>
using namespace serial_arm;
namespace fs=std::filesystem;
void require(bool condition,const char* message){if(!condition)throw std::runtime_error(message);}
bool near(double a,double b){return std::abs(a-b)<1e-9;}
class MemoryBus final:public MotorBus {
public:
    HardwareCapabilities caps;ActuatorCtrlCmd last;JointVector position,velocity;
    std::size_t writes{0},stops{0},deactivations{0},activations{0};
    explicit MemoryBus(HardwareCapabilities values):caps(std::move(values)),position(caps.size(),0),velocity(caps.size(),0){}
    tl::expected<void,MotorBusErr> configure(const std::string&)override{return {};}
    tl::expected<void,MotorBusErr> connect()override{return {};}
    tl::expected<void,MotorBusErr> activate()override{++activations;return {};}
    tl::expected<void,MotorBusErr> deactivate()override{++deactivations;return {};}
    tl::expected<void,MotorBusErr> stop()override{++stops;return {};}
    tl::expected<void,MotorBusErr> recover()override{return {};}
    tl::expected<ActuatorState,MotorBusErr> read()override{
        ActuatorState state;const auto n=caps.size();state.pos=position;state.vel=velocity;state.tor.assign(n,0);
        state.online.assign(n,1);state.enabled.assign(n,1);state.err_code.assign(n,0);
        const auto stamp=std::chrono::duration_cast<std::chrono::nanoseconds>(Robot::Clock::now().time_since_epoch()).count();
        state.feedback_received_ns.assign(n,stamp);state.feedback_timing_valid.assign(n,1);return state;
    }
    tl::expected<void,MotorBusErr> write(const ActuatorCtrlCmd& value)override{last=value;++writes;return {};}
    const HardwareCapabilities& capabilities()const noexcept override{return caps;}
    std::size_t size()const noexcept override{return caps.size();}
    void cleanup()noexcept override{}
};
void write_yaml(const fs::path& path,const YAML::Node& node){std::ofstream out(path);out<<node;require(bool(out),"cannot write temporary fixture");}
RobotCfg load(const fs::path& path,const HardwareCapabilities& caps){
    const auto result=load_robot_cfg(path.string(),caps);
    if(!result)throw std::runtime_error(path.filename().string()+": "+result.error().message);
    return *result;
}
YAML::Node flat_config(const RobotCfg& cfg){
    YAML::Node root;root["joints"]["names"]=cfg.joint_names;
    auto runtime=root["runtime"];runtime["ctrl_frequency_hz"]=200;runtime["write_enabled"]=false;runtime["model_feedforward_mode"]="NONE";
    auto safety=root["safety"];safety["cmd_timeout_s"]=.1;safety["state_timeout_s"]=.05;safety["max_dt_s"]=.05;safety["numeric_tolerance"]=1e-9;
    safety["require_all_actuators_online"]=true;safety["require_all_actuators_enabled"]=true;safety["require_continuous_cmd"]=false;
    auto recovery=safety["fault_recovery"];recovery["default_mode"]="rigid_hold";recovery["allow_drag_recovery"]=false;
    recovery["require_operator_request"]=true;recovery["recovery_timeout_s"]=30;
    for(std::size_t i=0;i<cfg.joint_names.size();++i)recovery["velocity_tolerance"][cfg.joint_names[i]]=cfg.safety.fault_recovery.velocity_tolerance[i];
    auto limits=root["limits"];limits["min_pos"]=cfg.safety.limits.min_pos;limits["max_pos"]=cfg.safety.limits.max_pos;
    limits["max_vel"]=cfg.safety.limits.max_vel;limits["max_acc"]=cfg.safety.limits.max_acc;limits["max_effort"]=cfg.safety.limits.max_effort;limits["pos_margin"]=cfg.safety.limits.pos_margin;
    auto map=root["mapping"];map["pos_ratio"]=cfg.mapper.pos_ratio;map["tor_ratio"]=cfg.mapper.tor_ratio;map["direction"]=cfg.mapper.direction;map["joint_zero_offset"]=cfg.mapper.joint_zero_offset;map["actuator_zero_offset"]=cfg.mapper.actuator_zero_offset;
    auto control=root["controller"];control["allow_full_cmd"]=false;
    const auto gain=[&](const char* key,const JointImpedanceGains& g){control[key]["kp"]=g.kp;control[key]["kd"]=g.kd;};
    gain("rigid",cfg.ctrller.rigid_gains);gain("compliant",cfg.ctrller.compliant_gains);
    gain("drag",cfg.ctrller.drag_gains);
    auto dynamics=root["dynamics"];dynamics["urdf_path"]=cfg.dynamics.urdf_path;dynamics["base_frame"]=cfg.dynamics.base_frame;dynamics["tool_frame"]=cfg.dynamics.tool_frame;
    dynamics["gravity"]=JointVector{0,0,-9.81};dynamics["gravity_scale"]=cfg.dynamics.gravity_scale;
    return root;
}
int main(int argc,char** argv){try{
    require(argc==3,"usage: config_pd_limits_test REPO TEMP");const fs::path repo=argv[1],temp=argv[2];
    const auto source=repo/"src/robot_supports/robots/dm_arm/description/config/core/dm_arm.yaml";
    auto yaml=YAML::LoadFile(source.string());yaml["model"]["urdf_path"]=fs::weakly_canonical(source.parent_path()/yaml["model"]["urdf_path"].as<std::string>()).string();
    const auto names=yaml["model"]["joint_names"].as<std::vector<std::string>>();HardwareCapabilities caps;
    for(const auto& name:names)caps.push_back({name,-12.5,12.5,30,28,500,5,name,500.0/4095,5.0/4095});
    const auto section=temp/"section.yaml";write_yaml(section,yaml);const auto baseline=load(section,caps);
    auto fractional_direction=YAML::Clone(yaml);fractional_direction["calibration"]["joints"][names[0]]["direction"]=1.5;
    write_yaml(section,fractional_direction);const auto direction_error=load_robot_cfg(section.string(),caps);
    require(!direction_error && direction_error.error().message.find("direction must be -1 or 1")!=std::string::npos,"fractional direction was silently truncated");
    auto scalar=YAML::Clone(yaml);scalar["safety_policy"]["position_margin"]=0;write_yaml(section,scalar);
    require(!load_robot_cfg(section.string(),caps),"scalar position margin was accepted");
    scalar=YAML::Clone(yaml);scalar["capability"]["admittance"]["calibration"]["friction"]["velocity_transition"]=.03;write_yaml(section,scalar);
    require(!load_robot_cfg(section.string(),caps),"scalar friction transition was accepted");
    auto legacy_park=YAML::Clone(yaml);legacy_park["shutdown"]["park_before_disable"]=false;
    write_yaml(section,legacy_park);require(!load_robot_cfg(section.string(),caps),"removed flat shutdown schema was accepted");
    for(const char* path:{"MIT","CSP"}) {
        auto automatic_park=YAML::Clone(yaml);automatic_park["shutdown"]["paths"][path]["park_on_exit"]=true;
        write_yaml(section,automatic_park);const auto automatic_error=load_robot_cfg(section.string(),caps);
        require(!automatic_error && automatic_error.error().message.find("park_on_exit")!=std::string::npos,"removed automatic-exit key was accepted");
    }
    auto optional_park=YAML::Clone(yaml);optional_park["shutdown"]=YAML::Node(YAML::NodeType::Map);
    write_yaml(section,optional_park);const auto disabled_park=load(section,caps);
    require(!disabled_park.shutdown.mit.enabled && !disabled_park.shutdown.csp.enabled && disabled_park.shutdown.mit.park_pos.empty(),"missing parking paths were silently enabled");
    auto enabled=optional_park["shutdown"]["paths"]["MIT"];
    enabled["enabled"]=true;enabled["strategy"]="COMPLIANT_THEN_RIGID";
    write_yaml(section,optional_park);require(!load_robot_cfg(section.string(),caps),"enabled parking accepted missing tolerances");
    for(const auto& name:names) {enabled["position_tolerance"][name]=.01;enabled["velocity_tolerance"][name]=.05;}
    write_yaml(section,optional_park);const auto zero_park=load(section,caps);
    require(zero_park.shutdown.mit.park_pos==JointVector(names.size(),0) && !zero_park.shutdown.csp.enabled && zero_park.shutdown.mit.strategy==ParkingStrategy::COMPLIANT_THEN_RIGID,"enabled path lost its default zero target or strategy");
    auto invalid_strategy=YAML::Clone(optional_park);invalid_strategy["shutdown"]["paths"]["MIT"]["strategy"]="soft";
    write_yaml(section,invalid_strategy);require(!load_robot_cfg(section.string(),caps),"unknown parking strategy was accepted");
    auto outside_zero=zero_park;outside_zero.safety.limits.min_pos[0]=.1;
    const auto zero_error=validate_robot_core_cfg(outside_zero);
    require(!zero_error && zero_error.error().message.find("park_pos is outside")!=std::string::npos && outside_zero.shutdown.mit.park_pos[0]==0,"invalid default zero parking target was clamped or accepted");
    auto vector_fields=YAML::Clone(optional_park);vector_fields["shutdown"]["paths"]["MIT"]["position_tolerance"][names[0]]=.012;
    vector_fields["shutdown"]["paths"]["MIT"]["position_tolerance"][names[1]]=.0002;
    vector_fields["safety_policy"]["fault_recovery"]["velocity_tolerance"][names[0]]=.007;
    vector_fields["capability"]["admittance"]["validation"]["velocity_tolerance"][names[0]]=.004;
    write_yaml(section,vector_fields);const auto independent=load(section,caps);
    require(near(independent.shutdown.mit.position_tolerance[0],.012)&&near(independent.shutdown.mit.position_tolerance[1],.0002),"per-joint parking tolerances were collapsed");
    require(near(independent.safety.fault_recovery.velocity_tolerance[0],.007)&&near(independent.capability.admittance.validation.velocity_tolerance[0],.004),"unrelated velocity tolerances were coupled to parking");
    const auto before_change=temp/"parking-before.yaml";write_yaml(before_change,vector_fields);
    vector_fields["shutdown"]["paths"]["CSP"]["speed_scale"]=.2;write_yaml(section,vector_fields);
    const auto parking_diff=compare_robot_cfg(before_change.string(),section.string(),caps);
    require(parking_diff && std::find(parking_diff->begin(),parking_diff->end(),"shutdown.paths.CSP")!=parking_diff->end() && std::find(parking_diff->begin(),parking_diff->end(),"shutdown.paths.MIT")==parking_diff->end(),"parking diff mixed the two path scopes");
    auto no_stationary_limit=YAML::Clone(yaml);no_stationary_limit["safety_policy"]["fault_recovery"].remove("velocity_tolerance");
    write_yaml(section,no_stationary_limit);require(!load_robot_cfg(section.string(),caps),"fault clearing accepted an unspecified stationary tolerance");
    require(baseline.capability.admittance.enabled,"complete admittance section did not declare observation capability");
    auto removed=YAML::Clone(yaml);removed["capability"]["admittance"]["enabled"]=true;write_yaml(section,removed);
    const auto rejected_toggle=load_robot_cfg(section.string(),caps);
    require(!rejected_toggle && rejected_toggle.error().message.find("enabled")!=std::string::npos,"removed admittance toggle was accepted");
    removed=YAML::Clone(yaml);removed["capability"]=YAML::Node(YAML::NodeType::Map);write_yaml(section,removed);
    require(!load(section,caps).capability.admittance.enabled,"empty capability map declared an observer");
    auto observer_only=YAML::Clone(yaml);observer_only["capability"]["admittance"].remove("controller");observer_only["capability"]["admittance"].remove("joint_enabled");
    observer_only["capability"]["admittance"]["calibration"].remove("friction");write_yaml(section,observer_only);
    const auto observed=load(section,caps);require(observed.capability.admittance.observer_enabled&&!observed.capability.admittance.enabled,"observer still coupled to MDK or friction fitting");
    observer_only["capability"]["admittance"]["controller"]=YAML::Clone(yaml["capability"]["admittance"]["controller"]);write_yaml(section,observer_only);
    require(!load_robot_cfg(section.string(),caps),"controller without joint_enabled accepted");
    auto obsolete=YAML::Clone(yaml);obsolete["safety_policy"]["fault_recovery"]["compliant_recovery"]["kp"]=JointVector{0};write_yaml(section,obsolete);
    require(!load_robot_cfg(section.string(),caps),"old recovery gain block accepted");
    obsolete=YAML::Clone(yaml);obsolete["safety_policy"]["fault_recovery"]["gravity_model_validated"]=true;write_yaml(section,obsolete);
    require(!load_robot_cfg(section.string(),caps),"gravity validation still accepted in old fault policy");
    auto verified=YAML::Clone(yaml);verified["model"]["gravity_model_validated"]=true;write_yaml(section,verified);
    require(load(section,caps).dynamics.gravity_model_validated,"model gravity validation lost");
    verified["model"].remove("gravity_model_validated");write_yaml(section,verified);
    require(!load(section,caps).dynamics.gravity_model_validated,"missing validation silently trusted model");
    auto plain_csp=YAML::Clone(yaml);plain_csp["control"]["runtime"]["control_path"]="CSP";plain_csp["control"].remove("controller");plain_csp.remove("capability");
    for(const auto& name:names)plain_csp["safety_policy"]["max_tracking_error"][name]=.2;
    write_yaml(section,plain_csp);
    require(!load(section,caps).capability.admittance.enabled,"CSP rigid unnecessarily requires MDK or MIT gains");
    write_yaml(section,yaml);
    for(std::size_t i=0;i<names.size();++i)require(near(baseline.safety.limits.max_kp[i],500)&&near(baseline.safety.limits.max_kd[i],5),"hardware-only gain bounds not loaded");
    auto csp=baseline;csp.runtime.control_path=ControlPath::CSP;
    const auto missing_tracking=validate_robot_core_cfg(csp);
    require(!missing_tracking && missing_tracking.error().message.find("safety_policy.max_tracking_error")!=std::string::npos &&
        missing_tracking.error().message.find(names.front())!=std::string::npos,"CSP missing tracking bounds was not diagnosed");
    csp.safety.limits.max_tracking_error.assign(names.size(),.1);
    require(bool(validate_robot_core_cfg(csp)),"valid CSP config was rejected");
    csp.capability.admittance.controller.damping[0]=0;
    require(!validate_robot_core_cfg(csp),"enabled axis with zero damping was accepted");
    csp.capability.admittance.controller.damping[0]=1;csp.capability.admittance.controller.stiffness[0]=0;
    require(!validate_robot_core_cfg(csp),"enabled axis with zero stiffness was accepted");
    yaml["safety_policy"]["max_kp_override"]="invalid unused old value";yaml["safety_policy"]["max_kd_override"]["unknown_axis"]=-std::numeric_limits<double>::infinity();
    write_yaml(section,yaml);const auto ignored=load(section,caps);require(ignored.safety.limits.max_kp==baseline.safety.limits.max_kp,"deprecated sectioned PD altered bounds");
    auto widened=YAML::Clone(yaml);for(const auto& name:names)widened["safety_policy"]["max_effort_override"][name]=1;
    widened["safety_policy"]["max_effort_override"][names[0]]=10000;write_yaml(section,widened);
    require(!load_robot_cfg(section.string(),caps),"effort policy validation was removed");write_yaml(section,yaml);
    auto flat=flat_config(baseline);const auto legacy=temp/"flat.yaml";write_yaml(legacy,flat);const auto missing=load(legacy,caps);
    require(missing.safety.limits.max_kp==baseline.safety.limits.max_kp,"legacy PD keys remain required");
    flat["limits"]["max_kp"]["bad"]="not a vector";flat["limits"]["max_kd"]=JointVector{-1};write_yaml(legacy,flat);
    require(load(legacy,caps).safety.limits.max_kp==baseline.safety.limits.max_kp,"legacy PD values were parsed/validated");
    auto requested=ignored;requested.safety.limits.max_kp={std::numeric_limits<double>::quiet_NaN()};requested.safety.limits.max_kd={-1};
    requested.safety.limits.max_effort[0]=9;requested.safety.limits.max_vel[0]=.5;
    auto refreshed=caps;for(auto& cap:refreshed){cap.max_kp=700;cap.max_kd=7;cap.kp_resolution=700.0/4095;cap.kd_resolution=7.0/4095;}
    const auto connected=resolve_connected_safety_cfg(requested,refreshed);require(bool(connected),"capability refresh retained stale/user PD bounds");
    require(near(connected->limits.max_kp[0],700)&&near(connected->limits.kp_resolution[0],700.0/4095),"refreshed hardware PD/quantum missing");
    require(near(connected->limits.max_effort[0],9)&&near(connected->limits.max_vel[0],.5),"non-PD safety edits were discarded");
    const auto model=ModelLoader{}.load(baseline.dynamics.urdf_path,names);require(bool(model),"test model missing");
    const auto mixed_urdf=temp/"mixed.urdf";
    {std::ofstream file(mixed_urdf);file<<R"(<robot name="mixed"><link name="base"/><link name="link"/><link name="tool"/>
      <joint name="rotary" type="revolute"><parent link="base"/><child link="link"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" velocity="2" effort="10"/></joint>
      <joint name="slide" type="prismatic"><parent link="link"/><child link="tool"/><axis xyz="1 0 0"/><limit lower="0" upper="0.1" velocity="0.02" effort="100"/></joint></robot>)";}
    const auto mixed=ModelLoader{}.load(mixed_urdf.string(),{"rotary","slide"});require(bool(mixed),"mixed-unit model failed to load");
    JointActuatorMapCfg mixed_map{2,{1,100},{1,100},{1,1},{0,0},{0,0}};
    HardwareCapabilities mixed_caps{{"rotary",-2,2,3,10,500,5,"rotary"},{"slide",0,10,2,1,500,5,"slide"}};
    SafetyPolicyCfg mixed_policy;mixed_policy.position_margin={.1,.001};mixed_policy.max_acc={2,.02};
    mixed_policy.max_dt_s=.02;mixed_policy.state_timeout_s=.05;mixed_policy.cmd_timeout_s=.1;
    const auto mixed_resolved=LimitResolver{}.resolve(*mixed,mixed_map,mixed_caps,mixed_policy);
    require(bool(mixed_resolved)&&near(mixed_resolved->joints[0].cmd_min_pos,-.9)&&near(mixed_resolved->joints[1].cmd_min_pos,.001),"rotary and prismatic position margins were mixed");
    require(near(mixed_resolved->joints[0].max_cmd_vel,2)&&near(mixed_resolved->joints[1].max_cmd_vel,.02),"mixed-unit velocity mapping changed scale");
    auto mapping=baseline.mapper;mapping.pos_ratio[0]=2;mapping.tor_ratio[0]=3;mapping.direction[0]=-1;
    SafetyPolicyCfg policy;policy.position_margin.assign(names.size(),0);policy.max_acc.assign(names.size(),10);policy.max_dt_s=.05;policy.state_timeout_s=.05;policy.cmd_timeout_s=.1;
    policy.max_kp_override={-1};policy.max_kd_override={std::numeric_limits<double>::quiet_NaN()};
    const auto resolved=LimitResolver{}.resolve(*model,mapping,caps,policy);require(bool(resolved),"deprecated programmatic overrides were validated");
    require(near(resolved->joints[0].max_kp,3000)&&near(resolved->joints[0].kp_resolution,6*500.0/4095),"gain ratio or quantum mapping incorrect");
    JointActuatorMapper converter;require(bool(converter.configure(mapping)),"test mapping invalid");
    JointCtrlCmd command;command.pos.assign(names.size(),0);command.vel=command.tor=command.kp=command.kd=command.pos;
    command.kp[0]=37*resolved->joints[0].kp_resolution;command.kd[0]=13*resolved->joints[0].kd_resolution;
    const auto mapped=converter.to_actuator_cmd(command);require(bool(mapped),"mapped command invalid");
    require(damiao::encode_mit_gain(static_cast<float>(mapped->kp[0]),500)==37&&damiao::encode_mit_gain(static_cast<float>(mapped->kd[0]),5)==13,"mapped accepted gain changed protocol code");
    const auto restored=resolve_from_safety_cfg(names,to_safety_cfg(*resolved));require(near(restored.joints[0].kd_resolution,6*5.0/4095),"resolved quantum round-trip lost");
    require(!project_protocol_gain(-.01,500,500.0/4095)&&!project_protocol_gain(500.01,500,500.0/4095),"illegal gain silently projected into range");
    require(near(*project_protocol_gain(.082997,500,0),.082997),"continuous backend changed");
    for(unsigned code=0;code<=4095;++code)for(const double maximum:{500.0,5.0}){
        const double center=code*maximum/4095;const auto projected=project_protocol_gain(center,maximum,maximum/4095);
        require(bool(projected)&&damiao::encode_mit_gain(static_cast<float>(*projected),maximum)==code,"MIT gain centre changed code during encoding");
    }
    auto cfg=baseline;cfg.runtime.write_enabled=true;cfg.runtime.model_feedforward_mode=ModelFeedforwardMode::NONE;
    cfg.ctrller.allow_full_cmd=true;
    cfg.ctrller.rigid_gains={JointVector(names.size(),.50001*500/4095),JointVector(names.size(),.50001*5/4095)};
    cfg.capability.admittance={};cfg.hold_compensation.enabled=false;cfg.safety.require_continuous_cmd=false;
    auto bus=std::make_unique<MemoryBus>(caps);auto* memory=bus.get();Robot robot;require(bool(robot.configure(cfg,std::move(bus))),"memory Robot configure failed");
    require(bool(robot.activate()),"memory Robot activate failed");require(bool(robot.set_impedance_mode(JointImpedanceMode::RIGID)),"memory mode failed");
    require(robot.set_calibration_tracking_gains({JointVector(names.size(),499),JointVector(names.size(),4.9)}),"legal protocol gain still restricted by user ceiling");
    const JointImpedanceGains gains{JointVector(names.size(),.082997),JointVector(names.size(),.001738)};
    require(robot.set_calibration_tracking_gains(gains),"legal gains above old policy refused");RobotCycleOutput output;
    for(unsigned k=0;k<125;++k){std::this_thread::sleep_for(std::chrono::milliseconds(5));require(bool(robot.set_cmd(JointPosVelCmd{JointVector(names.size(),0),JointVector(names.size(),0)})),"memory reference rejected");auto cycle=robot.cycle();require(bool(cycle),"memory cycle failed");output=*cycle;}
    require(near(output.requested_kp[0],gains.kp[0])&&near(output.requested_kd[0],gains.kd[0]),"pre-quantization requests not preserved");
    require(near(output.joint_cmd.kp[0],500.0/4095)&&near(output.joint_cmd.kd[0],5.0/4095),"cycle did not apply encodable gains");
    require(output.actuator_cmd.kp==memory->last.kp&&output.joint_cmd.kp==output.effective_kp,"accepted gain telemetry differs from sent command");
    auto illegal=gains;illegal.kp[0]=500.01;require(!robot.set_calibration_tracking_gains(illegal),"gain above protocol maximum accepted");
    auto invalid_command=output.joint_cmd;invalid_command.kp[0]=500.01;
    require(bool(robot.set_full_cmd(invalid_command)),"memory full command setup failed");
    std::this_thread::sleep_for(std::chrono::milliseconds(5));const auto rejected=robot.cycle();
    require(!rejected&&rejected.error().safety_fault.code==SafetyErr::CMD_KP_LIMIT,"illegal runtime gain was silently rounded into range");
    require(robot.is_fault_holding()&&near(memory->last.kp[0],500.0/4095)&&near(memory->last.kd[0],5.0/4095),"initial fault hold bypassed gain projection");
    require(bool(robot.maintain_fault_hold())&&near(memory->last.kp[0],500.0/4095)&&near(memory->last.kd[0],5.0/4095),"maintained fault hold bypassed gain projection");
    require(bool(robot.force_deactivate()),"memory deactivate failed");
    cfg.safety.fault_recovery.allow_drag_recovery=true;cfg.dynamics.gravity_model_validated=true;


    auto recovery_bus=std::make_unique<MemoryBus>(caps);auto* recovery_memory=recovery_bus.get();Robot recovery_robot;
    require(bool(recovery_robot.configure(cfg,std::move(recovery_bus),[](ModelFeedforwardMode,const JointState& state,const JointVector&,const JointVector&,double)->tl::expected<JointVector,ModelFeedforwardErr>{return JointVector(state.pos.size(),0);}))&&bool(recovery_robot.activate()),"recovery memory fixture failed");
    require(bool(recovery_robot.set_impedance_mode(JointImpedanceMode::RIGID)),"recovery memory mode failed");
    auto out_of_range=output.joint_cmd;out_of_range.pos[0]=cfg.safety.limits.max_pos[0]+1;
    require(bool(recovery_robot.set_full_cmd(out_of_range)),"recovery invalid command setup failed");
    std::this_thread::sleep_for(std::chrono::milliseconds(5));const auto position_fault=recovery_robot.cycle();
    if(position_fault) throw std::runtime_error("position safety changed during gain projection: command accepted");
    if(position_fault.error().safety_fault.code!=SafetyErr::CMD_POS_LIMIT)
        throw std::runtime_error("position safety changed during gain projection: robot="+std::to_string(static_cast<int>(position_fault.error().code))+", safety="+std::to_string(static_cast<int>(position_fault.error().safety_fault.code)));
    require(bool(recovery_robot.enter_fault_drag_recovery())&&near(recovery_memory->last.kp[0],0)&&near(recovery_memory->last.kd[0],std::round(cfg.ctrller.drag_gains.kd[0]/(5.0/4095))*(5.0/4095)),"compliant fault recovery bypassed gain projection");
    require(bool(recovery_robot.return_to_fault_rigid_hold())&&near(recovery_memory->last.kp[0],500.0/4095)&&near(recovery_memory->last.kd[0],5.0/4095),"return to rigid fault hold bypassed gain projection");
    require(bool(recovery_robot.force_deactivate()),"recovery memory deactivate failed");
    // Raw half-code damping would predict less than 1 Nm, but nearest encoding
    // produces one full code and exceeds that same unchanged effort limit.
    auto budget_cfg=cfg;budget_cfg.runtime.model_feedforward_mode=ModelFeedforwardMode::GRAVITY;budget_cfg.safety.limits.max_effort[0]=1;budget_cfg.safety.numeric_tolerance=1e-9;
    const double gravity=.9999,negative_velocity=-.1;
    require(gravity-budget_cfg.ctrller.rigid_gains.kd[0]*negative_velocity<1&&gravity-(5.0/4095)*negative_velocity>1+budget_cfg.safety.numeric_tolerance,"half-code torque counterexample invalid");
    const auto gravity_model=[&](ModelFeedforwardMode mode,const JointState&,const JointVector&,const JointVector&,double)->tl::expected<JointVector,ModelFeedforwardErr>{
        JointVector result(names.size(),0);if(mode==ModelFeedforwardMode::GRAVITY)result[0]=gravity;return result;
    };
    for(const bool moving_at_start:{true,false}) {
        auto budget_bus=std::make_unique<MemoryBus>(caps);auto* budget_memory=budget_bus.get();
        if(moving_at_start)budget_memory->velocity[0]=negative_velocity;
        Robot budget_robot;require(bool(budget_robot.configure(budget_cfg,std::move(budget_bus),gravity_model)),"budget memory fixture failed");
        if(moving_at_start) {
            const auto initial=budget_robot.activate();
            require(!initial && initial.error().code==RobotErr::SAFETY_FAILED && initial.error().safety_fault.code==SafetyErr::CMD_EFFORT_LIMIT,
                "quantized over-budget startup command was not rejected");
            require(budget_memory->writes==0 && budget_memory->activations==0 && budget_robot.get_state()==RobotState::INACTIVE,
                "over-budget startup rejected after hardware enable");
            budget_memory->velocity[0]=0;
        }
        require(bool(budget_robot.activate()),"budget memory activation at rest failed");
        if(moving_at_start)budget_memory->velocity[0]=negative_velocity;
        require(bool(budget_robot.set_impedance_mode(JointImpedanceMode::RIGID)),"budget memory mode failed");
        auto bad=output.joint_cmd;bad.kp[0]=500.01;require(bool(budget_robot.set_full_cmd(bad)),"budget fault setup rejected");
        const auto before=budget_memory->writes;std::this_thread::sleep_for(std::chrono::milliseconds(5));require(!budget_robot.cycle(),"budget fault missing");
        if(moving_at_start) {
            require(!budget_robot.is_fault_holding()&&budget_memory->writes==before&&budget_memory->stops>0,"over-budget initial fault hold was written");
        } else {
            require(budget_robot.is_fault_holding()&&near(budget_memory->last.kd[0],5.0/4095),"safe initial fault hold not quantized");
            budget_memory->velocity[0]=negative_velocity;const auto held_writes=budget_memory->writes;
            const auto maintained=budget_robot.maintain_fault_hold();
            require(!maintained&&maintained.error().code==RobotErr::REFERENCE_GOVERNOR_FAILED&&maintained.error().reference_governor_err==ReferenceGovernorErr::INFEASIBLE,"over-budget maintained hold not rejected");
            require(budget_memory->writes==held_writes&&budget_memory->deactivations>0&&!budget_robot.is_fault_holding(),"over-budget maintained fault hold was sent");
        }
        require(bool(budget_robot.force_deactivate()),"budget memory deactivate failed");
    }
    std::cout<<"PASS: deprecated PD configuration ignored; hardware limits/refresh/mapping retained; 8192 code centres, memory Robot accepted gains and fault-hold torque budgets verified\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
