#pragma once

#include <tl/expected.hpp>
#include <tl/optional.hpp>

#include "serial_arm/config/config.hpp"
#include "serial_arm/core/joint_actuator_mapper.hpp"
#include "serial_arm/core/joints_ctrller.hpp"
#include "serial_arm/core/safety.hpp"
#include "serial_arm/core/dt_overrun_watchdog.hpp"
#include "serial_arm/core/reference_governor.hpp"
#include "serial_arm/hardware/motor_bus.hpp"
#include "serial_arm/interaction/runtime/interaction_state.hpp"
#include "serial_arm/interaction/runtime/interaction_controller.hpp"
#include "serial_arm/interaction/runtime/feedback_aligner.hpp"
#include "serial_arm/interaction/runtime/observation_velocity.hpp"

#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <optional>

namespace serial_arm {

// ! ========================= 接 口 变 量 / 结 构 体 / 枚 举 声 明 ========================= ! //

/**
 * @brief Robot 生命周期状态
 */
enum class RobotState {
    UNCONFIGURED, ///< 尚未完成模块配置
    INACTIVE,     ///< 已配置但未使能硬件
    ACTIVE,       ///< 正常控制周期运行中
    FAULT,        ///< 已触发故障，必须显式 reset_fault()
};

/**
 * @brief 模型前馈计算错误
 */
enum class ModelFeedforwardErr {
    NOT_CONFIGURED, ///< 非 NONE 模式未提供计算函数
    INVALID_INPUT,  ///< 输入状态无效
    INVALID_MODE,   ///< 模型前馈模式无效
    COMPUTE_FAILED, ///< 动力学计算失败
};

/**
 * @brief Robot 顶层错误类型
 */
enum class RobotErr {
    NOT_CONFIGURED,            ///< 尚未完成 configure()
    ALREADY_CONFIGURED,        ///< 已经完成配置，禁止重复配置
    INVALID_CFG,               ///< 配置内容非法
    NULL_MOTOR_BUS,            ///< 传入的 MotorBus 为空
    MOTOR_BUS_SIZE_MISMATCH,   ///< MotorBus 数量与关节数量不一致
    WRITE_DISABLED,            ///< 配置禁止写入执行器
    NOT_ACTIVE,                ///< 当前状态不是 ACTIVE
    NOT_INACTIVE,              ///< 当前状态不是 INACTIVE
    ALREADY_ACTIVE,            ///< 当前已经处于 ACTIVE
    FAULTED,                   ///< 当前处于 FAULT
    NOT_FAULTED,               ///< 当前并未处于 FAULT
    INVALID_TIME,              ///< 时间戳回退或不合法

    MOTOR_BUS_CONNECT_FAILED,       ///< MotorBus connect() 失败
    MOTOR_BUS_ACTIVATE_FAILED,      ///< MotorBus activate() 失败
    MOTOR_BUS_READ_FAILED,          ///< MotorBus read() 失败
    MOTOR_BUS_WRITE_FAILED,         ///< MotorBus write() 失败
    MOTOR_BUS_DEACTIVATE_FAILED,    ///< MotorBus deactivate() 失败
    MOTOR_BUS_RECOVER_FAILED,       ///< MotorBus recover() 失败

    MAPPER_FAILED,              ///< 关节/执行器映射失败
    CTRLLER_FAILED,             ///< 控制器失败
    SAFETY_FAILED,              ///< 安全检查失败
    MODEL_FEEDFORWARD_FAILED,   ///< 模型前馈计算失败
    INVALID_MODEL_FEEDFORWARD,  ///< 模型前馈结果非法
    INTERACTION_FAILED,         ///< 导纳能力计算失败
    FAULT_RECOVERY_NOT_ALLOWED, ///< 当前故障不允许柔性恢复或清故障
    REFERENCE_GOVERNOR_FAILED,
    MOTION_SOURCE_BUSY,
    CALIBRATION_RESPONSE_UNSTABLE, ///< 标定监督器确认参考未要求的持续位置往复
    ADMITTANCE_NOT_VALIDATED, ///< 当前 CSP 外力或响应验收未完成
};

/**
 * @brief Robot 故障详情
 */
struct RobotFault {
    RobotErr code{ RobotErr::INVALID_CFG };                             ///< 顶层故障码
    MotorBusErr motor_bus_err{ MotorBusErr::INVALID_CFG };              ///< MotorBus 子错误
    JointActuatorMapErr mapper_err{ JointActuatorMapErr::INVALID_CFG }; ///< 映射器子错误
    JointCtrllerErr ctrller_err{ JointCtrllerErr::INVALID_CFG };        ///< 控制器子错误
    SafetyFault safety_fault{};                                         ///< 安全检查子错误详情
    ModelFeedforwardErr model_feedforward_err{
        ModelFeedforwardErr::COMPUTE_FAILED
    };                                                                  ///< 模型前馈子错误
    ReferenceGovernorErr reference_governor_err{ ReferenceGovernorErr::INVALID_INPUT };
    InteractionControllerErr interaction_err{ InteractionControllerErr::INVALID_CFG }; ///< 导纳能力子错误
};

/**
 * @brief 单次 Robot 控制周期输出
 */
struct RobotCycleOutput {
    ActuatorState actuator_state;     ///< 本周期执行器状态
    JointState joint_state;           ///< 本周期关节状态
    JointVector joint_acc;            ///< 本周期关节加速度估计
    JointVector joint_ref_acc;        ///< 本周期关节参考加速度
    JointVector model_feedforward;    ///< 本周期模型前馈力矩
    JointCtrlCmd joint_cmd;           ///< Safety 检查后的关节命令
    ActuatorCtrlCmd actuator_cmd;      ///< 实际发送的执行器命令
    bool joint_acc_valid{ false };
    double feedback_age_ms{ std::numeric_limits<double>::quiet_NaN() };
    double dt{ 0.0 };                 ///< 本周期使用的时间步长
    std::uint64_t command_written_ns{0}; ///< Successful bus write completion, host steady clock

    JointImpedanceMode interaction_mode{JointImpedanceMode::RIGID};
    ControlPath control_path{ControlPath::MIT};
    JointGainProfile gain_profile{JointGainProfile::RIGID};
    GainSource gain_source{GainSource::CONFIGURED};
    JointVector effective_kp,effective_kd,hold_target_pos,hold_integral_torque;
    JointVector requested_kp,requested_kd; ///< 协议量化前的本周期增益；joint_cmd 为可编码增益
    bool hold_integrator_frozen{true};
    std::vector<std::string> hold_integrator_freeze_reasons;
    JointVector calibration_disturbance;
    double parameter_update_progress{ 1.0 };
    bool observer_valid{ false };
    JointState observer_state; ///< 新测量时各轴插值到同一时间的关节状态
    std::uint64_t observer_timestamp_ns{0};
    bool new_measurement{ false };
    double measurement_dt{ 0.0 };
    double feedback_skew_ms{ std::numeric_limits<double>::quiet_NaN() };
    JointVector nominal_ref_pos, nominal_ref_vel, nominal_ref_acc;
    JointVector virtual_ref_pos, virtual_ref_vel, virtual_ref_acc;
    JointVector accepted_ref_pos, accepted_ref_vel, accepted_ref_acc;
    JointVector predicted_total_torque;
    std::vector<std::uint8_t> reference_limited, torque_limited;
    JointVector delta_q_ddot;
    bool admittance_active{ false };                       ///< 本周期导纳是否真正参与控制
    InteractionState interaction_state;                       ///< Interaction runtime state
    JointVector residual_raw;                              ///< 正式 observer 的 raw residual
    JointVector full_id_residual_raw;                      ///< FULL-ID 对照 residual，仅诊断
    JointVector residual_filtered;                         ///< 兼容字段，当前与 residual_raw 相同
    JointVector bias_compensated;                          ///< residual_filtered - torque_bias
    JointVector friction_residual_hat;                      ///< 速度相关摩擦 residual 预测
    JointVector friction_compensated;                       ///< bias 后减去摩擦 residual
    JointVector tau_ext_hat;                               ///< threshold 后外力矩估计
    JointVector delta_q;                                   ///< 导纳位置修正
    JointVector delta_q_dot;                               ///< 导纳速度修正
    std::vector<std::uint8_t> torque_threshold_active;     ///< deadband 正在抑制小 residual 的标志
    std::vector<std::uint8_t> delta_q_limited;             ///< 导纳位置限幅标志
    std::vector<std::uint8_t> delta_q_dot_limited;         ///< 导纳速度限幅标志
    std::vector<std::uint8_t> safety_position_margin_active; ///< Safety 剩余位置空间收窄标志
    std::vector<std::uint8_t> safety_velocity_margin_active; ///< Safety 剩余速度空间收窄标志
};

/**
 * @brief 接入 Robot 的模型前馈函数
 */
using ModelFeedforwardFn = std::function<tl::expected<JointVector, ModelFeedforwardErr>(ModelFeedforwardMode, const JointState&, const JointVector&, const JointVector&, double)>;

struct MeasuredDynamicsSnapshot {
    JointVector gravity;
    JointVector coriolis;
    std::vector<JointVector> mass_matrix;
};

using InteractionModelState = MeasuredDynamicsSnapshot;

using InteractionModelStateFn = std::function<tl::expected<InteractionModelState, ModelFeedforwardErr>(const JointState&, double)>;

// ! ========================= 接 口 类 / 函 数 声 明 ========================= ! //

/**
 * @brief SerialArm 顶层控制闭环
 */
class Robot {
public:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    Robot() = default;
    /**
     * @brief 释放 Robot 持有的硬件资源并尽力安全失能
     */
    ~Robot();

    Robot(const Robot&) = delete;
    Robot& operator=(const Robot&) = delete;
    Robot(Robot&&) = delete;
    Robot& operator=(Robot&&) = delete;

    /**
     * @brief 配置 Robot 并接管 MotorBus 所有权
     * @param cfg Robot 完整配置
     * @param motor_bus 待接管的 MotorBus 实例
     * @param model_feedforward 可选模型前馈函数
     * @return 配置成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> configure(
        const RobotCfg& cfg,
        std::unique_ptr<MotorBus> motor_bus,
        ModelFeedforwardFn model_feedforward = {},
        InteractionModelStateFn interaction_model_state = {});
    /** 打开硬件连接并刷新实际能力，不使能或发送运动命令 */
    tl::expected<void, RobotFault> connect();
    /** 读取 INACTIVE 硬件反馈，不使能；越界和驱动故障仍可用于诊断 */
    tl::expected<RobotCycleOutput, RobotFault> observe();
    bool is_connected() const noexcept { return connected_; }
    /**
     * @brief 先验证未使能反馈，再以当前位首命令使能并初始化控制器
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> activate();
    /**
     * @brief 设置跟踪参考命令
     * @param cmd 跟踪命令
     * @param now 当前时间点
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> set_cmd(const JointCmd& cmd, TimePoint now = Clock::now(), bool continuous = false, std::optional<JointVector> acceleration = std::nullopt);
    void finish_continuous_reference() noexcept { analytic_reference_.reset(); if(!full_command_active_) continuous_cmd_=false; }
    /**
     * @brief 设置需要持续刷新的完整 Joint 控制命令
     * @param cmd 完整关节控制命令
     * @param now 当前时间点
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> set_gravity_verification_active(bool active);
    void invalidate_gravity_validation() noexcept { cfg_.dynamics.gravity_model_validated=false; cfg_.capability.admittance.validation={}; }
    tl::expected<void, RobotFault> set_full_cmd(const JointCtrlCmd& cmd, TimePoint now = Clock::now());
    /**
     * @brief 切换阻抗模式
     * @param mode 目标阻抗模式
     * @param now 当前时间点
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> set_impedance_mode(JointImpedanceMode mode, TimePoint now = Clock::now(), HoldTargetPolicy target_policy=HoldTargetPolicy::PRESERVE_NOMINAL);
    // FAULT permits validated configuration restoration only, without execution
    tl::expected<void,RobotFault> set_calibration_model_feedforward_mode(ModelFeedforwardMode mode);
    void clear_calibration_model_feedforward_mode();
    // Short calibration-only additive torque, before the normal governor and
    // Safety checks; expires unless refreshed and never bypasses total effort
    tl::expected<void,RobotFault> set_calibration_disturbance(const JointVector& torque, TimePoint now=Clock::now());
    void clear_calibration_disturbance() noexcept;
    const JointVector& get_hold_target() const noexcept;
    // FAULT permits validated configuration restoration only, without execution
    tl::expected<void,RobotFault> set_hold_compensation_cfg(const HoldCompensationCfg& cfg);
    const HoldCompensationCfg& get_hold_compensation_cfg() const noexcept;
    JointGainProfile get_gain_profile() const noexcept;
    /** Temporary hold gains used only by automatic static model identification.
     * They never modify the robot configuration or other impedance modes.
     * The override is cleared on leaving RIGID and on deactivation
     */
    bool begin_calibration_hold(const JointImpedanceGains& gains);
    bool set_calibration_hold_gains(const JointImpedanceGains& gains);
    void clear_calibration_hold_gains() noexcept;
    // Temporary ramped gains for trajectory tracking or independent hold
    // verification. Active only in the matching impedance mode and never saved
    bool set_calibration_tracking_gains(const JointImpedanceGains& gains, JointImpedanceMode mode=JointImpedanceMode::RIGID);
    // Explicit temporary runtime gains; only accepted while motors are INACTIVE
    bool set_runtime_impedance_gains(JointImpedanceMode mode, const JointImpedanceGains& gains);
    void clear_calibration_tracking_gains() noexcept;
    // Reject an observed unstable calibration response through the existing
    // latched STOP_HOLD reaction; never retain the rejected candidate gains.
    tl::expected<void, RobotFault> stop_calibration_response();
    /**
     * @brief 设置模型前馈模式
     * @param mode 目标模型前馈模式
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> set_model_feedforward_mode(ModelFeedforwardMode mode);
    /**
     * @brief 更新导纳配置；ACTIVE 仅允许同策略调参，M/D/K 连续过渡并保留已接受虚拟状态
     */
    tl::expected<void, RobotFault> set_admittance_cfg(const AdmittanceCapabilityCfg& cfg);
    tl::expected<void, RobotFault> set_admittance_validation(bool active);
    bool is_admittance_validation_active() const noexcept { return admittance_validation_active_; }
    tl::expected<void, RobotFault> set_control_path(ControlPath path);
    ControlPath get_control_path() const noexcept { return cfg_.runtime.control_path; }
    /**
     * @brief 获取当前进程正在使用的导纳能力配置
     */
    const AdmittanceCapabilityCfg& get_admittance_cfg() const noexcept;
    /**
     * @brief 执行一次完整控制周期
     * @param now 当前时间点
     * @return 成功返回周期输出，失败返回 RobotFault
     */
    tl::expected<RobotCycleOutput, RobotFault> cycle(TimePoint now = Clock::now());
    /**
     * @brief 安全停止并失能，回到 INACTIVE
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> deactivate();
    /**
     * @brief 无条件停止并失能，允许从 ACTIVE 或 FAULT 回到 INACTIVE
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> force_deactivate();
    /**
     * @brief 兼容旧接口，内部执行 clear_fault()
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> reset_fault();
    /**
     * @brief 人工请求进入 FAULT 受限柔性恢复
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> enter_fault_drag_recovery();
    /**
     * @brief 操作员取消柔性恢复并返回 FAULT 刚性保持
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> return_to_fault_rigid_hold();
    /**
     * @brief 清除 FAULT 并以当前实测位置进入 ACTIVE + RIGID
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> clear_fault();
    /**
     * @brief 在 FAULT 状态持续刷新刚性保持命令
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> maintain_fault_hold();
    const RobotCycleOutput& get_fault_feedback() const noexcept { return fault_feedback_; }

    /**
     * @brief 获取当前 Robot 生命周期状态
     * @return 当前 RobotState
     */
    RobotState get_state() const noexcept;
    /**
     * @brief 获取当前控制器阻抗模式
     * @return 当前 JointImpedanceMode
     */
    JointImpedanceMode get_impedance_mode() const noexcept;
    /**
     * @brief 获取当前模型前馈模式
     * @return 当前 ModelFeedforwardMode
     */
    ModelFeedforwardMode get_model_feedforward_mode() const noexcept;
    /**
     * @brief 获取最近一次合法的关节状态
     * @return 最近一次合法的 JointState
     */
    const JointState& get_joint_state() const noexcept;
    /**
     * @brief 获取最近一次关节加速度估计
     * @return 最近一次关节加速度估计
     */
    const JointVector& get_joint_acc() const noexcept;
    /**
     * @brief 获取最近一次关节参考加速度
     * @return 最近一次关节参考加速度
     */
    const JointVector& get_joint_ref_acc() const noexcept;
    /**
     * @brief 获取最近一次模型前馈力矩
     * @return 最近一次模型前馈力矩
     */
    const JointVector& get_model_feedforward() const noexcept;
    const InteractionState& get_interaction_state() const noexcept;
    /**
     * @brief 获取最近一次合法的执行器状态
     * @return 最近一次合法的 ActuatorState
     */
    const ActuatorState& get_actuator_state() const noexcept;
    /**
     * @brief 当前后端能力的只读快照；连接前可能是型号默认值
     * @note 非实时诊断用途；不修改用户配置的 Safety 限制
     */
    HardwareCapabilities hardware_capabilities() const {
        return motor_bus_ ? motor_bus_->capabilities() : HardwareCapabilities{};
    }
    /** @brief 当前有效配置；连接成功后包含真实硬件能力与请求策略的交集 */
    const RobotCfg& get_config() const noexcept { return cfg_; }
    /**
     * @brief 获取最近一次锁存的故障信息
     * @return 最近一次故障信息，若无故障则为空
     */
    const tl::optional<RobotFault>& get_last_fault() const noexcept;
    /**
     * @brief 获取当前是否正在执行故障刚性保持
     * @return 故障刚性保持是否有效
     */
    bool is_fault_holding() const noexcept;
    /**
     * @brief 获取 FAULT 内部保持模式
     * @return 当前 FAULT 保持模式
     */
    FaultHoldMode get_fault_hold_mode() const noexcept;

private:
    /**
     * @brief 计算当前周期的关节加速度估计
     * @param state 当前关节状态
     * @param dt 当前周期时间步长
     * @return 关节加速度估计
     */
    JointVector estimate_joint_acc(const JointState& state, const ActuatorState& observed, double dt, bool& valid) const;
    /**
     * @brief 由当前 final reference 与上一周期 final reference 估计关节参考加速度
     * @param cmd 已包含外层导纳修正的当前关节参考命令
     * @param dt 当前周期时间步长
     * @return 按 Safety max_acc 逐轴限幅后的关节参考加速度
     */
    JointVector estimate_joint_ref_acc(const JointCtrlCmd& cmd, double dt) const;
    /**
     * @brief 计算当前周期的模型前馈项
     * @param state 当前关节状态
     * @param joint_acc 当前关节加速度估计
     * @param joint_ref_acc 当前关节参考加速度
     * @param dt 当前周期时间步长
     * @return 成功返回前馈向量，失败返回 RobotFault
     */
    tl::expected<JointVector, RobotFault> compute_model_feedforward(const JointState& state, const JointVector& joint_acc, const JointVector& joint_ref_acc, double dt) const;
    /**
     * @brief 使用实际 q/dq/qdd 计算导纳 observer 的完整内部动力学模型力矩
     */

    /**
     * @brief 构造仅包含通用错误码的故障对象
     * @param code 顶层错误码
     * @return 构造后的 RobotFault
     */
    RobotFault make_fault(RobotErr code) const noexcept;

    /**
     * @brief 构造包含 MotorBus 子错误的故障对象
     * @param code 顶层错误码
     * @param err MotorBus 子错误
     * @return 构造后的 RobotFault
     */
    RobotFault make_bus_fault(RobotErr code, MotorBusErr err) const noexcept;

    /**
     * @brief 构造包含映射器子错误的故障对象
     * @param err 映射器子错误
     * @return 构造后的 RobotFault
     */
    RobotFault make_mapper_fault(JointActuatorMapErr err) const noexcept;

    /**
     * @brief 构造包含控制器子错误的故障对象
     * @param err 控制器子错误
     * @return 构造后的 RobotFault
     */
    RobotFault make_ctrller_fault(JointCtrllerErr err) const noexcept;

    /**
     * @brief 构造包含安全检查子错误的故障对象
     * @param fault 安全检查子错误详情
     * @return 构造后的 RobotFault
     */
    RobotFault make_safety_fault(const SafetyFault& fault) const noexcept;

    /**
     * @brief 构造包含模型前馈子错误的故障对象
     * @param err 模型前馈子错误
     * @return 构造后的 RobotFault
     */
    RobotFault make_model_fault(ModelFeedforwardErr err) const noexcept;
    /**
     * @brief 构造包含导纳能力子错误的故障对象
     */
    RobotFault make_interaction_fault(InteractionControllerErr err) const noexcept;

    /**
     * @brief 进入 FAULT 状态并执行对应安全动作
     * @param fault 触发故障
     * @param action 对应的安全动作
     */
    void enter_fault(const RobotFault& fault, SafetyAction action) noexcept;

    /**
     * @brief 尝试停机，失败后降级为失能
     */
    void stop_or_disable_noexcept() noexcept;

    /**
     * @brief 使用最近一次合法状态构造并发送故障刚性保持命令
     * @return 命令发送成功返回 true，否则返回 false
     */
    bool start_fault_hold_noexcept() noexcept;
    /**
     * @brief 根据 FAULT 内部模式刷新保持命令
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> update_fault_reaction(TimePoint now);
    /**
     * @brief 构造故障保持 Joint 命令
     * @param state 当前实测 Joint 状态
     * @param mode FAULT 内部模式
     * @param dt 当前周期
     * @return 成功返回 Joint 命令，失败返回 RobotFault
     */
    tl::expected<JointCtrlCmd, RobotFault> build_fault_joint_cmd(const JointState& state, FaultHoldMode mode, double dt);
    /**
     * @brief 判断当前锁存故障是否允许柔性恢复
     * @return 允许柔性恢复返回 true
     */
    bool is_drag_recovery_fault_allowed() const noexcept;
    struct InteractionEvaluation {
        InteractionOutput output;
        MeasuredDynamicsSnapshot model_snapshot;
        JointState observer_state;
        bool new_measurement{false},observation_valid{false};
        double measurement_dt{0},feedback_skew_ms{std::numeric_limits<double>::quiet_NaN()};
        std::uint64_t observer_timestamp_ns{0};
        std::vector<std::uint8_t> safety_position_margin_active,safety_velocity_margin_active;
    };
    tl::expected<InteractionEvaluation,RobotFault> update_interaction(const JointState&,const ActuatorState&,const JointVector&,bool,JointCtrlCmd,double,bool,bool,bool position_recovery=false);
    RobotCycleOutput fault_feedback_;
    JointVector friction_velocity_resolution_;
    ObservationVelocity observation_velocity_;
    bool admittance_validation_active_{false};
    bool gravity_verification_active_{false};
    /**
     * @brief 清除外部命令并把参考重置为实测位置
     * @param state 当前实测 Joint 状态
     * @return 成功返回空 expected，失败返回 RobotFault
     */
    tl::expected<void, RobotFault> reset_reference_to_measured(const JointState& state);

    /**
     * @brief 直接失能硬件，忽略错误
     */
    void disable_noexcept() noexcept;

    /**
     * @brief 清空运行时缓存状态
     */
    void clear_runtime_state() noexcept;

    /**
     * @brief 判断当前控制模式是否属于跟踪模式
        * @return 当前是否处于跟踪模式
     */
    void apply_gain_overrides(JointCtrlCmd& cmd, TimePoint now);

    /**
     * @brief 计算两个时间点之间的秒数差
        * @param newer 较新的时间点
        * @param older 较旧的时间点
        * @return 时间差秒数
     */
    double seconds_between(TimePoint newer, TimePoint older) const noexcept;

private:
    RobotCfg cfg_;                                  ///< 完整 Robot 配置
    SafetyCfg requested_safety_;                     ///< 保留连接前请求，避免多次连接累计收窄
    JointCtrller ctrller_;                          ///< Joint 控制器
    JointActuatorMapper mapper_;                    ///< Joint/Actuator 映射
    Safety safety_;                                 ///< 安全检查器
    InteractionController interaction_controller_; ///< 可选导纳能力
    InteractionState interaction_state_; ///< 最近一次交互状态
    std::unique_ptr<MotorBus> motor_bus_;           ///< 执行器后端
    ModelFeedforwardFn model_feedforward_;          ///< 动力学前馈入口
    InteractionModelStateFn interaction_model_state_; ///< 每个实测样本独立更新的模型快照

    RobotState state_{ RobotState::UNCONFIGURED };  ///< Robot 生命周期状态
    bool connected_{ false };
    JointState joint_state_;                        ///< 最近一次合法 JointState
    JointVector joint_acc_;                         ///< 最近一次关节加速度估计
    struct AnalyticReference { JointVector q, v, a; };
    std::optional<AnalyticReference> analytic_reference_;
    JointVector joint_ref_acc_;                     ///< 最近一次关节参考加速度
    JointVector model_feedforward_cache_;           ///< 最近一次模型前馈力矩
    JointCtrlCmd last_joint_cmd_;                   ///< 最近一次合法关节控制命令
    ActuatorState actuator_state_;                  ///< 最近一次合法 ActuatorState
    ActuatorCtrlCmd fault_hold_cmd_;                 ///< 故障状态持续刷新的执行器保持命令
    tl::optional<RobotFault> last_fault_;           ///< 锁存的最近故障
    tl::optional<RobotFault> current_fault_;        ///< 当前 FAULT 锁存

    TimePoint last_cycle_time_{};                   ///< 上一成功周期时间
    TimePoint last_state_time_{};                   ///< 上一合法状态时间
    TimePoint last_cmd_time_{};                     ///< 上一外部命令时间
    TimePoint fault_recovery_started_at_{};         ///< 柔性恢复开始时间

    bool has_state_{ false };                       ///< 是否已有合法状态
    bool has_completed_cycle_{ false };             ///< 是否已经完成至少一个周期
    bool continuous_cmd_{ false };
    bool has_external_cmd_{ false };                ///< 跟踪模式是否收到过外部命令
    bool has_last_joint_cmd_{ false };              ///< 是否已有合法关节控制命令
    bool fault_hold_active_{ false };               ///< 是否已建立故障刚性保持命令
    std::optional<JointImpedanceGains> calibration_hold_gains_;
    std::optional<JointImpedanceGains> calibration_hold_source_;
    std::optional<JointImpedanceGains> calibration_tracking_gains_;
    std::optional<JointImpedanceGains> calibration_tracking_source_;
    JointImpedanceMode calibration_tracking_mode_{JointImpedanceMode::RIGID};
    TimePoint calibration_tracking_started_{};
    TimePoint calibration_hold_started_{};
    FeedbackAligner feedback_aligner_;
    std::uint64_t observer_sample_ns_{ 0 };
    JointVector last_nominal_velocity_;
    JointCtrlCmd accepted_nominal_cmd_;
    JointVector nominal_hold_target_;
    JointVector hold_integral_torque_;
    bool hold_integrator_frozen_{true};
    std::vector<std::string> hold_integrator_freeze_reasons_;
    JointVector calibration_disturbance_;
    TimePoint calibration_disturbance_at_{};
    std::optional<ModelFeedforwardMode> calibration_feedforward_mode_;
    std::optional<JointImpedanceGains> handover_source_gains_;
    JointCtrlCmd handover_source_cmd_;
    TimePoint handover_started_{};
    bool full_command_active_{false};
    GainSource gain_source_{GainSource::CONFIGURED};
    FaultHoldMode fault_hold_mode_{ FaultHoldMode::RIGID_HOLD };   ///< FAULT 内部保持模式
    DtOverrunWatchdog dt_overrun_watchdog_;        ///< 三次连续过长周期触发 FAULT
    std::size_t clear_fault_valid_cycles_{ 0 };      ///< 清故障前连续有效周期数
};

// ! ========================= 模 版 方 法 实 现 ========================= ! //

} // namespace serial_arm
