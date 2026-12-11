#pragma once

#include <memory>
#include <optional>

#include <tl/expected.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "serial_arm/config/config.hpp"
#include "serial_arm/core/types.hpp"

namespace serial_arm {

// ! ========================= 接 口 变 量 / 结 构 体 / 枚 举 声 明 ========================= ! //

/**
 * @brief 动力学模块错误类型
 */
enum class DynamicsErr {
    NOT_CONFIGURED,                 ///< 动力学模型尚未完成配置
    ALREADY_CONFIGURED,             ///< 动力学模型已经配置，不能重复配置
    NOT_UPDATED,                    ///< 动力学缓存尚未完成首次更新
    INVALID_CFG,                    ///< 动力学配置内容无效
    URDF_LOAD_FAILED,               ///< URDF 文件读取或模型构建失败
    JOINT_NOT_FOUND,                ///< 配置指定的关节在模型中不存在
    JOINT_NOT_1DOF,                 ///< 配置指定的关节不是受支持的单自由度关节
    MODEL_SIZE_MISMATCH,            ///< 模型维度、关节数量或索引映射不一致
    FRAME_NOT_FOUND,                ///< 请求的坐标系在模型中不存在
    INVALID_INPUT_SIZE,             ///< 输入关节向量长度与配置的关节数量不一致
    NON_FINITE_INPUT,               ///< 输入包含 NaN 或无穷值
    GRAVITY_SCALE_OUT_OF_RANGE,     ///< 重力补偿缩放系数超出 [0, 2]
    COMPUTE_FAILED,                 ///< 底层运动学或动力学计算失败
};

/**
 * @brief 约简模型中一个受控刚体的有效惯性
 */
struct DynamicsInertiaInfo {
    std::string joint_name;                              ///< 惯性所属受控关节名称
    double mass{ 0.0 };                                  ///< 约简后有效质量 kg
    Eigen::Vector3d center_of_mass{ Eigen::Vector3d::Zero() }; ///< 相对关节坐标系的质心 m
    Eigen::Matrix3d inertia{ Eigen::Matrix3d::Zero() };  ///< 质心处惯量矩阵 kg m^2
};

/**
 * @brief 原始 URDF Link 的重力校正参数
 */
struct GravityLinkParameterInfo {
    std::string joint_name;                                  ///< 原始 URDF 中直接关联的受控 Joint
    std::string link_name;                                  ///< 原始 URDF Link 名称
    double mass{ 0.0 };                                      ///< 原始质量 kg
    Eigen::Vector3d center_of_mass{ Eigen::Vector3d::Zero() }; ///< 原始质心，位于 Link 坐标系 m
    Eigen::Matrix3d inertia{ Eigen::Matrix3d::Zero() };      ///< 原始质心处惯量，位于 Link 坐标系 kg m^2
    bool inertia_valid{ false };                             ///< 原始惯性是否满足基本物理检查
};

/**
 * @brief 一个 Link 的候选质量一阶矩
 */
struct GravityFirstMoment {
    std::string link_name;                                  ///< 原始 URDF Link 名称
    Eigen::Vector3d value{ Eigen::Vector3d::Zero() };        ///< h=m*c，位于 Link 坐标系 kg m
    double candidate_mass{ 0.0 };  ///< 0 保留原始质量，正值用于离线候选的重力项
};

/**
 * @brief 固定质量条件下的重力一阶矩线性回归
 */
struct GravityRegressionResult {
    JointVector original_gravity;                           ///< 原始 URDF 重力广义力 Nm
    Eigen::MatrixXd first_moment_regressor;                 ///< N×(3L) 一阶矩回归矩阵
    Eigen::MatrixXd mass_regressor;                         ///< N×L Link 原点的质量回归矩阵
    std::vector<GravityLinkParameterInfo> links;            ///< 列分组对应的原始 Link
    double reconstruction_rms{ 0.0 };                       ///< 由原始 Link 参数重建原重力的 RMS Nm
};

/**
 * @brief 动力学模型基本信息
 */
struct DynamicsInfo {
    std::size_t joints_count{ 0 };              ///< 受控关节数量
    int nq{ 0 };                                ///< Pinocchio 模型位置空间维数
    int nv{ 0 };                                ///< Pinocchio 模型速度空间维数
    double total_mass{ 0.0 };                   ///< 原始 URDF 模型总质量
    double reduced_total_mass{ 0.0 };           ///< 约简模型总质量
    std::optional<double> fixed_base_tool_reach_m; ///< Sum of fixed translation lengths, before prismatic travel and TCP offset
    double effective_moving_mass{ 0.0 };        ///< 受控关节有效惯性质量之和
    std::string base_frame;                     ///< 配置 base_frame
    std::string tool_frame;                     ///< 配置 tool_frame
    std::vector<std::string> joint_names;       ///< 受控关节名称
    std::vector<std::string> joint_types;       ///< URDF revolute、continuous 或 prismatic，与 joint_names 同序
    std::vector<std::string> frame_names;       ///< 约简模型全部 Frame 名称
    std::vector<int> q_indices;                 ///< 受控关节位置索引
    std::vector<int> v_indices;                 ///< 受控关节速度索引
    std::vector<DynamicsInertiaInfo> effective_inertias; ///< 约简后每个受控关节有效惯性
};

/**
 * @brief 最近一次 update() 得到的完整运动学与动力学缓存
 */
struct DynamicsState {
    JointVector pos;                    ///< 当前关节位置
    JointVector vel;                    ///< 当前关节速度
    JointVector acc;                    ///< 当前关节加速度估计
    JointVector tor;                    ///< 当前关节反馈力矩
    JointVector ref_acc;                ///< 当前关节参考加速度

    JointVector gravity;                ///< 原始 URDF 未缩放重力广义力
    JointVector candidate_gravity;      ///< 当前候选一阶矩对应的重力广义力，未启用候选时与 gravity 相同
    JointVector effective_gravity;      ///< 控制与 Observer 当前实际使用的重力广义力
    JointVector gravity_compensation;   ///< 兼容字段，始终与 effective_gravity 一致
    bool gravity_override_active{ false }; ///< 是否启用候选重力覆盖
    JointVector nonlinear;              ///< 非线性广义力
    JointVector coriolis;               ///< 科氏力和离心力广义力
    JointVector inverse_dynamics;       ///< 使用 ref_acc 计算且应用 gravity_scale 校准后的逆动力学结果
    JointVector forward_dynamics;       ///< 使用反馈力矩计算的正向动力学结果

    Eigen::MatrixXd mass_matrix;        ///< 关节空间质量矩阵
    Eigen::Vector3d center_of_mass{ Eigen::Vector3d::Zero() }; ///< 整体质心相对于 base_frame 的位置
    Eigen::Isometry3d tool_pose{ Eigen::Isometry3d::Identity() };  ///< tool_frame 相对于 base_frame 的位姿
    Eigen::MatrixXd tool_jacobian;      ///< tool_frame 的 LOCAL_WORLD_ALIGNED Jacobian
};

// ! ========================= 接 口 类 / 函 数 声 明 ========================= ! //

/**
 * @brief 机械臂运动学与刚体动力学计算接口
 */
class Dynamics {
public:
    /**
     * @brief 构造一个尚未配置的动力学对象
     */
    Dynamics();
    /**
     * @brief 析构动力学对象并释放内部模型资源
     */
    ~Dynamics();

    Dynamics(const Dynamics&) = delete;
    Dynamics& operator=(const Dynamics&) = delete;
    /**
     * @brief 移动构造动力学对象
     * @param other 被移动的动力学对象
     */
    Dynamics(Dynamics&& other) noexcept;
    /**
     * @brief 移动赋值动力学对象
     * @param other 被移动的动力学对象
     * @return 当前对象引用
     */
    Dynamics& operator=(Dynamics&& other) noexcept;

    /**
     * @brief 根据配置加载并初始化动力学模型
     * @param cfg 动力学配置
     * @return 成功时返回空值；失败时返回 DynamicsErr
     */
    tl::expected<void, DynamicsErr> configure(const DynamicsCfg& cfg);
    /**
     * @brief 集中更新当前周期的全部运动学与动力学缓存
     * @param state 当前关节位置、速度和反馈力矩
     * @param acc 当前关节加速度估计
     * @param ref_acc 当前关节参考加速度
     * @return 成功时返回空值；失败时返回 DynamicsErr
     */
    tl::expected<void, DynamicsErr> update(const JointState& state, const JointVector& acc, const JointVector& ref_acc);
    /**
     * @brief 更新当前状态对应的运动学与动力学缓存
     * @param state 当前关节位置、速度和反馈力矩
     * @param acc 当前关节加速度估计
     * @return 成功时返回空值；失败时返回 DynamicsErr
     */
    tl::expected<void, DynamicsErr> update_state(const JointState& state, const JointVector& acc);
    /**
     * @brief 使用当前状态缓存更新参考逆动力学
     * @param ref_acc 当前关节参考加速度
     * @return 成功时返回空值；失败时返回 DynamicsErr
     */
    tl::expected<void, DynamicsErr> update_reference(const JointVector& ref_acc);
    /**
     * @brief 更新重力补偿缩放系数
     * @param gravity_scale 重力补偿缩放系数
     * @return 成功时返回空值；失败时返回 DynamicsErr
     */
    tl::expected<void, DynamicsErr> set_gravity_scale(const JointVector& gravity_scale);
    /**
     * @brief 清理当前动力学模型并恢复未配置状态
     */
    void cleanup();

    /**
     * @brief 查询动力学模型是否已经完成配置
     * @return 已成功配置时返回 true，否则返回 false
     */
    bool is_configured() const noexcept;
    /**
     * @brief 查询动力学缓存是否已经完成至少一次成功更新
     * @return update() 成功执行过至少一次时返回 true，否则返回 false
     */
    bool is_updated() const noexcept;

    /**
     * @brief 获取当前动力学模型的基本信息
     * @return DynamicsInfo 的只读引用
     */
    const DynamicsInfo& get_info() const noexcept;
    /**
     * @brief 获取最近一次 update() 的完整缓存
     * @return DynamicsState 的只读引用
     */
    const DynamicsState& get_state() const noexcept;
    /**
     * @brief 获取当前重力补偿缩放系数
     * @return 重力补偿缩放系数的只读引用
     */
    const JointVector& get_gravity_scale() const noexcept;
    /**
     * @brief 获取指定坐标系相对于 base_frame 的缓存位姿
     * @param frame_name 目标坐标系名称
     * @return 成功时返回目标坐标系位姿副本；失败时返回 DynamicsErr
     */
    tl::expected<Eigen::Isometry3d, DynamicsErr> get_frame_pose(const std::string& frame_name) const;
    /**
     * @brief 获取指定坐标系的缓存几何 Jacobian
     * @param frame_name 目标坐标系名称
     * @return 成功时返回 6×N Jacobian 副本；失败时返回 DynamicsErr
     */
    tl::expected<Eigen::MatrixXd, DynamicsErr> get_frame_jacobian(const std::string& frame_name) const;
    /**
     * @brief 获取最近一次 update() 的未缩放重力广义力
     * @return 重力广义力缓存的只读引用
     */
    const JointVector& get_gravity() const noexcept;
    /**
     * @brief 获取最近一次 update() 的缩放后重力补偿
     * @return 重力补偿缓存的只读引用
     */
    const JointVector& get_gravity_compensation() const noexcept;

    /**
     * @brief 计算固定质量条件下原始 Link 一阶矩对重力广义力的线性回归
     * @param positions 受控关节位置
     * @return 原始重力、回归矩阵与原始 Link 参数
     */
    tl::expected<GravityRegressionResult, DynamicsErr> get_gravity_regression(const JointVector& positions) const;
    /**
     * @brief 用候选一阶矩计算重力广义力，不修改当前运行模型
     * @param positions 受控关节位置
     * @param first_moments 候选一阶矩，未出现的 Link 保留原值
     * @return 候选重力广义力
     */
    tl::expected<JointVector, DynamicsErr> compute_gravity_with_first_moments(
        const JointVector& positions,
        const std::vector<GravityFirstMoment>& first_moments) const;
    /**
     * @brief 启用运行时重力覆盖，质量矩阵与科氏项仍使用原模型
     * @param first_moments 候选一阶矩
     * @return 成功返回空 expected
     */
    tl::expected<void, DynamicsErr> set_gravity_first_moment_override(
        const std::vector<GravityFirstMoment>& first_moments);
    /**
     * @brief 清除运行时重力覆盖并恢复 gravity_scale 路径
     */
    void clear_gravity_first_moment_override();
    /**
     * @brief 查询候选重力覆盖是否启用
     */
    bool has_gravity_first_moment_override() const noexcept;
    /**
     * @brief 获取当前候选一阶矩
     */
    const std::vector<GravityFirstMoment>& get_gravity_first_moment_override() const noexcept;
    /**
     * @brief 获取当前控制链实际使用的重力项
     */
    const JointVector& get_effective_gravity() const noexcept;
    /**
     * @brief 获取当前候选重力诊断值
     */
    const JointVector& get_candidate_gravity() const noexcept;
    /**
     * @brief 获取最近一次 update() 的完整非线性广义力
     * @return 非线性广义力缓存的只读引用
     */
    const JointVector& get_nonlinear() const noexcept;
    /**
     * @brief 获取最近一次 update() 的科氏力和离心力广义力
     * @return 科氏力和离心力缓存的只读引用
     */
    const JointVector& get_coriolis() const noexcept;
    /**
     * @brief 获取最近一次 update() 的关节空间质量矩阵
     * @return 质量矩阵缓存的只读引用
     */
    const Eigen::MatrixXd& get_mass_matrix() const noexcept;
    /**
     * @brief 获取最近一次 update() 的逆动力学结果
     * @return 逆动力学缓存的只读引用
     */
    const JointVector& get_inverse_dynamics() const noexcept;
    /**
     * @brief 获取最近一次 update() 的正向动力学结果
     * @return 正向动力学缓存的只读引用
     */
    const JointVector& get_forward_dynamics() const noexcept;
    /**
     * @brief 获取最近一次 update() 的末端位姿
     * @return tool_frame 位姿缓存的只读引用
     */
    const Eigen::Isometry3d& get_tool_pose() const noexcept;
    /**
     * @brief 获取最近一次 update() 的末端 Jacobian
     * @return tool_frame Jacobian 缓存的只读引用
     */
    const Eigen::MatrixXd& get_tool_jacobian() const noexcept;

private:
    struct Impl;                    ///< 动力学模块内部实现
    std::unique_ptr<Impl> impl_;    ///< 动力学内部实现对象
};

} // namespace serial_arm
