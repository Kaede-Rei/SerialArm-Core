#include <serial_arm/rl/kinematics.hpp>
#include <serial_arm/config/robot_profile.hpp>
#include <serial_arm/dynamics/dynamics.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
using json = nlohmann::json;
using namespace serial_arm;

struct Options {
    std::string config, profile;
    RobotProfileLoadOptions lookup;
    JointVector positions;
};

JointVector parse_positions(const std::string& csv) {
    JointVector result;
    std::istringstream stream(csv);
    std::string token;
    if (csv.empty() || csv.back() == ',') throw std::invalid_argument("Expected comma-separated positions");
    while (std::getline(stream, token, ',')) {
        std::size_t used = 0;
        const double value = std::stod(token, &used);
        if (used != token.size() || !std::isfinite(value)) throw std::invalid_argument("Invalid joint position");
        result.push_back(value);
    }
    return result;
}

Options parse(int argc, char** argv) {
    Options options;
    for (int i = 1; i < argc; i += 2) {
        const std::string flag = argv[i];
        if (i+1 == argc || !*argv[i+1]) throw std::invalid_argument("Missing value for " + flag);
        const std::string value = argv[i+1];
        if (flag == "--config" && options.config.empty()) options.config = value;
        else if (flag == "--profile" && options.profile.empty()) options.profile = value;
        else if (flag == "--profile-file" && options.lookup.profile_file.empty()) options.lookup.profile_file = value;
        else if (flag == "--resource-path") options.lookup.resource_paths.push_back(value);
        else if (flag == "--chain" && options.lookup.chain.empty()) options.lookup.chain = value;
        else if (flag == "--positions" && options.positions.empty()) options.positions = parse_positions(value);
        else throw std::invalid_argument("Unexpected or duplicate argument " + flag);
    }
    if (options.config.empty() == options.profile.empty())
        throw std::invalid_argument("Specify exactly one of --config and --profile");
    if (!options.profile.empty()) {
        const auto profile = load_robot_profile_core(options.profile, options.lookup);
        if (!profile) throw std::invalid_argument(profile.error().message);
        options.config = profile->core_config_path;
    } else if (!options.lookup.profile_file.empty() || !options.lookup.chain.empty() ||
               !options.lookup.resource_paths.empty()) {
        throw std::invalid_argument("Profile options require --profile");
    }
    return options;
}

json compare(const DynamicsCfg& config, JointVector q) {
    if (q.empty()) q.assign(config.joint_names.size(), 0);
    robotics_library::Kinematics rl_model(config);
    const auto rl = rl_model.forward(q);
    Dynamics core;
    const auto configured = core.configure(config);
    if (!configured) throw std::runtime_error("Core configuration failed (" + std::to_string(int(configured.error())) + ")");
    const JointVector zeros(q.size(), 0);
    if (!core.update_state(JointState{q, zeros, zeros}, zeros))
        throw std::runtime_error("Core kinematics update failed");

    // Both poses use the configured base. Core's TCP Jacobian axes are world
    // aligned, so rotate its linear and angular blocks into that same base
    const auto world = core.get_frame_pose("universe");
    if (!world) throw std::runtime_error("Core world frame unavailable");
    Eigen::MatrixXd jacobian = core.get_tool_jacobian();
    for (int row : {0, 3})
        jacobian.middleRows<3>(row) = (world->linear() * jacobian.middleRows<3>(row)).eval();
    const auto& pose = core.get_tool_pose();
    if (jacobian.cols() != rl.jacobian.cols() || !jacobian.allFinite() || !pose.matrix().allFinite())
        throw std::runtime_error("Invalid Core kinematics result");
    const double position = (pose.translation() - rl.pose.translation()).norm();
    const Eigen::Quaterniond rotation(rl.pose.linear());
    const double angle = rotation.angularDistance(Eigen::Quaterniond(pose.linear()));
    const double jac = (jacobian - rl.jacobian).cwiseAbs().maxCoeff();
    if (!std::isfinite(position) || !std::isfinite(angle) || !std::isfinite(jac))
        throw std::runtime_error("Non-finite kinematics difference");

    json rows = json::array();
    for (int i = 0; i < 6; ++i) {
        json row = json::array();
        for (Eigen::Index j = 0; j < rl.jacobian.cols(); ++j) row.push_back(rl.jacobian(i, j));
        rows.push_back(std::move(row));
    }
    constexpr double tolerance = 1e-7;
    const auto t = rl.pose.translation();
    return {{"ok", true}, {"rl_version", SERIAL_ARM_RL_VERSION}, {"joint_names", config.joint_names},
            {"base_frame", config.base_frame}, {"tool_frame", config.tool_frame}, {"positions", q},
            {"tool_position_m", {t.x(), t.y(), t.z()}},
            {"tool_quaternion_xyzw", {rotation.x(), rotation.y(), rotation.z(), rotation.w()}},
            {"jacobian", std::move(rows)}, {"position_error_m", position},
            {"rotation_error_rad", angle}, {"jacobian_error", jac}, {"tolerance", tolerance},
            {"within_tolerance", position <= tolerance && angle <= tolerance && jac <= tolerance}};
}
} // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << "Offline RL and Core FK/Jacobian comparison, no hardware access\n"
                     "  serial_arm_rl_probe (--config CORE.yaml | --profile NAME [--profile-file FILE]\n"
                     "                       [--resource-path DIR] [--chain ID]) [--positions q1,q2,...]\n"
                     "Positions use Profile order and SI units, defaulting to zero\n";
        return 0;
    }
    try {
        auto options = parse(argc, argv);
        const auto config = serial_arm::load_dynamics_cfg(options.config);
        if (!config) throw std::invalid_argument(config.error().message);
        const auto result = compare(*config, std::move(options.positions));
        std::cout << result.dump() << '\n';
        return result.at("within_tolerance").get<bool>() ? 0 : 2;
    } catch (const std::exception& e) {
        std::cout << json{{"ok", false}, {"error", e.what()}}.dump(-1, ' ', false, json::error_handler_t::replace) << '\n';
        return 1;
    }
}
