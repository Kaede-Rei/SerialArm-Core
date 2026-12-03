#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/parsers/urdf.hpp>

#if __has_include(<coal/collision.h>)
#include <coal/BVH/BVH_model.h>
#include <coal/collision.h>
#include <coal/mesh_loader/loader.h>
#include <coal/shape/geometric_shapes.h>
namespace collision = coal;
#else
#include <hpp/fcl/BVH/BVH_model.h>
#include <hpp/fcl/collision.h>
#include <hpp/fcl/mesh_loader/loader.h>
#include <hpp/fcl/shape/geometric_shapes.h>
namespace collision = hpp::fcl;
#endif

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

Eigen::Vector3d vec3(const YAML::Node& node) {
    return {node[0].as<double>(), node[1].as<double>(), node[2].as<double>()};
}

pinocchio::SE3 placement(const YAML::Node& node) {
    const auto angles = vec3(node["rpy"]);
    const auto rotation = Eigen::AngleAxisd(angles.z(), Eigen::Vector3d::UnitZ()) *
                          Eigen::AngleAxisd(angles.y(), Eigen::Vector3d::UnitY()) *
                          Eigen::AngleAxisd(angles.x(), Eigen::Vector3d::UnitX());
    return {rotation.toRotationMatrix(), vec3(node["xyz"])};
}

std::shared_ptr<collision::CollisionGeometry> shape(const YAML::Node& node,
                                                    collision::MeshLoader& loader) {
    const auto type = node["type"].as<std::string>();
    if (type == "box") {
        const auto size = vec3(node["size"]);
        if (size.allFinite() && size.minCoeff() > 0)
            return std::make_shared<collision::Box>(size.x(), size.y(), size.z());
    } else if (type == "sphere") {
        const double radius = node["radius"].as<double>();
        if (std::isfinite(radius) && radius > 0) return std::make_shared<collision::Sphere>(radius);
    } else if (type == "cylinder") {
        const double radius = node["radius"].as<double>();
        const double length = node["length"].as<double>();
        if (std::isfinite(radius) && std::isfinite(length) && radius > 0 && length > 0)
            return std::make_shared<collision::Cylinder>(radius, length);
    } else if (type == "mesh") {
        const auto scale = vec3(node["scale"]);
        if (scale.allFinite() && (scale.array() != 0).all())
            return loader.load(node["path"].as<std::string>(), scale);
    }
    throw std::runtime_error("Invalid collision geometry: " + type);
}

struct Feedback {
    bool known = true;
    double first = std::numeric_limits<double>::infinity();
    double last = -std::numeric_limits<double>::infinity();

    void include(const Feedback& other) {
        known = known && other.known;
        first = std::min(first, other.first);
        last = std::max(last, other.last);
    }
};

struct Body {
    std::string name;
    pinocchio::FrameIndex frame;
    pinocchio::SE3 local;
    std::unique_ptr<collision::CollisionObject> object;
};

using LinkPair = std::pair<std::string, std::string>;

struct Instance {
    explicit Instance(const YAML::Node& config, collision::MeshLoader& loader)
        : id(config["id"].as<std::string>()) {
        pinocchio::urdf::buildModel(config["urdf"].as<std::string>(), model);
        data = std::make_unique<pinocchio::Data>(model);
        for (const auto& pair : config["excluded_pairs"]) {
            const auto first = qualify(pair[0].as<std::string>());
            const auto second = qualify(pair[1].as<std::string>());
            exclusions.emplace(std::min(first, second), std::max(first, second));
        }
        for (const auto& link : config["links"]) {
            const auto name = link["name"].as<std::string>();
            if (!model.existFrame(name, pinocchio::BODY)) {
                missing.insert(qualify(name));
                continue;
            }
            const auto frame = model.getFrameId(name, pinocchio::BODY);
            frames.emplace(frame, qualify(name));
            if (!link["shapes"].size() && link["physical"].as<bool>()) missing.insert(qualify(name));
            for (const auto& entry : link["shapes"]) {
                try {
                    if (!entry["geometry"]) throw std::runtime_error("Missing collision geometry");
                    auto geometry = shape(entry["geometry"], loader);
                    if (!geometry) throw std::runtime_error("Collision geometry did not load");
                    bodies.push_back({qualify(name), frame, placement(entry["origin"]),
                                      std::make_unique<collision::CollisionObject>(geometry)});
                } catch (const std::exception&) {
                    missing.insert(qualify(name));
                }
            }
        }
    }

    std::string qualify(const std::string& link) const { return id + ":" + link; }

    std::string id;
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data;
    std::map<pinocchio::FrameIndex, std::string> frames;
    std::vector<Body> bodies;
    std::set<std::string> missing;
    std::set<LinkPair> exclusions;
};

struct PlacedBody {
    const Instance* instance;
    const Body* body;
    Feedback feedback;
    bool mounted;
};

void write_vector(YAML::Emitter& out, const Eigen::Vector3d& value) {
    out << YAML::BeginSeq << value.x() << value.y() << value.z() << YAML::EndSeq;
}

void write_pairs(YAML::Emitter& out, const std::set<LinkPair>& pairs) {
    out << YAML::BeginSeq;
    for (const auto& [first, second] : pairs)
        out << YAML::BeginSeq << first << second << YAML::EndSeq;
    out << YAML::EndSeq;
}

class Scene {
public:
    explicit Scene(const YAML::Node& config) {
        for (const auto& entry : config["models"])
            models.push_back(std::make_unique<Instance>(entry, loader));
    }

    void sample(const YAML::Node& sample, YAML::Emitter& out) {
        std::vector<PlacedBody> placed;
        std::set<std::string> missing;
        out << YAML::BeginMap << YAML::Key << "ok" << YAML::Value << true
            << YAML::Key << "frames" << YAML::Value << YAML::BeginSeq;
        for (auto& instance : models) {
            const auto input = sample["models"][instance->id];
            if (!input) throw std::runtime_error("Missing model state: " + instance->id);
            const bool mounted = input["mounted"].as<bool>();
            const auto mount = placement(input["mount"]);
            const auto joints = input["positions"];
            const auto& model = instance->model;
            Eigen::VectorXd q = pinocchio::neutral(model);
            std::vector<Feedback> feedback(model.njoints);
            for (pinocchio::JointIndex joint = 1; joint < static_cast<pinocchio::JointIndex>(model.njoints); ++joint) {
                feedback[joint] = feedback[model.parents[joint]];
                const auto axis = joints[model.names[joint]];
                if (!axis || model.nvs[joint] != 1 || (model.nqs[joint] != 1 && model.nqs[joint] != 2)) {
                    feedback[joint].known = false;
                    continue;
                }
                const double pos = axis["value"].as<double>();
                feedback[joint].known = feedback[joint].known && axis["known"].as<bool>();
                if (axis["stamp"]) {
                    const double stamp = axis["stamp"].as<double>();
                    feedback[joint].include({true, stamp, stamp});
                }
                if (model.nqs[joint] == 1) {
                    q[model.idx_qs[joint]] = pos;
                } else {
                    q.segment<2>(model.idx_qs[joint]) << std::cos(pos), std::sin(pos);
                }
            }

            pinocchio::framesForwardKinematics(model, *instance->data, q);
            for (const auto& [frame, name] : instance->frames) {
                const auto world = mount * instance->data->oMf[frame];
                const Eigen::Quaterniond rotation(world.rotation());
                out << YAML::BeginMap << YAML::Key << "name" << YAML::Value << name
                    << YAML::Key << "position" << YAML::Value;
                write_vector(out, world.translation());
                out << YAML::Key << "quaternion" << YAML::Value << YAML::BeginSeq
                    << rotation.x() << rotation.y() << rotation.z() << rotation.w()
                    << YAML::EndSeq << YAML::EndMap;
            }
            missing.insert(instance->missing.begin(), instance->missing.end());
            for (auto& body : instance->bodies) {
                const auto world = mount * instance->data->oMf[body.frame] * body.local;
                body.object->setTransform(world.rotation(), world.translation());
                body.object->computeAABB();
                placed.push_back({instance.get(), &body, feedback[model.frames[body.frame].parentJoint], mounted});
            }
        }
        out << YAML::EndSeq;
        std::set<LinkPair> contacts, unavailable, checked;
        // Terminal publishes around every 100 ms. A pair can be checked
        // when its latest poses have comparable hardware feedback times.
        constexpr double max_feedback_skew_ms = 150.0;
        for (std::size_t i = 0; i < placed.size(); ++i) {
            for (std::size_t j = i + 1; j < placed.size(); ++j) {
                const auto& first = placed[i];
                const auto& second = placed[j];
                LinkPair pair = std::minmax(first.body->name, second.body->name);
                const bool same = first.instance == second.instance;
                if (same && (first.instance->exclusions.count(pair) ||
                    first.instance->model.frames[first.body->frame].parentJoint ==
                    first.instance->model.frames[second.body->frame].parentJoint)) continue;
                auto feedback = first.feedback;
                feedback.include(second.feedback);
                if (!feedback.known || feedback.last - feedback.first > max_feedback_skew_ms ||
                    (!same && (!first.mounted || !second.mounted))) {
                    unavailable.emplace(pair);
                    continue;
                }
                checked.emplace(pair);
                if (!first.body->object->getAABB().overlap(second.body->object->getAABB())) continue;
                collision::CollisionResult result;
                collision::collide(first.body->object.get(), second.body->object.get(),
                                   collision::CollisionRequest{}, result);
                if (result.isCollision()) contacts.emplace(pair);
            }
        }
        out << YAML::Key << "checked" << YAML::Value << checked.size()
            << YAML::Key << "contacts" << YAML::Value;
        write_pairs(out, contacts);
        out << YAML::Key << "unavailable" << YAML::Value;
        write_pairs(out, unavailable);
        out << YAML::Key << "missing" << YAML::Value << missing << YAML::EndMap;
    }

private:
    collision::CachedMeshLoader loader;
    std::vector<std::unique_ptr<Instance>> models;
};

}  // namespace

int main() {
    std::unique_ptr<Scene> scene;
    for (std::string line; std::getline(std::cin, line);) {
        YAML::Emitter out;
        out.SetMapFormat(YAML::Flow);
        out.SetSeqFormat(YAML::Flow);
        out.SetStringFormat(YAML::DoubleQuoted);
        try {
            const auto request = YAML::Load(line);
            if (request["configure"]) {
                scene = std::make_unique<Scene>(request["configure"]);
                out << YAML::BeginMap << YAML::Key << "ok" << YAML::Value << true << YAML::EndMap;
            } else if (scene) {
                scene->sample(request, out);
            } else {
                throw std::runtime_error("Scene is not configured");
            }
            std::cout << out.c_str() << '\n' << std::flush;
        } catch (const std::exception& error) {
            YAML::Emitter failure;
            failure << YAML::Flow << YAML::DoubleQuoted << YAML::BeginMap << YAML::Key << "ok"
                    << YAML::Value << false << YAML::Key << "error" << YAML::Value << error.what()
                    << YAML::EndMap;
            std::cout << failure.c_str() << '\n' << std::flush;
        }
    }
}
