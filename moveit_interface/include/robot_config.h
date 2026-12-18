#pragma once

// Accessors for the robot-specific values in the `robot:` section of the YAML config.
// There are no built-in defaults on purpose: a missing value stops with a clear message
// instead of silently using the UR5e names on another robot.

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <string>

namespace robot_config
{

inline std::string requireString(const YAML::Node& config, const std::string& key)
{
    const YAML::Node robot = config["robot"];
    if (!robot || !robot.IsMap() || !robot[key] || !robot[key].IsScalar())
        throw std::runtime_error("Config is missing robot." + key + " (set it in the robot config file, e.g. robot/ur5e.yaml)");
    return robot[key].as<std::string>();
}

// robot.arm_group — MoveIt planning group of the arm
inline std::string armGroup(const YAML::Node& config) { return requireString(config, "arm_group"); }

// robot.base_frame — frame that TF lookups and Cartesian goals are expressed in
inline std::string baseFrame(const YAML::Node& config) { return requireString(config, "base_frame"); }

// robot.wrist_joint — last wrist joint, turned by `rotate` stages (wrist_3_joint on UR, fr3_joint7 on FR3)
inline std::string wristJoint(const YAML::Node& config) { return requireString(config, "wrist_joint"); }

// robot.end_effectors.<name>.frame_id — tool frame (IK frame) of an end-effector
inline std::string endEffectorFrame(const YAML::Node& config, const std::string& name)
{
    const YAML::Node robot = config["robot"];
    if (!robot || !robot["end_effectors"] || !robot["end_effectors"][name] ||
        !robot["end_effectors"][name]["frame_id"])
        throw std::runtime_error("Config is missing robot.end_effectors." + name + ".frame_id (set it in the robot config file)");
    return robot["end_effectors"][name]["frame_id"].as<std::string>();
}

// Checks everything above once at startup, including that every task refers to a known
// end-effector, so a config mistake shows up before the robot moves.
inline void validate(const YAML::Node& config)
{
    armGroup(config);
    baseFrame(config);
    const YAML::Node tasks = config["tasks"];
    if (!tasks || !tasks.IsMap())
        return;
    for (const auto& task : tasks)
    {
        const std::string task_name = task.first.as<std::string>();
        if (!task.second["end_effector"])
            throw std::runtime_error("Task '" + task_name + "' has no end_effector");
        endEffectorFrame(config, task.second["end_effector"].as<std::string>());

        if (task.second["stages"])
            for (const auto& stage : task.second["stages"])
                if (stage["type"] && stage["type"].as<std::string>() == "move_to" && !stage["target_type"])
                    throw std::runtime_error("Task '" + task_name + "': a move_to stage has no target_type");

        // A rotate stage without its own joint: needs robot.wrist_joint.
        if (task.second["stages"])
            for (const auto& stage : task.second["stages"])
                if (stage["type"] && stage["type"].as<std::string>() == "rotate" && !stage["joint"])
                    wristJoint(config);
    }
}

}  // namespace robot_config
