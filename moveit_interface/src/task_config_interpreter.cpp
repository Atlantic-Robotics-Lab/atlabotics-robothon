#include "task_config_interpreter.h"
#include "robot_config.h"

#include <array>
#include <cctype>
#include <cmath>
#include <stdexcept>

TaskConfigInterpreter::TaskConfigInterpreter(rclcpp::Node* node, const YAML::Node& config)
    : m_node(node), m_config(config)
{
}

// ─── Template variable resolution (Phase 4.1) ─────────────────────────────────
// Replaces all {{key}} placeholders in s with the value from params[key].
std::string TaskConfigInterpreter::resolveTemplateVar(
    const std::string& s,
    const std::map<std::string, std::string>& params)
{
    if (params.empty() || s.find("{{") == std::string::npos)
        return s;

    std::string result = s;
    for (const auto& [key, val] : params) {
        const std::string placeholder = "{{" + key + "}}";
        size_t pos = 0;
        while ((pos = result.find(placeholder, pos)) != std::string::npos)
            result.replace(pos, placeholder.size(), val);
    }
    return result;
}

// ─── Helpers for numeric / vector fields that may hold {{placeholders}} ───────
namespace
{
// A number written directly (0.1) or as a template ("{{dist}}", "-{{standoff}}").
double numberFrom(const YAML::Node& node, const std::map<std::string, std::string>& params, const std::string& what)
{
    if (!node || !node.IsScalar())
        throw std::runtime_error("'" + what + "' must be a number or a {{placeholder}}");
    const std::string text = TaskConfigInterpreter::resolveTemplateVar(node.as<std::string>(), params);
    if (text.find("{{") != std::string::npos)
        throw std::runtime_error("'" + what + "' has a placeholder that was not given as a step param: " + text);
    try {
        size_t used = 0;
        const double value = std::stod(text, &used);
        if (used != text.size())
            throw std::invalid_argument(text);
        return value;
    } catch (const std::exception&) {
        throw std::runtime_error("'" + what + "' is not a number: '" + text + "'");
    }
}

// A direction as [x, y, z] (numbers or templates) or as an axis name: "+x", "-y", "z", "{{axis}}".
std::array<double, 3> directionFrom(const YAML::Node& node, const std::map<std::string, std::string>& params,
                                    const std::string& what)
{
    std::array<double, 3> v{0.0, 0.0, 0.0};
    if (node && node.IsSequence() && node.size() == 3) {
        for (size_t i = 0; i < 3; ++i)
            v[i] = numberFrom(node[i], params, what);
        return v;
    }
    if (!node || !node.IsScalar())
        throw std::runtime_error("'" + what + "' must be [x, y, z] or an axis like +x / -y / z");
    std::string text = TaskConfigInterpreter::resolveTemplateVar(node.as<std::string>(), params);
    double sign = 1.0;
    if (!text.empty() && (text[0] == '+' || text[0] == '-')) {
        sign = text[0] == '-' ? -1.0 : 1.0;
        text.erase(0, 1);
    }
    if (text.size() != 1)
        throw std::runtime_error("'" + what + "' is not an axis (+x, -y, z ...): '" + text + "'");
    switch (std::tolower(static_cast<unsigned char>(text[0]))) {
        case 'x': v[0] = sign; break;
        case 'y': v[1] = sign; break;
        case 'z': v[2] = sign; break;
        default: throw std::runtime_error("'" + what + "' is not an axis (+x, -y, z ...): '" + text + "'");
    }
    return v;
}

// Rotates v by the orientation q (v given in the frame of q -> v given in the parent frame).
std::array<double, 3> rotateBy(const geometry_msgs::msg::Quaternion& q, const std::array<double, 3>& v,
                               const std::string& frame_name)
{
    const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (norm < 1e-6)
        throw std::runtime_error("Frame '" + frame_name + "' has no valid orientation (not localized yet?)");
    const double x = q.x / norm, y = q.y / norm, z = q.z / norm, w = q.w / norm;
    // v' = v + 2w (u x v) + 2 u x (u x v),  u = (x, y, z)
    const std::array<double, 3> u{x, y, z};
    const std::array<double, 3> uv{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    const std::array<double, 3> uuv{u[1] * uv[2] - u[2] * uv[1], u[2] * uv[0] - u[0] * uv[2], u[0] * uv[1] - u[1] * uv[0]};
    return {v[0] + 2.0 * (w * uv[0] + uuv[0]), v[1] + 2.0 * (w * uv[1] + uuv[1]), v[2] + 2.0 * (w * uv[2] + uuv[2])};
}

const geometry_msgs::msg::Pose& poseOf(const std::map<std::string, geometry_msgs::msg::Pose>& poses,
                                       const std::string& frame, const std::string& stage)
{
    auto it = poses.find(frame);
    if (it == poses.end())
        throw std::runtime_error("Stage '" + stage + "': frame '" + frame + "' is not available");
    return it->second;
}
}  // namespace

// ─── doTask ───────────────────────────────────────────────────────────────────
bool TaskConfigInterpreter::doTask(
    std::string& current_task,
    std::map<std::string, geometry_msgs::msg::Pose>& waypoints,
    const std::map<std::string, std::string>& params)
{
    RCLCPP_INFO(m_node->get_logger(), "Create task");
    try
    {
        task_ = createTask(current_task, waypoints, params);
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(m_node->get_logger(), "Cannot build task '%s': %s", current_task.c_str(), e.what());
        return false;
    }

    try
    {
        task_.init();
    }
    catch (mtc::InitStageException& e)
    {
        RCLCPP_ERROR_STREAM(m_node->get_logger(), e);
        return false;
    }

    if (!task_.plan(15))
    {
        RCLCPP_ERROR_STREAM(m_node->get_logger(), "Task planning failed");
        return false;
    }
    task_.introspection().publishSolution(*task_.solutions().front());

    if (m_config["execute"].as<bool>(true)) {
        auto result = task_.execute(*task_.solutions().front());
        if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
        {
            RCLCPP_ERROR_STREAM(m_node->get_logger(), "Task execution failed");
            return false;
        }
    }

    return true;
}

// ─── createTask ───────────────────────────────────────────────────────────────
mtc::Task TaskConfigInterpreter::createTask(
    std::string& current_task,
    std::map<std::string, geometry_msgs::msg::Pose>& waypoints,
    const std::map<std::string, std::string>& params)
{
    mtc::Task task;
    task.stages()->setName(current_task);
    task.loadRobotModel(m_node->shared_from_this());

    // ── Arm group (robot.arm_group, required) ────────────────────────────────
    const std::string arm_group_name = robot_config::armGroup(m_config);

    // ── End-effector / hand frame ────────────────────────────────────────────
    // end_effector (robot.end_effectors.<name>.frame_id) or legacy hand_frame; no default.
    std::string hand_frame_config;
    const YAML::Node& task_node = m_config["tasks"][current_task];
    if (task_node["end_effector"]) {
        const std::string ee_name = task_node["end_effector"].as<std::string>();
        hand_frame_config = robot_config::endEffectorFrame(m_config, ee_name);
        RCLCPP_INFO(m_node->get_logger(), "end_effector: %s → frame_id: %s",
                    ee_name.c_str(), hand_frame_config.c_str());
    } else if (task_node["hand_frame"]) {
        hand_frame_config = task_node["hand_frame"].as<std::string>();
        RCLCPP_INFO(m_node->get_logger(), "hand_frame_config (legacy): %s", hand_frame_config.c_str());
    } else {
        throw std::runtime_error("Task '" + current_task + "' has neither end_effector nor hand_frame");
    }

    const auto& hand_frame = hand_frame_config;

    task.setProperty("group", arm_group_name);
    task.setProperty("ik_frame", hand_frame);

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
    mtc::Stage* current_state_ptr = nullptr;
#pragma GCC diagnostic pop

    auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
    current_state_ptr = stage_state_current.get();
    task.add(std::move(stage_state_current));

    // ── Planner defaults (Phase 3.7: read from robot.planners) ──────────────
    double cartesian_step = 0.01;
    double cartesian_vel  = 0.2, cartesian_acc  = 0.2;
    double interp_vel     = 0.2, interp_acc     = 0.2;

    if (m_config["robot"] && m_config["robot"]["planners"]) {
        const auto& planners_cfg = m_config["robot"]["planners"];
        if (planners_cfg["cartesian"]) {
            const auto& cp = planners_cfg["cartesian"];
            if (cp["step_size"])         cartesian_step = cp["step_size"].as<double>();
            if (cp["default_vel_acc"]) {
                cartesian_vel = cp["default_vel_acc"][0].as<double>();
                cartesian_acc = cp["default_vel_acc"][1].as<double>();
            }
        }
        if (planners_cfg["interpolation"] && planners_cfg["interpolation"]["default_vel_acc"]) {
            const auto& ip = planners_cfg["interpolation"]["default_vel_acc"];
            interp_vel = ip[0].as<double>();
            interp_acc = ip[1].as<double>();
        }
    }

    auto sampling_planner      = std::make_shared<mtc::solvers::PipelinePlanner>(m_node->shared_from_this());
    auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    auto cartesian_planner     = std::make_shared<mtc::solvers::CartesianPath>();

    cartesian_planner->setMaxVelocityScalingFactor(cartesian_vel);
    cartesian_planner->setMaxAccelerationScalingFactor(cartesian_acc);
    cartesian_planner->setStepSize(cartesian_step);

    interpolation_planner->setMaxVelocityScalingFactor(interp_vel);
    interpolation_planner->setMaxAccelerationScalingFactor(interp_acc);

    std::map<std::string, mtc::solvers::PlannerInterfacePtr> planners;
    planners["cartesian"]        = cartesian_planner;
    planners["interpolation"]    = interpolation_planner;
    planners["sampling_planner"] = sampling_planner;

    // Built-in template variables; a variable of the same name in params wins.
    std::map<std::string, std::string> stage_params = params;
    stage_params.emplace("ee_frame", hand_frame);
    stage_params.emplace("base_frame", robot_config::baseFrame(m_config));

    addStagesFromYaml(task, task_node, waypoints, planners, arm_group_name, hand_frame, stage_params);
    return task;
}

// ─── addStagesFromYaml ────────────────────────────────────────────────────────
void TaskConfigInterpreter::addStagesFromYaml(
    mtc::Task& task,
    const YAML::Node& task_config,
    const std::map<std::string, geometry_msgs::msg::Pose>& named_poses,
    std::map<std::string, mtc::solvers::PlannerInterfacePtr>& planners,
    const std::string& group_name,
    const std::string& hand_frame,
    const std::map<std::string, std::string>& params)
{
    RCLCPP_INFO(m_node->get_logger(), "addStagesFromYaml");
    const std::string base_frame = robot_config::baseFrame(m_config);

    // ── Read per-planner defaults once so each stage gets a clean baseline ────
    // Without this, a stage that sets vel_acc mutates the shared planner object
    // and subsequent stages using the same planner inherit those values instead
    // of the YAML-configured defaults.
    double cart_vel_def = 0.2, cart_acc_def = 0.2;
    double interp_vel_def = 0.2, interp_acc_def = 0.2;
    if (m_config["robot"] && m_config["robot"]["planners"]) {
        const auto& pcfg = m_config["robot"]["planners"];
        if (pcfg["cartesian"] && pcfg["cartesian"]["default_vel_acc"]) {
            cart_vel_def = pcfg["cartesian"]["default_vel_acc"][0].as<double>();
            cart_acc_def = pcfg["cartesian"]["default_vel_acc"][1].as<double>();
        }
        if (pcfg["interpolation"] && pcfg["interpolation"]["default_vel_acc"]) {
            interp_vel_def = pcfg["interpolation"]["default_vel_acc"][0].as<double>();
            interp_acc_def = pcfg["interpolation"]["default_vel_acc"][1].as<double>();
        }
    }

    for (const auto& stage_node : task_config["stages"])
    {
        std::string type = stage_node["type"].as<std::string>();
        std::string name = stage_node["name"].as<std::string>();

        // ── Non-motion stage types (Phase 3.2 / Phase 5) ─────────────────────
        // gripper and wait stages are handled by TaskOrchestrator, not MTC.
        // Skip them here so we don't crash on the missing planner field.
        if (type == "gripper" || type == "wait") {
            RCLCPP_INFO(m_node->get_logger(),
                        "Stage '%s' (type: %s) handled by orchestrator — skipped in MTC task",
                        name.c_str(), type.c_str());
            continue;
        }

        std::string planner_name = stage_node["planner"].as<std::string>();
        double min_distance = 0.1;
        double max_distance = 0.1;

        std::string hand_frame_name = hand_frame;
        if (stage_node["hand_frame"])
            hand_frame_name = stage_node["hand_frame"].as<std::string>();

        // Guard against unknown planner names before accessing the map
        if (!planners.count(planner_name)) {
            RCLCPP_ERROR(m_node->get_logger(),
                         "Unknown planner '%s' in stage '%s' — skipping",
                         planner_name.c_str(), name.c_str());
            continue;
        }
        auto planner = planners.at(planner_name);

        if (stage_node["minmax_dist"])
        {
            min_distance = numberFrom(stage_node["minmax_dist"][0], params, "minmax_dist[0] of " + name);
            max_distance = numberFrom(stage_node["minmax_dist"][1], params, "minmax_dist[1] of " + name);
        }

        // Reset to YAML defaults first, then apply stage-level override if present.
        // This ensures each stage starts from a known baseline regardless of what
        // the previous stage set on the same shared planner object.
        if (planner_name == "cartesian") {
            planner->setMaxVelocityScalingFactor(cart_vel_def);
            planner->setMaxAccelerationScalingFactor(cart_acc_def);
        } else if (planner_name == "interpolation") {
            planner->setMaxVelocityScalingFactor(interp_vel_def);
            planner->setMaxAccelerationScalingFactor(interp_acc_def);
        }

        if (stage_node["vel_acc"])
        {
            planner->setMaxVelocityScalingFactor(numberFrom(stage_node["vel_acc"][0], params, "vel_acc[0] of " + name));
            planner->setMaxAccelerationScalingFactor(numberFrom(stage_node["vel_acc"][1], params, "vel_acc[1] of " + name));
        }

        RCLCPP_INFO(m_node->get_logger(), "TASK TYPE %s", type.c_str());

        // ── move_to ──────────────────────────────────────────────────────────
        if (type == "move_to")
        {
            // Resolve template variables in target name (Phase 4.1)
            std::string target_name = resolveTemplateVar(
                stage_node["target"].as<std::string>(), params);

            // ── Determine target_type (Phase 3.1) ────────────────────────────
            // Explicit target_type in YAML takes priority.
            // Fallback infers from the hardcoded SRDF named-pose list for backward compat.
            std::string target_type = "";
            if (stage_node["target_type"])
                target_type = stage_node["target_type"].as<std::string>();

            if (target_type.empty()) {
                const YAML::Node& cfg_poses = m_config;
                const bool in_yaml_poses = cfg_poses["robot"] && cfg_poses["robot"]["named_poses"] &&
                                           cfg_poses["robot"]["named_poses"][target_name];
                target_type = (in_yaml_poses ||
                               target_name == "home_camera_vertical" ||
                               target_name == "home_camera"          ||
                               target_name == "home_camera_touch"    ||
                               target_name == "home_camera_magnet"   ||
                               target_name == "stylus_calibration")
                              ? "named_pose" : "tf_frame";
            }

            RCLCPP_INFO(m_node->get_logger(), "move_to target: %s (target_type: %s)",
                        target_name.c_str(), target_type.c_str());

            auto stage = std::make_unique<mtc::stages::MoveTo>(name, planner);
            stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
            // Optional group: moves another planning group than the arm, e.g. the hand.
            stage->setGroup(stage_node["group"]
                                ? resolveTemplateVar(stage_node["group"].as<std::string>(), params)
                                : group_name);
            stage->setIKFrame(hand_frame);

            if (target_type == "named_pose") {
                // Joint values from robot.named_poses in the YAML take priority.
                // Poses not listed there fall back to the SRDF joint state of that name.
                const YAML::Node& cfg = m_config;
                const YAML::Node yaml_poses =
                    (cfg["robot"] && cfg["robot"]["named_poses"]) ? cfg["robot"]["named_poses"] : YAML::Node();
                if (yaml_poses.IsMap() && yaml_poses[target_name] && yaml_poses[target_name].IsMap()) {
                    std::map<std::string, double> joint_goal;
                    for (const auto& joint : yaml_poses[target_name])
                        joint_goal[joint.first.as<std::string>()] = joint.second.as<double>();
                    RCLCPP_INFO(m_node->get_logger(), "named pose '%s': %zu joint values from YAML (robot.named_poses)",
                                target_name.c_str(), joint_goal.size());
                    stage->setGoal(joint_goal);
                } else {
                    RCLCPP_INFO(m_node->get_logger(), "named pose '%s': taken from SRDF", target_name.c_str());
                    stage->setGoal(target_name);
                }
                task.add(std::move(stage));
            } else {
                // tf_frame — look up pose in named_poses map
                auto it = named_poses.find(target_name);
                if (it == named_poses.end()) {
                    RCLCPP_ERROR(m_node->get_logger(),
                                 "Pose '%s' not in named_poses, skipping stage '%s'",
                                 target_name.c_str(), name.c_str());
                    // stage not added — skips this waypoint gracefully
                } else {
                    double off_x = 0.0, off_y = 0.0, off_z = 0.0;
                    if (stage_node["offset"]) {
                        off_x = numberFrom(stage_node["offset"][0], params, "offset[0] of " + name);
                        off_y = numberFrom(stage_node["offset"][1], params, "offset[1] of " + name);
                        off_z = numberFrom(stage_node["offset"][2], params, "offset[2] of " + name);
                    }

                    // offset_frame: target  -> the offset is given in the target frame's own axes
                    // offset_frame: <frame> -> in the axes of that frame (z of an interaction frame is the
                    //                          approach axis, so "above the target" is z < 0).
                    if (stage_node["offset_frame"]) {
                        std::string offset_frame = resolveTemplateVar(stage_node["offset_frame"].as<std::string>(), params);
                        if (offset_frame == "target")
                            offset_frame = target_name;
                        const auto rotated = rotateBy(poseOf(named_poses, offset_frame, name).orientation,
                                                      {off_x, off_y, off_z}, offset_frame);
                        off_x = rotated[0];
                        off_y = rotated[1];
                        off_z = rotated[2];
                        RCLCPP_INFO(m_node->get_logger(), "offset in frame '%s' -> base [%.3f %.3f %.3f]",
                                    offset_frame.c_str(), off_x, off_y, off_z);
                    }

                    // constrain_orientation: true  → PoseStamped (position + orientation).
                    //   Use when the gripper must arrive in a specific orientation, e.g.
                    //   stylus pick where subsequent align stages move in the ee frame.
                    // constrain_orientation: false (default) → PointStamped (position only).
                    //   IK solver is free to choose orientation — good for button presses
                    //   where approach direction doesn't matter.
                    bool constrain_orientation = false;
                    if (stage_node["constrain_orientation"])
                        constrain_orientation = stage_node["constrain_orientation"].as<bool>();

                    if (constrain_orientation) {
                        geometry_msgs::msg::PoseStamped target_pose;
                        target_pose.header.frame_id = base_frame;
                        target_pose.pose             = it->second;
                        target_pose.pose.position.x += off_x;
                        target_pose.pose.position.y += off_y;
                        target_pose.pose.position.z += off_z;
                        stage->setGoal(target_pose);
                    } else {
                        geometry_msgs::msg::PointStamped target_point;
                        target_point.header.frame_id = base_frame;
                        target_point.point.x = it->second.position.x + off_x;
                        target_point.point.y = it->second.position.y + off_y;
                        target_point.point.z = it->second.position.z + off_z;
                        stage->setGoal(target_point);
                    }
                    task.add(std::move(stage));
                }
            }
        }
        // ── move_relative ────────────────────────────────────────────────────
        else if (type == "move_relative")
        {
            // Phase 3.5: frame is now explicit in YAML; resolve template vars in it
            std::string frame_id = "world";
            if (stage_node["frame"])
                frame_id = resolveTemplateVar(stage_node["frame"].as<std::string>(), params);

            // direction: [x, y, z] or an axis ("+x", "-y", "{{axis}}"), in `frame` (a robot link or base).
            // direction_frame: a localized/TF frame whose axes the direction is given in. MTC cannot use
            // such frames as a reference, so the vector is rotated into the base frame here.
            std::array<double, 3> dir_vec = directionFrom(stage_node["direction"], params, "direction of " + name);
            if (stage_node["direction_frame"]) {
                const std::string direction_frame =
                    resolveTemplateVar(stage_node["direction_frame"].as<std::string>(), params);
                dir_vec = rotateBy(poseOf(named_poses, direction_frame, name).orientation, dir_vec, direction_frame);
                frame_id = base_frame;
                RCLCPP_INFO(m_node->get_logger(), "direction in frame '%s' -> base [%.3f %.3f %.3f]",
                            direction_frame.c_str(), dir_vec[0], dir_vec[1], dir_vec[2]);
            }

            geometry_msgs::msg::Vector3 dir;
            dir.x = dir_vec[0];
            dir.y = dir_vec[1];
            dir.z = dir_vec[2];

            RCLCPP_INFO(m_node->get_logger(), "Frame defined: %s", frame_id.c_str());

            auto stage = std::make_unique<mtc::stages::MoveRelative>(name, planner);
            stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
            stage->setGroup(group_name);
            stage->setMinMaxDistance(min_distance, max_distance);
            stage->setIKFrame(hand_frame);

            geometry_msgs::msg::Vector3Stamped vec;
            vec.header.frame_id = frame_id;
            vec.vector = dir;
            stage->setDirection(vec);

            task.add(std::move(stage));
        }
        // ── rotate: turn the last wrist joint by angle_deg (rotation about the tool axis) ──────
        // Positive angle = positive joint direction (right-hand rule about the tool z axis).
        // Joint limits: MoveIt clamps a target beyond a limit instead of failing, so keep the
        // angle well inside the joint range.
        else if (type == "rotate")
        {
            const std::string joint = stage_node["joint"]
                                          ? resolveTemplateVar(stage_node["joint"].as<std::string>(), params)
                                          : robot_config::wristJoint(m_config);
            const double angle_deg = numberFrom(stage_node["angle_deg"], params, "angle_deg of " + name);
            RCLCPP_INFO(m_node->get_logger(), "rotate: joint %s by %.2f deg", joint.c_str(), angle_deg);

            auto stage = std::make_unique<mtc::stages::MoveRelative>(name, planner);
            stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
            stage->setGroup(group_name);
            stage->setDirection(std::map<std::string, double>{ { joint, angle_deg * M_PI / 180.0 } });
            task.add(std::move(stage));
        }
        // ── move_to_path (serial container of sequential waypoints) ──────────
        else
        {
            RCLCPP_INFO(m_node->get_logger(), "Creating serial path container");
            auto path = std::make_unique<mtc::SerialContainer>("follow path");
            task.properties().exposeTo(path->properties(), { "group", "ik_frame" });
            path->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "ik_frame" });

            std::string target_name = resolveTemplateVar(
                stage_node["target"].as<std::string>(), params);
            int index = 0;
            for (auto& [path_point_name, path_point] : named_poses)
            {
                if (path_point_name == "screen" || path_point_name == "screen_align_pose")
                    continue;
                auto stage = std::make_unique<mtc::stages::MoveTo>(path_point_name, planner);
                RCLCPP_INFO(m_node->get_logger(), "target %s path_point_name %s",
                            target_name.c_str(), path_point_name.c_str());
                stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
                stage->setGroup(group_name);
                stage->setIKFrame(hand_frame);

                auto pose = named_poses.at(path_point_name);
                auto offset_vals = stage_node["offset"];
                geometry_msgs::msg::PointStamped offset_pose;
                offset_pose.header.frame_id = base_frame;
                offset_pose.point.x = pose.position.x + offset_vals[0].as<double>();
                offset_pose.point.y = pose.position.y + offset_vals[1].as<double>();
                offset_pose.point.z = pose.position.z + offset_vals[2].as<double>();
                stage->setGoal(offset_pose);
                path->insert(std::move(stage));
                index++;
            }
            task.add(std::move(path));
        }
    }
}
