#include "moveit_interface.h"
#include "robot_config.h"

MoveitInterface::MoveitInterface(const rclcpp::NodeOptions& options)
    : Node("moveit_interface", options)
{
    RCLCPP_INFO(this->get_logger(), "MoveitInterface node created");

    std::string pkg_share = ament_index_cpp::get_package_share_directory("moveit_interface");
    std::filesystem::path config_file = std::filesystem::path(pkg_share) / "config" / "move_group_params.yaml";
    m_yamlPath = config_file.string();
    m_config = YAML::LoadFile(m_yamlPath);
    loadRobotConfig(pkg_share);

    try
    {
        loadTaskSequence(pkg_share);
        robot_config::validate(m_config);
    }
    catch (const std::exception& e)
    {
        RCLCPP_FATAL(this->get_logger(), "Invalid configuration: %s", e.what());
        throw;
    }
    {
        std::string ee_names;
        for (const auto& ee : m_config["robot"]["end_effectors"])
            ee_names += (ee_names.empty() ? "" : ", ") + ee.first.as<std::string>();
        RCLCPP_INFO(this->get_logger(), "Robot setup: arm_group=%s base_frame=%s end_effectors=[%s]",
                    robot_config::armGroup(m_config).c_str(), robot_config::baseFrame(m_config).c_str(),
                    ee_names.c_str());
    }

    // Construct sub-components after the node base is ready
    m_gripper     = std::make_unique<GripperController>(this, m_config);
    m_perception  = std::make_unique<PerceptionBridge>(this, m_config);
    m_interpreter = std::make_unique<TaskConfigInterpreter>(this, m_config);
    m_orchestrator = std::make_unique<TaskOrchestrator>(this, m_perception.get(), m_gripper.get(), m_interpreter.get());

    m_triggerTask = this->create_service<std_srvs::srv::Trigger>(
        "trigger_task",
        std::bind(&MoveitInterface::triggerTaskCallback, this, std::placeholders::_1, std::placeholders::_2));

    m_state    = InterfaceState::IDLE;
    m_taskType = TaskType::NONE;

    setupPlanningScene();
}

MoveitInterface::~MoveitInterface()
{
}

namespace
{
// Copies every entry of `defaults` that `target` does not have yet. Maps are merged
// recursively, so values already in `target` always win.
void fillMissing(YAML::Node target, const YAML::Node& defaults)
{
    for (const auto& entry : defaults)
    {
        const std::string key = entry.first.as<std::string>();
        if (!target[key])
            target[key] = YAML::Clone(entry.second);
        else if (target[key].IsMap() && entry.second.IsMap())
            fillMissing(target[key], entry.second);
    }
}
}  // namespace

void MoveitInterface::loadRobotConfig(const std::string& pkg_share)
{
    // Node parameter first, then robot.config_file from move_group_params.yaml.
    std::string robot_file = this->declare_parameter<std::string>("robot_config_file", "");
    if (robot_file.empty() && m_config["robot"] && m_config["robot"]["config_file"])
        robot_file = m_config["robot"]["config_file"].as<std::string>();
    if (robot_file.empty())
    {
        RCLCPP_INFO(this->get_logger(), "No robot config file set, using only move_group_params.yaml");
        return;
    }

    std::filesystem::path path(robot_file);
    if (path.is_relative())
        path = std::filesystem::path(pkg_share) / "config" / path;

    try
    {
        const YAML::Node robot_config = YAML::LoadFile(path.string());
        if (robot_config["robot"] && robot_config["robot"].IsMap())
        {
            if (!m_config["robot"])
                m_config["robot"] = YAML::Node(YAML::NodeType::Map);
            fillMissing(m_config["robot"], robot_config["robot"]);
        }
        const auto poses = m_config["robot"]["named_poses"];
        RCLCPP_INFO(this->get_logger(), "Robot config loaded from %s (%zu named poses)",
                    path.c_str(), poses ? poses.size() : static_cast<size_t>(0));
    }
    catch (const YAML::Exception& e)
    {
        RCLCPP_ERROR(this->get_logger(),
            "Could not load robot config '%s': %s. Named poses fall back to the SRDF.",
            path.c_str(), e.what());
    }
}

// Reads the task_sequence from sequence_file into the main config, so the rest of the node sees
// one config tree. Any mistake throws: nothing is silently left out.
void MoveitInterface::loadTaskSequence(const std::string& pkg_share)
{
    if (m_config["task_sequence"])
        throw std::runtime_error("task_sequence: belongs in the sequence_file, not in move_group_params.yaml");
    if (!m_config["sequence_file"])
        throw std::runtime_error("move_group_params.yaml is missing sequence_file:");

    std::filesystem::path path(m_config["sequence_file"].as<std::string>());
    if (path.is_relative())
        path = std::filesystem::path(pkg_share) / "config" / path;

    YAML::Node steps;
    try
    {
        steps = YAML::LoadFile(path.string())["task_sequence"];
    }
    catch (const YAML::Exception& e)
    {
        throw std::runtime_error("Could not load '" + path.string() + "': " + e.what());
    }
    if (!steps || !steps.IsSequence() || steps.size() == 0)
        throw std::runtime_error("'" + path.string() + "' has no task_sequence: list");

    // Steps handled by TaskOrchestrator::executeStep itself; every other type must be a task.
    const std::set<std::string> cpp_steps = {
        "localize_board", "go_home", "open_gripper", "close_gripper",
        "screen_shape", "screen_text", "maze"};
    for (const auto& step : steps)
    {
        if (!step["type"])
            throw std::runtime_error("'" + path.string() + "' has a step without type:");
        const std::string type = step["type"].as<std::string>();
        if (!cpp_steps.count(type) && !m_config["tasks"][type])
            throw std::runtime_error("'" + path.string() + "': unknown step type '" + type + "'");
    }

    m_config["task_sequence"] = steps;
    RCLCPP_INFO(this->get_logger(), "Task sequence loaded from %s (%zu steps)", path.c_str(), steps.size());
}

void MoveitInterface::triggerTaskCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    m_completed = false;
    if (!m_config["custom_task"].as<bool>())
    {
        m_state = InterfaceState::IDLE;
        m_orchestrator->reset();  // reset task sequence index so re-trigger starts from step 1
    }
    response->success = true;
    response->message = "Task state trigger set";
}

void MoveitInterface::setupPlanningScene()
{
    moveit_msgs::msg::CollisionObject object2;
    object2.id = "base_object";
    // The arm's base frame: not every robot model has a "world" link (FR3 does not).
    object2.header.frame_id = robot_config::baseFrame(m_config);
    object2.primitives.resize(1);
    object2.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
    object2.primitives[0].dimensions = { 2.0, 2.0, 0.05 };

    geometry_msgs::msg::Pose pose2;
    pose2.position.x = 0.0;
    pose2.position.y = 0.0;
    pose2.position.z = -0.05;
    pose2.orientation.w = 1.0;
    object2.pose = pose2;

    scene_.applyCollisionObject(object2);
}

void MoveitInterface::run()
{
    if (m_config["custom_task"].as<bool>())
    {
        m_nextTaskType = TaskType::BYOD;
        m_state = InterfaceState::EXECUTE;
    }

    m_completed = true;
    while (rclcpp::ok())
    {
        if (!m_completed)
        {
            switch (m_state)
            {
                case InterfaceState::IDLE:
                    RCLCPP_INFO(this->get_logger(), "State: IDLE -> EXECUTE");
                    m_state = InterfaceState::EXECUTE;
                    break;

                case InterfaceState::EXECUTE:
                {
                    m_orchestrator->executeTasks(m_nextTaskType, m_state);
                    break;
                }

                case InterfaceState::DONE:
                {
                    RCLCPP_INFO(this->get_logger(), "All tasks completed. Staying in DONE state.");
                    m_completed = true;
                    break;
                }
            }
        }
        rclcpp::sleep_for(std::chrono::milliseconds(100));
    }
}
