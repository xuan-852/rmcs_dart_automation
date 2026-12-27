#include <mutex>
#include <string>
#include <utility>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <std_msgs/msg/string.hpp>

namespace rmcs_dart_guidance::v2 {

// ═════════════════════════════════════════════════════════════════════════════
// BenchCommandBridge（仅台架测试使用，禁止与 DartAgentRemoteBridge 同时加载）
//
//   用途：不接遥控器时，用 ROS 字符串命令直接驱动 DartAgent 做台架单步/循环测试。
//   订阅话题：/dart/agent/command（std_msgs/msg/String），例如：
//     ros2 topic pub --once /dart/agent/command std_msgs/msg/String "{data: 'dart-cycle'}"
//   输出接口：/dart/manager/command（std::string）
//     每条 ROS 命令输出一帧字符串，下一帧自动输出空串，方便同一条命令重复触发。
// ═════════════════════════════════════════════════════════════════════════════
class BenchCommandBridge
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    BenchCommandBridge()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_output("/dart/manager/command", command_output_, std::string{});
        subscription_ = create_subscription<std_msgs::msg::String>(
            "/dart/agent/command", rclcpp::QoS{10},
            [this](std_msgs::msg::String::UniquePtr msg) {
                std::lock_guard<std::mutex> lock(mutex_);
                pending_command_ = msg->data;
            });
        RCLCPP_WARN(
            get_logger(), "[BenchCommandBridge] bench-only bridge active on /dart/agent/command");
    }

    void update() override {
        std::string command;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            command = std::move(pending_command_);
            pending_command_.clear();
        }
        *command_output_ = std::move(command);
    }

private:
    std::mutex mutex_;
    std::string pending_command_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
    OutputInterface<std::string> command_output_;
};

} // namespace rmcs_dart_guidance::v2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_dart_guidance::v2::BenchCommandBridge, rmcs_executor::Component)
