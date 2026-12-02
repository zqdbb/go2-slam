// Hardware bridge is inert by default. Commission and explicitly enable before use.
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "unitree_api/msg/request.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sport_model.hpp"
#include "nlohmann/json.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

class TwistBridge : public rclcpp::Node
{
    using Clock = std::chrono::steady_clock;
public:
    TwistBridge() : Node("twist_bridge_node_cpp")
    {
        rcl_interfaces::msg::ParameterDescriptor immutable;
        immutable.read_only = true;
        const bool enabled = declare_parameter("motion_enabled", false, immutable);
        const bool commissioned = declare_parameter("safety_commissioned", false, immutable);
        const bool test_mode = declare_parameter("isolated_test_mode", false, immutable);
        std::string input = "/cmd_vel_safe", output = "/api/sport/request";
        if (test_mode) {
            const char * domain = std::getenv("ROS_DOMAIN_ID");
            const char * local = std::getenv("ROS_LOCALHOST_ONLY");
            if (!domain || std::string(domain) != "186" || !local || std::string(local) != "1")
                throw std::runtime_error("Test mode requires localhost-only ROS domain 186");
            input = declare_parameter("test_input_topic", std::string(""), immutable);
            output = declare_parameter("test_output_topic", std::string(""), immutable);
            for (const auto & topic : {input, output}) {
                if (get_node_topics_interface()->resolve_topic_name(topic, false).rfind("/go2_guard_test_", 0) != 0)
                    throw std::runtime_error("Test topics must have /go2_guard_test_ prefix");
            }
        } else if (get_node_topics_interface()->resolve_topic_name(input, false) != input ||
                   get_node_topics_interface()->resolve_topic_name(output, false) != output) {
            throw std::runtime_error("Refusing remapping of protected hardware bridge topics");
        }
        max_linear_ = declare_parameter("max_linear_speed", 0.15, immutable);
        max_lateral_ = declare_parameter("max_lateral_speed", 0.10, immutable);
        max_angular_ = declare_parameter("max_angular_speed", 0.30, immutable);
        command_timeout_ = declare_parameter("command_timeout", 0.25, immutable);
        const double values[] = {max_linear_, max_lateral_, max_angular_, command_timeout_};
        const double ceilings[] = {0.15, 0.10, 0.30, 0.25};
        for (size_t i=0; i<4; ++i) {
            if (!std::isfinite(values[i]) || values[i] <= 0 || values[i] > ceilings[i])
                throw std::runtime_error("Invalid or above-commissioning-limit parameter");
        }
        if (!enabled) {
            RCLCPP_WARN(get_logger(), "DISABLED: no actuator publisher, velocity subscription or watchdog");
            return;
        }
        if (!commissioned && !test_mode)
            throw std::runtime_error("Hardware mode requires completed safety commissioning");
        request_pub_ = create_publisher<unitree_api::msg::Request>(output, rclcpp::QoS(1));
        twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(input, rclcpp::QoS(1),
            [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) { on_twist(*msg); });
        watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { on_watchdog(); });
        RCLCPP_WARN(get_logger(), "Enabled bridge accepting ONLY %s", input.c_str());
    }

private:
    void publish_stop()
    {
        unitree_api::msg::Request msg;
        msg.header.identity.api_id = ROBOT_SPORT_API_ID_STOPMOVE;
        request_pub_->publish(msg);
    }

    void stop_if_active()
    {
        if (!moving_) return;  // No startup/posture requests while idle.
        moving_ = false;
        stop_until_ = Clock::now() + std::chrono::seconds(1);
        publish_stop();  // Repeat briefly on the wall timer to tolerate a lost packet.
    }

    void on_twist(const geometry_msgs::msg::Twist & msg)
    {
        const double fields[] = {msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z};
        for (double v : fields) {
            if (!std::isfinite(v)) { stop_if_active(); return; }
        }
        if (std::abs(msg.linear.z) > 1e-8 || std::abs(msg.angular.x) > 1e-8 ||
            std::abs(msg.angular.y) > 1e-8) { stop_if_active(); return; }
        double x = std::clamp(msg.linear.x, -max_linear_, max_linear_);
        double y = std::clamp(msg.linear.y, -max_lateral_, max_lateral_);
        const double norm = std::hypot(x, y);
        if (norm > max_linear_) { x *= max_linear_/norm; y *= max_linear_/norm; }
        const double yaw = std::clamp(msg.angular.z, -max_angular_, max_angular_);
        last_command_ = Clock::now();
        if (x == 0.0 && y == 0.0 && yaw == 0.0) { stop_if_active(); return; }
        moving_ = true;
        stop_until_ = Clock::time_point{};
        unitree_api::msg::Request request;
        request.header.identity.api_id = ROBOT_SPORT_API_ID_MOVE;
        request.parameter = nlohmann::json({{"x", x}, {"y", y}, {"z", yaw}}).dump();
        request_pub_->publish(request);
    }

    void on_watchdog()
    {
        const auto now = Clock::now();
        if (moving_ && std::chrono::duration<double>(now-last_command_).count() > command_timeout_)
            stop_if_active();
        if (!moving_ && now < stop_until_) publish_stop();
    }

    rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr request_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
    rclcpp::TimerBase::SharedPtr watchdog_;
    Clock::time_point last_command_{}, stop_until_{};
    double max_linear_{}, max_lateral_{}, max_angular_{}, command_timeout_{};
    bool moving_{false};
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    try { rclcpp::spin(std::make_shared<TwistBridge>()); }
    catch (const std::exception & e) {
        RCLCPP_FATAL(rclcpp::get_logger("twist_bridge"), "%s", e.what());
        rclcpp::shutdown();
        return 2;
    }
    rclcpp::shutdown();
    return 0;
}
