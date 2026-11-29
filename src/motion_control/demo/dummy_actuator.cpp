#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "interfaces/msg/joint_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

using JointCommand = interfaces::msg::JointCommand;
using JointState = sensor_msgs::msg::JointState;

namespace {
enum class Stage {
    kNormal,
    kInvalidBrief,
    kNormalAfterBrief,
    kInvalidLengthy,
    kNormalAfterLengthy,
    kInvalidNonRecoverable
};

struct StageSpec {
    Stage stage;
    const char* name;
    double duration_s;
    bool invalid;
};

constexpr std::array<StageSpec, 6> kStages{{
    {Stage::kNormal, "normal", 5.0, false},
    {Stage::kInvalidBrief, "brief invalid", 0.25, true},
    {Stage::kNormalAfterBrief, "normal", 1.0, false},
    {Stage::kInvalidLengthy, "lengthy invalid", 1.0, true},
    {Stage::kNormalAfterLengthy, "normal", 1.0, false},
    {Stage::kInvalidNonRecoverable, "non-recoverable invalid", 3.0, true},
}};
}  // namespace

class DummyActuator : public rclcpp::Node {
   public:
    DummyActuator() : Node("dummy_actuator") {
        declare_parameter("test_mode", "nominal");
        test_mode_ = get_parameter("test_mode").as_string();
        if (test_mode_ != "nominal" && test_mode_ != "stress_test") {
            throw std::invalid_argument("test_mode must be 'nominal' or 'stress_test'");
        }

        subscription_ = create_subscription<JointCommand>(
            "joint_command", rclcpp::QoS(1).best_effort(),
            [this](const JointCommand::SharedPtr msg) { on_joint_command(msg); });

        publisher_ = create_publisher<JointState>("joint_state", rclcpp::QoS(1).best_effort());

        for (const auto& spec : kStages) {
            cycle_duration_s_ += spec.duration_s;
        }

        start_time_ = now();
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / 90.0),
                                   [this]() { publish_state(); });
    }

   private:
    std::string test_mode_;

    rclcpp::Time start_time_;
    rclcpp::Subscription<JointCommand>::SharedPtr subscription_;
    rclcpp::Publisher<JointState>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    std::vector<double> positions_{0.0, 0.0, 0.0};

    double cycle_duration_s_ = 0.0;
    size_t stage_index_ = kStages.size();

    size_t receive_log_counter_ = 0;
    size_t publish_log_counter_ = 0;

    void on_joint_command(const JointCommand::SharedPtr msg) {
        positions_ = msg->position;

        if (++receive_log_counter_ >= 30) {
            std::ostringstream position;
            for (size_t i = 0; i < msg->position.size(); ++i) {
                if (i > 0) {
                    position << ", ";
                }
                position << msg->position[i];
            }
            RCLCPP_INFO(get_logger(), "Received joint command: position=[%s]",
                        position.str().c_str());
            receive_log_counter_ = 0;
        }
    }

    void publish_state() {
        JointState msg;
        msg.header.stamp = now();
        msg.position = positions_;

        if (test_mode_ == "stress_test") {
            double t = std::fmod((now() - start_time_).seconds(), cycle_duration_s_);

            size_t index = 0;
            while (index + 1 < kStages.size() && t >= kStages[index].duration_s) {
                t -= kStages[index].duration_s;
                ++index;
            }

            if (index != stage_index_) {
                stage_index_ = index;
                RCLCPP_INFO(get_logger(), "Stage: %s", kStages[index].name);
            }

            if (kStages[index].invalid && !msg.position.empty()) {
                msg.position[0] = std::numeric_limits<double>::quiet_NaN();
            }
        }

        publisher_->publish(msg);

        if (++publish_log_counter_ >= 30) {
            std::ostringstream position;
            for (size_t i = 0; i < msg.position.size(); ++i) {
                if (i > 0) {
                    position << ", ";
                }
                position << msg.position[i];
            }

            RCLCPP_INFO(get_logger(), "Published joint state: position=[%s], stamp=%u.%09u",
                        position.str().c_str(), msg.header.stamp.sec, msg.header.stamp.nanosec);
            publish_log_counter_ = 0;
        }
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DummyActuator>());
    rclcpp::shutdown();
    return 0;
}
