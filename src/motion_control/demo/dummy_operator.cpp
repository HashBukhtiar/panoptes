#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>

#include "interfaces/msg/camera_orientation_command.hpp"
#include "rclcpp/rclcpp.hpp"

using CameraOrientationCommand = interfaces::msg::CameraOrientationCommand;

namespace {
constexpr double kStartDelay_s = 3.0;

constexpr double kPitchScale = 0.5;
constexpr double kRollScale = 0.2;

/* Chosen max speed is derivative of 0.3sin(2pi/5 * t) = 0.38 rad/s (under speed limit) */
constexpr double kSineAmplitude_rad = 0.3;
constexpr double kSinePeriod_s = 5.0;

/* Chosen max speed is 1 rad/s (over speed limit) */
constexpr double kLinearPeak_rad = 0.75;
constexpr double kLinearDuration_s = 3.0;

constexpr double kInvalidStart_s = 1.0;
constexpr double kInvalidEnd_s = 1.25;

constexpr double kStaleAge_s = 1.0;

enum class Stage {
    kSine,
    kPauseAfterSine,
    kLinear,
    kPauseAfterLinear,
    kInvalid,
    kPauseAfterInvalid,
    kStale,
    kPauseAfterStale
};

struct StageSpec {
    Stage stage;
    const char* name;
    double duration_s;
};

constexpr std::array<StageSpec, 8> kStages{{
    {Stage::kSine, "sine (under speed limit)", kSinePeriod_s},
    {Stage::kPauseAfterSine, "pause", 1.0},
    {Stage::kLinear, "linear (over speed limit)", kLinearDuration_s},
    {Stage::kPauseAfterLinear, "pause", 1.0},
    {Stage::kInvalid, "sine BUT brief invalid commands", 3.0},
    {Stage::kPauseAfterInvalid, "pause", 1.0},
    {Stage::kStale, "sine BUT persistent stale commands", 3.0},
    {Stage::kPauseAfterStale, "pause", 1.0},
}};
}  // namespace

class DummyOperator : public rclcpp::Node {
   public:
    DummyOperator() : Node("dummy_operator") {
        declare_parameter("test_mode", "nominal");
        test_mode_ = get_parameter("test_mode").as_string();
        if (test_mode_ != "nominal" && test_mode_ != "stress_test") {
            throw std::invalid_argument("test_mode must be 'nominal' or 'stress_test'");
        }

        publisher_ = create_publisher<interfaces::msg::CameraOrientationCommand>(
            "camera_orientation_command", rclcpp::QoS(1).best_effort());

        for (const auto& spec : kStages) {
            cycle_duration_s_ += spec.duration_s;
        }

        start_time_ = now();
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / 90.0),
                                   [this]() { publish_command(); });
    }

   private:
    std::string test_mode_;

    rclcpp::Time start_time_;
    rclcpp::Publisher<CameraOrientationCommand>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    double cycle_duration_s_ = 0.0;
    size_t stage_index_ = kStages.size();
    size_t log_counter_ = 0;

    /**
     * Sets yaw, and pitch and roll as fixed fractions of it.
     *
     * @param msg   Command to fill.
     * @param yaw   Yaw (rad).
     */
    static void set_angles(CameraOrientationCommand& msg, double yaw) {
        msg.yaw = yaw;
        msg.pitch = yaw * kPitchScale;
        msg.roll = yaw * kRollScale;
    }

    /**
     * Fills a full sine period, returning to centre.
     *
     * @param msg   Command to fill.
     * @param t     Time since the stage started (s).
     */
    void fill_sine(CameraOrientationCommand& msg, double t) {
        set_angles(msg, kSineAmplitude_rad * std::sin(2.0 * M_PI * t / kSinePeriod_s));
    }

    /**
     * Fills a linear sweep 0 -> +peak -> -peak -> 0.
     *
     * @param msg   Command to fill.
     * @param t     Time since the stage started (s).
     */
    void fill_linear(CameraOrientationCommand& msg, double t) {
        const double leg = kLinearDuration_s / 4.0;
        double fraction;
        if (t < leg) {
            fraction = t / leg;
        } else if (t < 3.0 * leg) {
            fraction = 2.0 - t / leg;
        } else {
            fraction = t / leg - 4.0;
        }
        set_angles(msg, kLinearPeak_rad * fraction);
    }

    /**
     * Fills a hold at centre, with NaN yaw during [kInvalidStart_s, kInvalidEnd_s).
     *
     * @param msg   Command to fill.
     * @param t     Time since the stage started (s).
     */
    void fill_invalid(CameraOrientationCommand& msg, double t) {
        fill_sine(msg, t);
        if (t >= kInvalidStart_s && t < kInvalidEnd_s) {
            msg.yaw = std::numeric_limits<double>::quiet_NaN();
        }
    }

    /**
     * Fills a hold at centre, with the stamp backdated by kStaleAge_s.
     *
     * @param msg   Command to fill.
     * @param t     Time since the stage started (s).
     */
    void fill_stale(CameraOrientationCommand& msg, double t) {
        fill_sine(msg, t);
        msg.header.stamp = now() - rclcpp::Duration::from_seconds(kStaleAge_s);
    }

    void publish_command() {
        CameraOrientationCommand msg;
        msg.header.stamp = now();
        msg.mode = 0;
        msg.is_absolute = true;

        const double elapsed = (now() - start_time_).seconds();

        if (test_mode_ == "nominal") {
            fill_sine(msg, elapsed);
        } else {
            if (elapsed < kStartDelay_s) {
                return;
            }
            double t = std::fmod(elapsed - kStartDelay_s, cycle_duration_s_);

            size_t index = 0;
            while (index + 1 < kStages.size() && t >= kStages[index].duration_s) {
                t -= kStages[index].duration_s;
                ++index;
            }

            if (index != stage_index_) {
                stage_index_ = index;
                RCLCPP_INFO(get_logger(), "Stage: %s", kStages[index].name);
            }

            switch (kStages[index].stage) {
                case Stage::kSine:
                    fill_sine(msg, t);
                    break;
                case Stage::kLinear:
                    fill_linear(msg, t);
                    break;
                case Stage::kInvalid:
                    fill_invalid(msg, t);
                    break;
                case Stage::kStale:
                    fill_stale(msg, t);
                    break;
                case Stage::kPauseAfterSine:
                case Stage::kPauseAfterLinear:
                case Stage::kPauseAfterInvalid:
                case Stage::kPauseAfterStale:
                    return;
            }
        }

        publisher_->publish(msg);

        if (++log_counter_ >= 30) {
            RCLCPP_INFO(
                get_logger(), "Published command: yaw=%.3f, pitch=%.3f, roll=%.3f, stamp=%u.%09u",
                msg.yaw, msg.pitch, msg.roll, msg.header.stamp.sec, msg.header.stamp.nanosec);
            log_counter_ = 0;
        }
    }
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DummyOperator>());
    rclcpp::shutdown();
    return 0;
}