#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <functional>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>


#include <eigen3/Eigen/Geometry>
#include <librmcs/board/rmcs_board_ultra.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "hardware/device/bmi088_ekf.hpp"
#include "hardware/device/board_clock_lifter.hpp"
#include "hardware/device/can_packet.hpp"
#include "hardware/device/dji_motor.hpp"
#include "hardware/device/dm_motor.hpp"
#include "hardware/device/dr16.hpp"
#include "hardware/device/lk_motor.hpp"
#include "hardware/device/remote_control.hpp"
#include "hardware/util/feedback_freshness.hpp"

namespace rmcs_core::hardware {

class R4Ethercat
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    R4Ethercat()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        remote_control_ = std::make_unique<device::RemoteControl>(*this);
        chassis_board_ = std::make_unique<ChassisBoard>(
            *this, *command_component_, get_parameter("ethercat_interface_bottom_board").as_string());
    }

    void update() override {
        chassis_board_->update();
        remote_control_->update();
    }

private:
    class ChassisBoard final : public librmcs::board::RmcsBoardUltra::Callback {
    public:
        ChassisBoard(
            R4Ethercat& wheel_leg, rmcs_executor::Component& command, std::string_view interface)
            : receive_only_(wheel_leg.get_parameter_or<bool>("receive_only", true))
            , chassis_left_wheel_motor_(wheel_leg, command, "/wheel_leg/left_wheel")
            , chassis_right_wheel_motor_(wheel_leg, command, "/wheel_leg/right_wheel")
            , chassis_left_hip_motor_(wheel_leg, command, "/wheel_leg/left_hip_joint")
            , chassis_right_hip_motor_(wheel_leg, command, "/wheel_leg/right_hip_joint")
            , chassis_left_knee_motor_(wheel_leg, command, "/wheel_leg/left_knee_joint")
            , chassis_right_knee_motor_(wheel_leg, command, "/wheel_leg/right_knee_joint")
            , heading_(wheel_leg, command, "/gimbal/yaw")
            , bmi088_(
                  device::Bmi088Ekf::Config{
                      .body_to_sensor =
                          Eigen::AngleAxisd{std::numbers::pi, Eigen::Vector3d::UnitY()}
                              .toRotationMatrix(),
                      .sensor_position_body = {0.0, 0.0, -0.124},
                  }) {
            using namespace device;

            wheel_leg.register_output(
                "/wheel_leg/imu/acceleration", imu_acceleration_, Eigen::Vector3d::Zero());

            // Stock wheel gearboxes removed, 15.62 external reduction.
            chassis_left_wheel_motor_.configure(
                DjiMotor::Config{DjiMotor::Type::kM3508, 1}
                    .enable_multi_turn_angle()
                    .set_reversed()
                    .set_reduction_ratio(15.62));
            chassis_right_wheel_motor_.configure(
                DjiMotor::Config{DjiMotor::Type::kM3508, 2}
                    .enable_multi_turn_angle()
                    .set_reversed()
                    .set_reduction_ratio(15.62));

            require_dm_arming_ack_ = wheel_leg.get_parameter_or<bool>("require_dm_arming_ack", false);
            alternate_leg_can_ = wheel_leg.get_parameter_or<bool>("alternate_leg_can", false);
            const auto arming_ms = wheel_leg.get_parameter_or<double>("dm_arming_timeout_ms", 100.);
            const auto feedback_ms =
                wheel_leg.get_parameter_or<double>("motor_feedback_timeout_ms", 20.);
            if (!std::isfinite(arming_ms) || arming_ms < 1. || arming_ms > 1000.
                || !std::isfinite(feedback_ms) || feedback_ms < 1. || feedback_ms > 100.)
                throw std::invalid_argument("Invalid wheel-leg drive timeout");
            const auto arming_timeout = std::chrono::milliseconds{static_cast<long>(arming_ms)};
            motor_feedback_timeout_ns_ = static_cast<std::uint64_t>(feedback_ms * 1.e6);
            chassis_left_hip_motor_.configure(
                DmMotor::Config{DmMotor::Type::kDM8009, 1, 1}
                    .set_arming_timeout(arming_timeout)
                    .set_reversed()
                    .enable_multi_turn_angle());
            chassis_right_hip_motor_.configure(
                DmMotor::Config{DmMotor::Type::kDM8009, 2, 2}
                    .set_arming_timeout(arming_timeout)
                    .set_reversed()
                    .enable_multi_turn_angle());
            chassis_left_knee_motor_.configure(
                DmMotor::Config{DmMotor::Type::kDM8009, 1, 1}
                    .set_arming_timeout(arming_timeout)
                    .set_reversed()
                    .enable_multi_turn_angle());
            chassis_right_knee_motor_.configure(
                DmMotor::Config{DmMotor::Type::kDM8009, 2, 2}
                    .set_arming_timeout(arming_timeout)
                    .set_reversed()
                    .enable_multi_turn_angle());

            auto zero_point = int{0};
            if (!wheel_leg.get_parameter("yaw_motor_zero_point", zero_point)
                || zero_point < 0 || zero_point > 65535)
                throw std::invalid_argument("Expected a 16-bit heading encoder offset");
            heading_.configure(
                LkMotor::Config{LkMotor::Type::kMG4010Ei10}.set_encoder_zero_point(zero_point));

            wheel_leg.register_output(
                "/wheel_leg/imu/quaternion", imu_quaternion_, Eigen::Quaterniond::Identity());
            wheel_leg.register_output(
                "/wheel_leg/imu/angular_velocity", imu_angular_velocity_, Eigen::Vector3d::Zero());
            const std::array<std::string, 6> joints{"left_hip_joint",  "left_knee_joint",
                                                    "right_hip_joint", "right_knee_joint",
                                                    "left_wheel",      "right_wheel"};
            for (std::size_t i = 0; i < joints.size(); ++i)
                wheel_leg.register_output(
                    "/wheel_leg/" + joints[i] + "/feedback_steady_ns", motor_feedback_ns_[i],
                    std::uint64_t{0});
            wheel_leg.register_output(
                "/wheel_leg/imu/last_steady_ns", imu_feedback_ns_, std::uint64_t{0});
            wheel_leg.register_output("/wheel_leg/remote_fresh", remote_fresh_, false);
            wheel_leg.register_output("/wheel_leg/control_ready", control_ready_, false);
            wheel_leg.register_output("/wheel_leg/control_ready_blockers", ready_blockers_, 0);

            wheel_leg.remote_control_->register_dr16(&dr16_);
            if (interface.empty() || interface.find_first_of("*?[]/ ") != std::string_view::npos)
                throw std::invalid_argument("Expected a dedicated EtherCAT interface name");
            board_ = std::make_unique<librmcs::board::RmcsBoardUltra>(
                librmcs::board::EthercatOptions{.interface = interface}, *this);
        }

        void update() {
            chassis_left_wheel_motor_.update_status();
            chassis_right_wheel_motor_.update_status();
            chassis_left_hip_motor_.update_status();
            chassis_right_hip_motor_.update_status();
            chassis_left_knee_motor_.update_status();
            chassis_right_knee_motor_.update_status();

            heading_.update_status();
            // RemoteControl disables the timeout of a lone DR16; re-enable it before each update
            // so a lost remote still resets the chassis.
            dr16_.set_timeout_enabled(true);
            dr16_.update_status();
            *remote_fresh_ = dr16_.fresh_for(std::chrono::milliseconds{60});

            for (std::size_t i = 0; i < motor_feedback_ns_.size(); ++i)
                *motor_feedback_ns_[i] = motor_received_ns_[i].load(std::memory_order_relaxed);
            *imu_feedback_ns_ = imu_received_ns_.load(std::memory_order_acquire);
            if (const auto snapshot = bmi088_.snapshot()) {
                *imu_quaternion_ = snapshot->orientation;
                *imu_angular_velocity_ = snapshot->gyro_body;
            }
            *imu_acceleration_ = Eigen::Vector3d{
                acceleration_[0].load(std::memory_order_relaxed),
                acceleration_[1].load(std::memory_order_relaxed),
                acceleration_[2].load(std::memory_order_relaxed)};
            update_control_ready();
        }

        void command_update() {
            if (receive_only_ || !board_->connected())
                return;
            using namespace device;

            auto builder = board_->start_transmit();
            builder.can_transmit(
                Spec::kCans.kCan0,
                {.can_id = 0x200,
                 .can_data =
                     CanPacket8{
                         chassis_left_wheel_motor_.generate_command(),
                         chassis_right_wheel_motor_.generate_command(),
                         CanPacket8::PaddingQuarter{}, CanPacket8::PaddingQuarter{}}
                         .as_bytes()});

            const auto send_leg_command = [&](const Spec::Can& can, DmMotor& motor, bool due) {
                // Disable immediately even if the motor is between its regular transmit slots.
                if (!alternate_leg_can_ || due || motor.requires_immediate_disable())
                    builder.can_transmit(
                        can, {.can_id = motor.send_id(),
                              .can_data = motor.generate_command().as_bytes()});
            };
            send_leg_command(Spec::kCans.kCan1, chassis_left_hip_motor_, poll_left_leg_);
            send_leg_command(Spec::kCans.kCan1, chassis_right_hip_motor_, !poll_left_leg_);
            send_leg_command(Spec::kCans.kCan2, chassis_left_knee_motor_, poll_left_leg_);
            send_leg_command(Spec::kCans.kCan2, chassis_right_knee_motor_, !poll_left_leg_);
            poll_left_leg_ = !poll_left_leg_;
        }

    private:
        void update_control_ready() {
            constexpr std::uint64_t kImuTimeout = 20'000'000;
            const auto heading_ns = heading_ns_.load(std::memory_order_acquire);
            const auto now = steady_ns();
            // Preserve the baseline blocker mask and reserve new bits for transport and heading.
            int blockers = board_->connected() ? 0 : (1 << 11);
            if (!feedback_fresh(now, heading_ns, motor_feedback_timeout_ns_))
                blockers |= 1 << 12;
            if (receive_only_)
                blockers |= 1 << 13;
            for (std::size_t i = 0; i < motor_feedback_ns_.size(); ++i)
                if (!feedback_fresh(now, *motor_feedback_ns_[i], motor_feedback_timeout_ns_))
                    blockers |= 1 << i;
            if (!feedback_fresh(now, *imu_feedback_ns_, kImuTimeout))
                blockers |= 1 << 6;
            const auto ready = [this](const device::DmMotor& motor) {
                return require_dm_arming_ack_ ? motor.torque_ready() : motor.enabled();
            };
            const std::array enabled{
                ready(chassis_left_hip_motor_), ready(chassis_left_knee_motor_),
                ready(chassis_right_hip_motor_), ready(chassis_right_knee_motor_)};
            for (std::size_t i = 0; i < enabled.size(); ++i)
                if (!enabled[i])
                    blockers |= 1 << (7 + i);
            *ready_blockers_ = blockers;
            *control_ready_ = blockers == 0;
        }

        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;
            if (data.can_data.size() != 8)
                return;
            const auto can_id = data.can_id;

            if (can == Spec::kCans.kCan0) {
                if (can_id == 0x201)
                    store_motor_status(chassis_left_wheel_motor_, data.can_data, 4);
                else if (can_id == 0x202)
                    store_motor_status(chassis_right_wheel_motor_, data.can_data, 5);
            } else if (can == Spec::kCans.kCan1) {
                if (can_id == chassis_left_hip_motor_.master_id()) {
                    store_motor_status(chassis_left_hip_motor_, data.can_data, 0);
                } else if (can_id == chassis_right_hip_motor_.master_id()) {
                    store_motor_status(chassis_right_hip_motor_, data.can_data, 2);
                }
            } else if (can == Spec::kCans.kCan2) {
                if (can_id == chassis_left_knee_motor_.master_id()) {
                    store_motor_status(chassis_left_knee_motor_, data.can_data, 1);
                } else if (can_id == chassis_right_knee_motor_.master_id()) {
                    store_motor_status(chassis_right_knee_motor_, data.can_data, 3);
                }
            } else if (can == Spec::kCans.kCan3) {
                if (can_id == 0x141) {
                    // Passive heading reference only. Ignore frames without encoder data.
                    const auto kind = std::to_integer<unsigned>(data.can_data[0]);
                    if (kind == 0x9C || (kind >= 0xA0 && kind <= 0xA8)) {
                        heading_.store_status(data.can_data);
                        heading_ns_.store(steady_ns(), std::memory_order_release);
                    }
                }
            }
        }

        void store_motor_status(auto& motor, std::span<const std::byte> data, std::size_t index) {
            if constexpr (std::is_same_v<decltype(motor.store_status(data)), bool>) {
                if (!motor.store_status(data))
                    return;
            } else {
                motor.store_status(data);
            }
            motor_received_ns_[index].store(steady_ns(), std::memory_order_relaxed);
        }

        static std::uint64_t steady_ns() {
            return static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now().time_since_epoch())
                    .count());
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kDbus) {
                dr16_.store_status(data.uart_data.data(), data.uart_data.size());
            }
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            // BMI088 +/-6 g range, transformed by the chassis Ry(pi) mounting.
            Eigen::Vector3d acceleration =
                Eigen::Vector3d{
                    static_cast<double>(data.x), static_cast<double>(data.y),
                    static_cast<double>(data.z)}
                * (6.0 * 9.81 / 32767.0);
            acceleration.x() = -acceleration.x();
            acceleration.z() = -acceleration.z();
            for (int i = 0; i < 3; ++i)
                acceleration_[i].store(acceleration[i], std::memory_order_relaxed);
            const auto timestamp = board_clock_lifter_.advance_timebase(data.timestamp_quarter_us);
            bmi088_.push_accelerometer_sample(data.x, data.y, data.z, timestamp);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            const auto timestamp = board_clock_lifter_.lift_timestamp(data.timestamp_quarter_us);
            if (!timestamp.has_value())
                return;
            if (bmi088_.try_update_with_gyroscope_sample(data.x, data.y, data.z, *timestamp))
                imu_received_ns_.store(steady_ns(), std::memory_order_release);
        }

        const bool receive_only_;
        std::atomic<std::uint64_t> heading_ns_{0};
        device::DjiMotor chassis_left_wheel_motor_, chassis_right_wheel_motor_;
        device::DmMotor chassis_left_hip_motor_, chassis_right_hip_motor_;
        device::DmMotor chassis_left_knee_motor_, chassis_right_knee_motor_;
        OutputInterface<bool> control_ready_;
        OutputInterface<int> ready_blockers_;
        bool require_dm_arming_ack_ = false;
        bool alternate_leg_can_ = false;
        bool poll_left_leg_ = true;
        std::uint64_t motor_feedback_timeout_ns_ = 20'000'000;
        std::array<OutputInterface<std::uint64_t>, 6> motor_feedback_ns_;
        std::array<std::atomic<std::uint64_t>, 6> motor_received_ns_{};
        OutputInterface<std::uint64_t> imu_feedback_ns_;
        std::atomic<std::uint64_t> imu_received_ns_{0};

        device::LkMotor heading_;
        device::Dr16 dr16_;
        OutputInterface<bool> remote_fresh_;

        device::Bmi088Ekf bmi088_;
        device::BoardClockLifter board_clock_lifter_;
        OutputInterface<Eigen::Quaterniond> imu_quaternion_;
        OutputInterface<Eigen::Vector3d> imu_angular_velocity_;
        OutputInterface<Eigen::Vector3d> imu_acceleration_;
        std::array<std::atomic<double>, 3> acceleration_{};

        // Destroy the SDK session before any callback targets.
        std::unique_ptr<librmcs::board::RmcsBoardUltra> board_;
    };

    struct CommandTransmitter : public rmcs_executor::Component {
        std::function<void()> fn;

        template <typename Fn>
        explicit CommandTransmitter(Fn&& fn)
            : fn{std::forward<Fn>(fn)} {}

        void update() override { fn(); }
    };

    std::shared_ptr<rmcs_executor::Component> command_component_{
        create_partner_component<CommandTransmitter>(
            get_component_name() + "_command", [this] { chassis_board_->command_update(); })};
    std::unique_ptr<device::RemoteControl> remote_control_;
    std::unique_ptr<ChassisBoard> chassis_board_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::R4Ethercat, rmcs_executor::Component)
