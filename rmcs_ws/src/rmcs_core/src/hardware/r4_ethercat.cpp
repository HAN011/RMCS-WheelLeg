#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fnmatch.h>
#include <format>
#include <functional>
#include <memory>
#include <mutex>
#include <net/if.h>
#include <numbers>
#include <optional>
#include <semaphore>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include <eigen3/Eigen/Geometry>
#include <librmcs/board/rmcs_board_lite.hpp>
#include <librmcs/board/rmcs_board_ultra.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_description/tf_description.hpp>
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
        if (get_parameter_or<bool>("gimbal_manual_enabled", false)) {
            if (get_parameter_or<bool>("receive_only", true)
                || get_parameter_or<bool>("alternating_disabled_probe", false)
                || !get_parameter_or<bool>("poll_heading_encoder", false))
                throw std::invalid_argument("Manual gimbal control requires the bidirectional control entry");
            command_component_->register_input("/chassis/control_enable", gimbal_control_enable_);
            command_component_->register_input("/r4_classical/flat/drive_active", flat_drive_active_);
            command_component_->register_input("/wheel_leg/remote_fresh", gimbal_remote_fresh_);
            register_output("/tf", gimbal_tf_);
            register_output("/gimbal/manual_feedback_fresh", gimbal_feedback_fresh_, false);
            pitch_board_ = std::make_unique<PitchBoard>(*this, *command_component_);
        }
        chassis_board_ = std::make_unique<ChassisBoard>(
            *this, *command_component_, get_parameter("ethercat_interface_bottom_board").as_string());
    }

    void update() override {
        chassis_board_->update();
        remote_control_->update();
        if (pitch_board_) {
            pitch_board_->update();
            *gimbal_feedback_fresh_ =
                chassis_board_->heading_fresh(steady_ns()) && pitch_board_->fresh();
        }
    }

private:
    static std::uint64_t steady_ns() {
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch())
                .count());
    }

    class GimbalDrive {
    public:
        GimbalDrive(rmcs_executor::Component& node, const std::string& prefix) {
            node.register_output(prefix + "/command_current_raw", current_, 0);
            node.register_output(prefix + "/drive_phase", phase_, 0);
        }

        device::CanPacket8 next(device::LkMotor& motor, bool enabled, bool fresh) {
            constexpr double torque_limit = 3.0; // N·m at the driver interface
            const double target = motor.control_torque();

            if (!enabled)
                feedback_lost_ = false;
            else if (!fresh)
                feedback_lost_ = true;

            const bool requested = enabled && !feedback_lost_ && std::isfinite(target);
            auto packet = device::LkMotor::generate_status_request();
            // Repeat zero-current commands after a drive attempt.
            drive_attempted_ |= requested;
            if (drive_attempted_) {
                packet = motor.generate_drive_command(
                    requested, device::LkMotorDriveScheduler::Clock::now(),
                    std::clamp(target, -torque_limit, torque_limit)).value_or(packet);
            }

            *phase_ = static_cast<int>(motor.drive_phase());
            *current_ = 0;
            const auto bytes = packet.as_bytes();
            if (std::to_integer<unsigned>(bytes[0]) == 0xA1) {
                const auto raw = std::to_integer<unsigned>(bytes[4])
                               | (std::to_integer<unsigned>(bytes[5]) << 8);
                *current_ = static_cast<std::int16_t>(raw);
            }
            return packet;
        }

    private:
        OutputInterface<int> current_, phase_;
        bool feedback_lost_ = false, drive_attempted_ = false;
    };

    class PitchBoard final : public librmcs::board::RmcsBoardLite::Callback {
    public:
        PitchBoard(R4Ethercat& node, rmcs_executor::Component& command)
            : tf_(node.gimbal_tf_)
            , motor_(node, command, "/gimbal/pitch")
            , drive_(node, "/gimbal/pitch")
            , imu_(device::Bmi088Ekf::Config{
                  .body_to_sensor =
                      Eigen::AngleAxisd{std::numbers::pi / 2., Eigen::Vector3d::UnitZ()}
                          .toRotationMatrix()}) {
            const auto serial = node.get_parameter("board_serial_gimbal_board").as_string();
            const auto zero = node.get_parameter("pitch_motor_zero_point").as_int();
            if (serial.empty() || zero < 0 || zero > 65535)
                throw std::invalid_argument("Gimbal pitch requires a USB serial and a 16-bit zero");
            motor_.configure(
                device::LkMotor::Config{device::LkMotor::Type::kMG4010Ei10}
                    .set_encoder_zero_point(static_cast<int>(zero)));
            node.register_output("/gimbal/pitch/feedback_steady_ns", feedback_time_, std::uint64_t{0});
            node.register_output("/gimbal/imu/feedback_steady_ns", imu_time_, std::uint64_t{0});
            node.register_output("/gimbal/yaw/velocity_imu", yaw_velocity_, 0.);
            node.register_output("/gimbal/pitch/velocity_imu", pitch_velocity_, 0.);
            board_ = std::make_unique<librmcs::board::RmcsBoardLite>(*this, serial);
        }

        void update() {
            motor_.update_status();
            *feedback_time_ = received_ns_.load(std::memory_order_acquire);
            *imu_time_ = imu_ns_.load(std::memory_order_acquire);
            const auto now = steady_ns();
            fresh_ = feedback_fresh(now, *feedback_time_, 20'000'000)
                  && feedback_fresh(now, *imu_time_, 20'000'000);
            tf_->set_state<rmcs_description::YawLink, rmcs_description::PitchLink>(motor_.angle());
            if (const auto snapshot = imu_.snapshot()) {
                *yaw_velocity_ = snapshot->gyro_body.z();
                *pitch_velocity_ = snapshot->gyro_body.y();
                tf_->set_transform<rmcs_description::PitchLink, rmcs_description::OdomImu>(
                    snapshot->orientation.conjugate());
            }
        }

        bool fresh() const { return fresh_; }

        void command_update(bool enabled, bool fresh) {
            auto packet = drive_.next(motor_, enabled, fresh);
            board_->start_transmit().can_transmit(
                Spec::kCans.kCan0, {.can_id = kPitchId, .can_data = packet.as_bytes()});
        }

    private:
        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (can != Spec::kCans.kCan0 || data.is_extended_can_id || data.is_remote_transmission
                || data.can_id != kPitchId || data.can_data.size() != 8)
                return;

            motor_.store_status(data.can_data);
            if (has_lk_angle(data.can_data))
                received_ns_.store(steady_ns(), std::memory_order_release);
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            const auto time = clock_.advance_timebase(data.timestamp_quarter_us);
            imu_.push_accelerometer_sample(data.x, data.y, data.z, time);
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            const auto time = clock_.lift_timestamp(data.timestamp_quarter_us);
            if (time && imu_.try_update_with_gyroscope_sample(data.x, data.y, data.z, *time))
                imu_ns_.store(steady_ns(), std::memory_order_release);
        }

        static constexpr unsigned kPitchId = 0x142;
        OutputInterface<rmcs_description::Tf>& tf_;
        device::LkMotor motor_;
        GimbalDrive drive_;
        device::Bmi088Ekf imu_;
        device::BoardClockLifter clock_;
        std::atomic<std::uint64_t> received_ns_{0}, imu_ns_{0};
        OutputInterface<std::uint64_t> feedback_time_, imu_time_;
        OutputInterface<double> yaw_velocity_, pitch_velocity_;
        bool fresh_ = false;
        std::unique_ptr<librmcs::board::RmcsBoardLite> board_;
    };

    static bool has_lk_angle(std::span<const std::byte> data) {
        const auto kind = std::to_integer<unsigned>(data[0]);
        return kind == 0x9C || (kind >= 0xA0 && kind <= 0xA8);
    }

    class ChassisBoard final : public librmcs::board::RmcsBoardUltra::Callback {
    public:
        ChassisBoard(
            R4Ethercat& wheel_leg, rmcs_executor::Component& command, std::string_view interface)
            : receive_only_(wheel_leg.get_parameter_or<bool>("receive_only", true))
            , alternating_probe_(wheel_leg.get_parameter_or<bool>("alternating_disabled_probe", false))
            , staggered_(wheel_leg.get_parameter_or<bool>("stagger_leg_batches", false))
            , poll_heading_(wheel_leg.get_parameter_or<bool>("poll_heading_encoder", false))
            , leg_divider_(wheel_leg.get_parameter_or<int>("leg_command_divider", 1))
            , interface_(resolve_ethercat_interface(interface))
            , logger_(wheel_leg.get_logger())
            , chassis_left_wheel_motor_(wheel_leg, command, "/wheel_leg/left_wheel")
            , chassis_right_wheel_motor_(wheel_leg, command, "/wheel_leg/right_wheel")
            , chassis_left_hip_motor_(wheel_leg, command, "/wheel_leg/left_hip_joint")
            , chassis_right_hip_motor_(wheel_leg, command, "/wheel_leg/right_hip_joint")
            , chassis_left_knee_motor_(wheel_leg, command, "/wheel_leg/left_knee_joint")
            , chassis_right_knee_motor_(wheel_leg, command, "/wheel_leg/right_knee_joint")
            , heading_(wheel_leg, command, "/gimbal/yaw")
            , imu_config_{
                  .body_to_sensor = Eigen::AngleAxisd{std::numbers::pi, Eigen::Vector3d::UnitY()}
                                        .toRotationMatrix(),
                  .sensor_position_body = {0.0, 0.0, -0.124},
                  .gyro_bias_rad_per_sec = load_gyro_bias(wheel_leg),
              }
            , bmi088_(std::in_place, imu_config_) {
            using namespace device;

            if (staggered_) {
                if (alternating_probe_ || receive_only_ || leg_divider_ != 1)
                    throw std::invalid_argument("Staggered control requires undivided exchange");
                wheel_leg.register_input("/predefined/timestamp", cycle_start_);
            }
            if (alternating_probe_ || staggered_) {
                if (receive_only_ || leg_divider_ != 1)
                    throw std::invalid_argument("Alternating transmission requires undivided exchange");
                wheel_leg.register_input("/predefined/update_rate", probe_rate_);
                wheel_leg.register_output(
                    "/wheel_leg/ethercat/left_tx_ns", left_tx_ns_, std::uint64_t{0});
                wheel_leg.register_output(
                    "/wheel_leg/ethercat/right_tx_ns", right_tx_ns_, std::uint64_t{0});
            }
            if (leg_divider_ != 1 && leg_divider_ != 2)
                throw std::invalid_argument("leg_command_divider must be 1 or 2");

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
            if (wheel_leg.pitch_board_) {
                yaw_drive_.emplace(wheel_leg, "/gimbal/yaw");
                tf_ = &wheel_leg.gimbal_tf_;
                gimbal_feedback_fresh_ = &wheel_leg.gimbal_feedback_fresh_;
            }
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
                motor_feedback_[i].bind(wheel_leg, "/wheel_leg/" + joints[i] + "/feedback_");
            heading_feedback_.bind(wheel_leg, "/wheel_leg/heading/feedback_");
            wheel_leg.register_output(
                "/wheel_leg/heading/request_sequence", heading_requests_, std::uint64_t{0});
            wheel_leg.register_output(
                "/wheel_leg/heading/can3_sequence", can3_frames_, std::uint64_t{0});
            wheel_leg.register_output(
                "/wheel_leg/heading/id_sequence", heading_frames_, std::uint64_t{0});
            gyro_feedback_.bind(wheel_leg, "/wheel_leg/imu/", "last_steady_ns");
            filtered_feedback_.bind(wheel_leg, "/wheel_leg/imu/filtered_");
            accel_feedback_.bind(wheel_leg, "/wheel_leg/imu/acceleration_");
            wheel_leg.register_output("/wheel_leg/feedback_available", available_, false);
            wheel_leg.register_output("/wheel_leg/feedback_fresh", fresh_, false);
            wheel_leg.register_output("/wheel_leg/dm_control_ready", dm_ready_, false);
            wheel_leg.register_output("/wheel_leg/dr16_fresh", dr16_fresh_, false);
            wheel_leg.register_output("/wheel_leg/ethercat/connected", connected_, false);
            wheel_leg.register_output(
                "/wheel_leg/ethercat/tx_sequence", tx_sequence_, std::uint64_t{0});
            wheel_leg.register_output(
                "/wheel_leg/ethercat/leg_tx_sequence", leg_tx_sequence_, std::uint64_t{0});
            wheel_leg.register_output(
                "/wheel_leg/ethercat/reconnect_count", reconnect_count_, std::uint64_t{0});
            wheel_leg.register_output("/wheel_leg/remote_fresh", remote_fresh_, false);
            wheel_leg.register_output("/wheel_leg/control_ready", control_ready_, false);
            wheel_leg.register_output("/wheel_leg/control_ready_blockers", ready_blockers_, 0);

            wheel_leg.remote_control_->register_dr16(&dr16_);
            open_board();
            reconnect_thread_ =
                std::jthread([this](std::stop_token stop) { reconnect_loop(stop); });
        }

        ~ChassisBoard() override {
            if (reconnect_thread_.joinable()) {
                reconnect_thread_.request_stop();
                reconnect_request_.release();
                reconnect_thread_.join();
            }
            board_.reset();
        }

        void update() {
            // Only the worker can touch the board and filter while reconnecting.
            const bool reconnecting = reconnecting_.load(std::memory_order_acquire);
            *connected_ = !reconnecting && board_->connected();
            *reconnect_count_ = reconnects_.load(std::memory_order_relaxed);
            chassis_left_wheel_motor_.update_status();
            chassis_right_wheel_motor_.update_status();
            chassis_left_hip_motor_.update_status();
            chassis_right_hip_motor_.update_status();
            chassis_left_knee_motor_.update_status();
            chassis_right_knee_motor_.update_status();

            *heading_requests_ = heading_request_count_;
            *can3_frames_ = can3_count_.load(std::memory_order_relaxed);
            *heading_frames_ = heading_count_.load(std::memory_order_relaxed);
            heading_feedback_.publish(*connected_);
            heading_.update_status();
            if (tf_) {
                (*tf_)->set_state<rmcs_description::GimbalCenterLink, rmcs_description::YawLink>(
                    heading_.angle());
            }
            // RemoteControl disables the timeout of a lone DR16; re-enable it before each update
            // so a lost remote still resets the chassis.
            dr16_.set_timeout_enabled(true);
            dr16_.update_status();
            *dr16_fresh_ = *connected_ && remote_received_.load(std::memory_order_acquire)
                        && dr16_.fresh_for(std::chrono::milliseconds{60});
            *remote_fresh_ = *dr16_fresh_;

            for (auto& motor : motor_feedback_)
                motor.publish(*connected_);
            gyro_feedback_.publish(*connected_);
            filtered_feedback_.publish(*connected_);
            if (alternating_probe_ || staggered_) {
                if (*probe_rate_ != (staggered_ ? 1000. : 2000.))
                    throw std::invalid_argument("Unexpected executor rate for alternating transmission");
                *left_tx_ns_ = left_sent_;
                *right_tx_ns_ = right_sent_;
            }
            *tx_sequence_ = tx_count_;
            *leg_tx_sequence_ = leg_tx_count_;
            if (!*connected_)
                skip_legs_ = false;
            accel_feedback_.publish(*connected_);
            if (*connected_) {
                if (const auto snapshot = bmi088_->snapshot()) {
                    *imu_quaternion_ = snapshot->orientation;
                    *imu_angular_velocity_ = snapshot->gyro_body;
                }
                *imu_acceleration_ = Eigen::Vector3d{
                    acceleration_[0].load(std::memory_order_relaxed),
                    acceleration_[1].load(std::memory_order_relaxed),
                    acceleration_[2].load(std::memory_order_relaxed)};
            }
            update_control_ready();
            if (!reconnecting && !*connected_) {
                reconnecting_.store(true, std::memory_order_release);
                reconnect_request_.release();
            }
        }

        bool heading_fresh(std::uint64_t now) const {
            return *connected_
                && feedback_fresh(now, *heading_feedback_.timestamp, motor_feedback_timeout_ns_);
        }

        void command_update(bool gimbal_enabled) {
            // Both partners run on the same executor thread. If update handed off the
            // session, never transmit until a new update has sampled the new board.
            if (receive_only_ || !*connected_ || reconnecting_.load(std::memory_order_acquire)
                || !board_->connected())
                return;
            using namespace device;

            if (alternating_probe_) {
                send_disabled_probe();
                return;
            }

            if (staggered_) {
                send_staggered(gimbal_enabled);
                return;
            }

            // Keep the wheel frame at executor rate. Never defer a new disable request.
            unsigned enabled_mask = 0;
            for (const auto& leg : leg_channels_)
                if (std::isfinite(leg.motor.control_torque()))
                    enabled_mask |= 1U << leg.feedback_index;
            const bool send_legs = !skip_legs_ || (last_enabled_mask_ & ~enabled_mask) != 0;
            {
                auto builder = board_->start_transmit();
                send_wheels(builder);
                if (send_legs) {
                    for (const auto& leg : leg_channels_)
                        builder.can_transmit(
                            leg.bus, {.can_id = leg.motor.send_id(),
                                      .can_data = leg.motor.generate_command().as_bytes()});
                }
                exchange_heading(builder, gimbal_enabled);
            }
            if (send_legs) {
                ++leg_tx_count_;
                last_enabled_mask_ = enabled_mask;
            }
            skip_legs_ = leg_divider_ == 2 && send_legs;
            ++tx_count_;
        }

    private:
        void send_wheels(auto& builder) {
            using namespace device;
            builder.can_transmit(
                Spec::kCans.kCan0,
                {.can_id = 0x200,
                 .can_data =
                     CanPacket8{
                         chassis_left_wheel_motor_.generate_command(),
                         chassis_right_wheel_motor_.generate_command(),
                         CanPacket8::PaddingQuarter{}, CanPacket8::PaddingQuarter{}}
                         .as_bytes()});
        }

        // Both halves use one control sample and the same SDK owner. Schedule the
        // second submission against the executor clock to avoid accumulating drift.
        void send_staggered(bool gimbal_enabled) {
            using namespace std::chrono_literals;
            const auto start = *cycle_start_;
            {
                auto builder = board_->start_transmit();
                send_wheels(builder);
                for (const auto& leg : leg_channels_)
                    if (leg.feedback_index < 2)
                        builder.can_transmit(leg.bus, {.can_id = leg.motor.send_id(),
                            .can_data = leg.motor.generate_command().as_bytes()});
            }
            left_sent_ = steady_ns();
            ++tx_count_;
            std::this_thread::sleep_until(start + 500us);
            if (!board_->connected())
                return;
            {
                auto builder = board_->start_transmit();
                for (const auto& leg : leg_channels_)
                    if (leg.feedback_index >= 2)
                        builder.can_transmit(leg.bus, {.can_id = leg.motor.send_id(),
                            .can_data = leg.motor.generate_command().as_bytes()});
                exchange_heading(builder, gimbal_enabled);
            }
            right_sent_ = steady_ns();
            ++leg_tx_count_;
        }

        void exchange_heading(auto& builder, bool gimbal_enabled = false) {
            if (yaw_drive_) {
                auto packet = yaw_drive_->next(
                    heading_, gimbal_enabled,
                    **gimbal_feedback_fresh_ && heading_fresh(steady_ns()));
                builder.can_transmit(
                    Spec::kCans.kCan3, {.can_id = kHeadingId, .can_data = packet.as_bytes()});
                if (std::to_integer<unsigned>(packet.as_bytes()[0]) == 0x9C)
                    ++heading_request_count_;
                return;
            }
            if (!poll_heading_)
                return;
            builder.can_transmit(
                Spec::kCans.kCan3,
                {.can_id = kHeadingId,
                 .can_data = device::LkMotor::generate_status_request().as_bytes()});
            ++heading_request_count_;
        }

        // Dedicated transport test: never read effort commands or arm a motor.
        void send_disabled_probe() {
            const bool left = (leg_tx_count_ % 2) == 0;
            {
                auto builder = board_->start_transmit();
                if (left)
                    builder.can_transmit(
                        Spec::kCans.kCan0,
                        {.can_id = 0x200, .can_data = device::CanPacket8{std::uint64_t{0}}.as_bytes()});
                for (const auto& leg : leg_channels_) {
                    if ((leg.feedback_index < 2) == left)
                        builder.can_transmit(
                            leg.bus, {.can_id = leg.motor.send_id(),
                                      .can_data = leg.motor.generate_disable_command().as_bytes()});
                }
                if (!left)
                    exchange_heading(builder);
            }
            // Host submission time, not a board or CAN timestamp.
            (left ? left_sent_ : right_sent_) = steady_ns();
            ++leg_tx_count_;
            if (left)
                ++tx_count_;
        }

        static std::string resolve_ethercat_interface(std::string_view pattern) {
            if (pattern.empty() || pattern == "lo" || pattern.find_first_of("/ ") != pattern.npos)
                throw std::invalid_argument{"Invalid EtherCAT interface pattern"};

            const std::string pattern_string{pattern};
            if (pattern_string.find_first_of("*?[") == std::string::npos)
                return pattern_string;

            const std::unique_ptr<struct if_nameindex, decltype(&::if_freenameindex)> interfaces{
                ::if_nameindex(), &::if_freenameindex};
            if (!interfaces)
                throw std::runtime_error{"Failed to enumerate network interfaces"};

            std::vector<std::string> matches;
            for (auto* it = interfaces.get(); it->if_index && it->if_name; ++it) {
                if (std::string_view{it->if_name} != "lo"
                    && ::fnmatch(pattern_string.c_str(), it->if_name, 0) == 0)
                    matches.emplace_back(it->if_name);
            }
            std::ranges::sort(matches);
            if (matches.empty()) {
                throw std::runtime_error{std::format(
                    "No network interface matches EtherCAT pattern '{}'", pattern_string)};
            }
            if (matches.size() > 1) {
                std::string list;
                for (std::size_t i = 0; i < matches.size(); ++i) {
                    if (i > 0)
                        list += ", ";
                    list += matches[i];
                }
                throw std::runtime_error{std::format(
                    "Multiple network interfaces match EtherCAT pattern '{}': {}", pattern_string,
                    list)};
            }
            return matches.front();
        }

        static Eigen::Vector3d load_gyro_bias(rclcpp::Node& node) {
            const auto bias = node.get_parameter_or<std::vector<double>>(
                "chassis_imu_gyro_bias_rad_per_sec", {0.0, 0.0, 0.0});
            if (bias.size() != 3 || !std::isfinite(bias[0]) || !std::isfinite(bias[1])
                || !std::isfinite(bias[2])) {
                throw std::invalid_argument{
                    "chassis_imu_gyro_bias_rad_per_sec must be a 3-element finite vector"};
            }
            return {bias[0], bias[1], bias[2]};
        }

        void open_board() {
            board_ = std::make_unique<librmcs::board::RmcsBoardUltra>(
                librmcs::board::EthercatOptions{.interface = interface_}, *this);
        }

        void reconnect_loop(std::stop_token stop) {
            for (;;) {
                reconnect_request_.acquire();
                if (stop.stop_requested())
                    return;
                board_.reset(); // Join SDK callbacks off the executor thread.
                RCLCPP_WARN(logger_, "EtherCAT disconnected on %s", interface_.c_str());
                unsigned failures = 0;
                while (!stop.stop_requested()) {
                    try {
                        // The board clock may have restarted. Never reuse pre-loss freshness.
                        board_clock_lifter_ = {};
                        bmi088_.emplace(imu_config_);
                        for (auto& motor : motor_feedback_)
                            motor.invalidate();
                        gyro_feedback_.invalidate();
                        filtered_feedback_.invalidate();
                        accel_feedback_.invalidate();
                        heading_feedback_.invalidate();
                        remote_received_.store(false, std::memory_order_release);
                        open_board();
                        reconnects_.fetch_add(1, std::memory_order_relaxed);
                        reconnecting_.store(false, std::memory_order_release);
                        RCLCPP_INFO(logger_, "Reopened EtherCAT on %s", interface_.c_str());
                        break;
                    } catch (const std::exception& e) {
                        if (failures++ % 50 == 0)
                            RCLCPP_WARN(logger_, "EtherCAT reopen failed: %s", e.what());
                        std::this_thread::sleep_for(std::chrono::milliseconds{20});
                    }
                }
            }
        }

        void update_control_ready() {
            constexpr std::uint64_t kImuTimeout = 20'000'000;
            const auto now = steady_ns();
            // Preserve the baseline blocker mask and reserve new bits for transport and heading.
            int blockers = *connected_ ? 0 : (1 << 11);
            if (!feedback_fresh(now, *heading_feedback_.timestamp, motor_feedback_timeout_ns_))
                blockers |= 1 << 12;
            if (receive_only_ || alternating_probe_)
                blockers |= 1 << 13;
            *available_ = *connected_;
            for (std::size_t i = 0; i < motor_feedback_.size(); ++i) {
                const auto received = *motor_feedback_[i].timestamp;
                if (!received)
                    *available_ = false;
                if (!feedback_fresh(now, received, motor_feedback_timeout_ns_))
                    blockers |= 1 << i;
            }
            *fresh_ = *available_ && (blockers & 0x3f) == 0;
            // A received frame alone does not establish a usable orientation.
            if (!feedback_fresh(now, *gyro_feedback_.timestamp, kImuTimeout)
                || !feedback_fresh(now, *filtered_feedback_.timestamp, kImuTimeout))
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
            *dm_ready_ = *connected_ && (blockers & 0x0f) == 0
                      && std::ranges::all_of(enabled, std::identity{});
            *ready_blockers_ = blockers;
            *control_ready_ = blockers == 0;
        }

        void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
            if (can == Spec::kCans.kCan3) {
                can3_count_.fetch_add(1, std::memory_order_relaxed);
                if (!data.is_extended_can_id && data.can_id == kHeadingId)
                    heading_count_.fetch_add(1, std::memory_order_relaxed);
            }
            if (data.is_extended_can_id || data.is_remote_transmission) [[unlikely]]
                return;
            if (data.can_data.size() != 8)
                return;
            const auto can_id = data.can_id;

            if (can == Spec::kCans.kCan0) {
                if (can_id == chassis_left_wheel_motor_.recv_id())
                    store_motor_status(chassis_left_wheel_motor_, data.can_data, 4);
                else if (can_id == chassis_right_wheel_motor_.recv_id())
                    store_motor_status(chassis_right_wheel_motor_, data.can_data, 5);
            } else if (can == Spec::kCans.kCan1 || can == Spec::kCans.kCan2) {
                for (const auto& leg : leg_channels_) {
                    if (can == leg.bus && can_id == leg.motor.master_id()) {
                        store_motor_status(leg.motor, data.can_data, leg.feedback_index);
                        return;
                    }
                }
            } else if (can == Spec::kCans.kCan3) {
                if (can_id == kHeadingId) {
                    const bool has_angle = has_lk_angle(data.can_data);
                    if (has_angle || yaw_drive_)
                        heading_.store_status(data.can_data);
                    if (has_angle)
                        heading_feedback_.record();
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
            motor_feedback_[index].record();
        }

        void uart_receive_callback(const Spec::Uart& uart, const View::Uart& data) override {
            if (uart == Spec::kUarts.kDbus && data.uart_data.size() == 18) {
                dr16_.store_status(data.uart_data.data(), data.uart_data.size());
                remote_received_.store(true, std::memory_order_release);
            }
        }

        void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
            // Use the same sensor-to-body rotation as the attitude filter.
            const Eigen::Vector3d raw_acceleration =
                Eigen::Vector3d{
                    static_cast<double>(data.x), static_cast<double>(data.y),
                    static_cast<double>(data.z)}
                * (6.0 * 9.81 / 32767.0);
            const Eigen::Vector3d acceleration =
                imu_config_.body_to_sensor.transpose() * raw_acceleration;
            for (int i = 0; i < 3; ++i)
                acceleration_[i].store(acceleration[i], std::memory_order_relaxed);
            const auto timestamp = board_clock_lifter_.advance_timebase(data.timestamp_quarter_us);
            bmi088_->push_accelerometer_sample(data.x, data.y, data.z, timestamp);
            accel_feedback_.record();
        }

        void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
            // WheelLeg timestamps the callback before board-clock lifting and EKF validation.
            gyro_feedback_.record();
            const auto timestamp = board_clock_lifter_.lift_timestamp(data.timestamp_quarter_us);
            if (!timestamp.has_value())
                return;
            if (bmi088_->try_update_with_gyroscope_sample(data.x, data.y, data.z, *timestamp))
                filtered_feedback_.record();
        }

        // Publish a matching sequence/timestamp pair. Never wait for a callback on the 1 kHz thread.
        struct Feedback {
            OutputInterface<std::uint64_t> sequence, timestamp;
            std::mutex mutex;
            std::uint64_t count = 0, received_ns = 0;

            void bind(R4Ethercat& node, const std::string& prefix, const char* time = "steady_ns") {
                node.register_output(prefix + "sequence", sequence, std::uint64_t{0});
                node.register_output(prefix + time, timestamp, std::uint64_t{0});
            }

            void record() {
                const std::scoped_lock lock{mutex};
                ++count;
                received_ns = steady_ns();
            }

            void invalidate() {
                const std::scoped_lock lock{mutex};
                received_ns = 0;
            }

            void publish(bool connected) {
                if (!connected) {
                    *timestamp = 0;
                    return;
                }
                const std::unique_lock lock{mutex, std::try_to_lock};
                if (lock.owns_lock()) {
                    *sequence = count;
                    *timestamp = received_ns;
                }
            }
        };

        const bool receive_only_;
        const bool alternating_probe_;
        const bool staggered_;
        InputInterface<std::chrono::steady_clock::time_point> cycle_start_;
        const bool poll_heading_;
        InputInterface<double> probe_rate_;
        OutputInterface<std::uint64_t> left_tx_ns_, right_tx_ns_;
        std::uint64_t left_sent_ = 0, right_sent_ = 0;
        const int leg_divider_;
        bool skip_legs_ = false;
        unsigned last_enabled_mask_ = 0;
        const std::string interface_;
        rclcpp::Logger logger_;
        static constexpr unsigned kHeadingId = 0x141;
        Feedback heading_feedback_;
        OutputInterface<std::uint64_t> heading_requests_, can3_frames_, heading_frames_;
        std::uint64_t heading_request_count_ = 0;
        std::atomic<std::uint64_t> can3_count_{0}, heading_count_{0};
        device::DjiMotor chassis_left_wheel_motor_, chassis_right_wheel_motor_;
        device::DmMotor chassis_left_hip_motor_, chassis_right_hip_motor_;
        device::DmMotor chassis_left_knee_motor_, chassis_right_knee_motor_;
        OutputInterface<bool> control_ready_;
        OutputInterface<int> ready_blockers_;
        bool require_dm_arming_ack_ = false;
        // Wire order is LH, RH, LK, RK. Published joint order is LH, LK, RH, RK.
        struct LegChannel {
            const Spec::Can& bus;
            device::DmMotor& motor;
            std::size_t feedback_index;
        };
        const std::array<LegChannel, 4> leg_channels_{{
            {Spec::kCans.kCan1, chassis_left_hip_motor_, 0},
            {Spec::kCans.kCan1, chassis_right_hip_motor_, 2},
            {Spec::kCans.kCan2, chassis_left_knee_motor_, 1},
            {Spec::kCans.kCan2, chassis_right_knee_motor_, 3},
        }};
        std::uint64_t motor_feedback_timeout_ns_ = 20'000'000;
        std::array<Feedback, 6> motor_feedback_;
        Feedback gyro_feedback_, filtered_feedback_, accel_feedback_;
        OutputInterface<bool> available_, fresh_, dm_ready_, dr16_fresh_, connected_;
        OutputInterface<std::uint64_t> reconnect_count_, tx_sequence_, leg_tx_sequence_;
        std::uint64_t tx_count_ = 0, leg_tx_count_ = 0;

        device::LkMotor heading_;
        std::optional<GimbalDrive> yaw_drive_;
        OutputInterface<rmcs_description::Tf>* tf_ = nullptr;
        OutputInterface<bool>* gimbal_feedback_fresh_ = nullptr;
        device::Dr16 dr16_;
        std::atomic<bool> remote_received_{false};
        OutputInterface<bool> remote_fresh_;

        const device::Bmi088Ekf::Config imu_config_;
        std::optional<device::Bmi088Ekf> bmi088_;
        device::BoardClockLifter board_clock_lifter_;
        OutputInterface<Eigen::Quaterniond> imu_quaternion_;
        OutputInterface<Eigen::Vector3d> imu_angular_velocity_;
        OutputInterface<Eigen::Vector3d> imu_acceleration_;
        std::array<std::atomic<double>, 3> acceleration_{};

        std::atomic<bool> reconnecting_{false};
        std::atomic<std::uint64_t> reconnects_{0};
        std::counting_semaphore<2> reconnect_request_{0};
        std::jthread reconnect_thread_;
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
            get_component_name() + "_command", [this] {
                const bool enabled = pitch_board_ && *gimbal_remote_fresh_
                                  && *gimbal_control_enable_ && *flat_drive_active_;
                chassis_board_->command_update(enabled);
                if (pitch_board_)
                    pitch_board_->command_update(enabled, *gimbal_feedback_fresh_);
            })};
    std::unique_ptr<device::RemoteControl> remote_control_;
    InputInterface<bool> gimbal_control_enable_, flat_drive_active_, gimbal_remote_fresh_;
    OutputInterface<rmcs_description::Tf> gimbal_tf_;
    OutputInterface<bool> gimbal_feedback_fresh_;
    std::unique_ptr<PitchBoard> pitch_board_;
    std::unique_ptr<ChassisBoard> chassis_board_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::R4Ethercat, rmcs_executor::Component)
