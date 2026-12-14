#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <eigen3/Eigen/Geometry>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/chassis_mode.hpp>
#include <rmcs_msgs/keyboard.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

#include "r4_classical_drive_state.hpp"
#include "r4_vmc_kinematics.hpp"
#include "wheel_leg/joint_coordinates.hpp"

namespace rmcs_core::controller::chassis {
namespace {

constexpr double dt = .001;
constexpr double tau = 2. * std::numbers::pi;
constexpr double degree = std::numbers::pi / 180.;
constexpr double min_length_reference = .15, max_length_reference = .30;
constexpr double preparation_length_rate = .040;
constexpr double preparation_swing_rate = .40;
constexpr double preparation_torque_limit = 35.;
constexpr int spring_ramp_ticks = 5;
constexpr int preparation_ramp_ticks = 300;
constexpr std::array wheel_forward_signs{1., -1.};
constexpr int dm_enable_blockers = 0x780;

constexpr double spin_stop_rate = .15;
// u10000 trained against root height above the ground under the two wheels.
constexpr double rl_min_support_height = .17, rl_max_support_height = .40;
constexpr double rl_capture_max_forward_speed = .40;
constexpr int rl_capture_hold_ticks = 150;

struct LengthFeedback {
    void reset(double length) {
        previous = length;
        state1 = state2 = length / 4.;
    }

    double force(double reference, double length, bool spinning) {
        const double state =
            .0674552738890719 * length + 1.1429805025399 * state1 - .412801598096189 * state2;
        const double filtered = state + 2. * state1 + state2;
        const double rate = (filtered - previous) / dt;
        previous = filtered;
        state2 = state1;
        state1 = state;
        const double length_gain = spinning ? 6. : 10.;
        const double rate_gain = spinning ? 75. : 150.;
        const double rate_limit = spinning ? 6. : 1.5;
        const double force_limit = spinning ? 400. : 500.;
        const double rate_reference =
            std::clamp(length_gain * (reference - filtered), -rate_limit, rate_limit);
        return std::clamp(rate_gain * (rate_reference - rate), -force_limit, force_limit);
    }

    double previous{}, state1{}, state2{};
};

struct Side {
    r4_vmc::Leg leg;
    double endpoint_speed{}, horizontal_offset{}, swing_rate{}, carrier_rate{}, length_rate{};
};

struct Feedback {
    std::array<Side, 2> sides{};
    double pitch{}, roll_measured{}, roll_corrected{};
    double yaw{}, yaw_ref{}, yaw_rate{}, actual{}, rolling_projection{};
    std::array<double, 2> support_height{};
    bool finite{}, vmc_valid{};
};

} // namespace

class R4ClassicalChassisController final
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    R4ClassicalChassisController()
        : Node{get_component_name(), node::options()}
        , calibrated_{get_parameter_or<bool>("calibration_confirmed", false)}
        , vmc_preparation_{get_parameter_or<bool>("vmc_preparation", false)}
        , rl_handoff_{get_parameter_or<bool>("rl_handoff", false)}
        , preparation_length_target_{get_parameter_or<double>("preparation_length_target_m", .18)}
        , offsets_{calibration_array<4>("leg_encoder_offset_correction_rad", 0., -.5, .5)}
        , springs_{calibration_array<2>("spring_full_extension_m", .232, .20, .25),
                   calibration_array<2>("spring_force_scale", 1., .5, 1.5)}
        , supported_mass_{get_parameter("supported_mass_kg").as_double()}
        , wheel_radius_{get_parameter_or<double>("wheel_radius_m", .059944285079836845)}
        , roll_zero_rad_{get_parameter_or<double>("roll_zero_rad", 0.)}
        , max_forward_speed_{get_parameter_or<double>("max_forward_speed_mps", 2.)}
        , max_forward_acceleration_{get_parameter_or<double>("max_forward_acceleration_mps2", .60)} {
        if (!(max_forward_speed_ > 0. && max_forward_speed_ <= 2.)
            || !(max_forward_acceleration_ > 0. && max_forward_acceleration_ <= .60))
            throw std::invalid_argument("Invalid R4 longitudinal reference limits");
        if (!std::isfinite(roll_zero_rad_))
            throw std::invalid_argument("roll_zero_rad must be finite");
        if (!(supported_mass_ > 0. && supported_mass_ <= 100.)
            || !(wheel_radius_ > .03 && wheel_radius_ < .10))
            throw std::invalid_argument("Invalid R4 supported mass or wheel radius");

        register_input("/predefined/update_rate", rate_);
        register_input("/predefined/update_count", update_count_);
        register_input("/wheel_leg/state/position", position_);
        register_input("/wheel_leg/state/velocity", velocity_);
        register_input("/wheel_leg/state/gravity", gravity_);
        register_input("/wheel_leg/imu/quaternion", orientation_);
        register_input("/wheel_leg/imu/angular_velocity", omega_);
        register_input("/gimbal/yaw/angle", gimbal_yaw_);
        register_input("/remote/switch/left", left_);
        register_input("/remote/switch/right", right_);
        register_input("/remote/joystick/left", left_stick_);
        register_input("/remote/joystick/right", right_stick_);
        register_input("/remote/keyboard", keyboard_);
        register_input("/r4_classical/remote/enabled", enabled_);
        register_input("/r4_classical/remote/emergency_stop", stop_);
        register_input("/r4_classical/remote/forward_mps", forward_);
        register_input("/r4_classical/remote/leg_length_rate_mps", lift_);
        register_input("/r4_classical/remote/spin_rate_radps", spin_rate_, false);
        register_input("/chassis/control_mode", mode_);
        register_input("/chassis/reset_count", reset_count_);
        register_input("/wheel_leg/control_ready", ready_);
        register_input("/wheel_leg/control_ready_blockers", blockers_);
        register_input("/wheel_leg/remote_fresh", remote_fresh_);

        register_output("/r4_classical/line_b/length", line_b_length_, std::array<double, 3>{});
        register_output("/r4_classical/observation", observation_, std::vector<double>(40));
        register_output("/r4_classical/observation_valid", valid_, false);
        register_output("/r4_classical/flat/state", state_output_, static_cast<int>(state_));
        register_output("/r4_classical/flat/engage", engage_, 0.);
        register_output("/r4_classical/flat/vmc_valid", vmc_valid_, false);
        register_output("/r4_classical/flat/rl_requested", rl_requested_output_, false);
        register_output("/r4_classical/flat/rl_switch_up_tick", rl_switch_up_tick_,
                        std::numeric_limits<std::size_t>::max());
        register_output("/r4_classical/flat/rl_capture_prior_ticks", rl_capture_prior_ticks_, 0);
        register_output("/r4_classical/flat/rl_capture_settled", rl_capture_settled_, false);
        register_output("/r4_classical/flat/rl_capture_flat_mode", rl_capture_flat_mode_, false);
        register_output("/r4_classical/flat/rl_capture_movement_key", rl_capture_movement_key_, false);
        register_output("/r4_classical/flat/rl_capture_switches", rl_capture_switches_,
                        std::array<double, 2>{});
        register_output("/r4_classical/flat/rl_capture_stick_peak", rl_capture_stick_peak_,
                        std::array<double, 2>{});
        register_output("/r4_classical/flat/rl_height_fault", rl_height_fault_output_, false);
        register_output("/r4_classical/flat/rl_support_height", rl_support_height_,
                        std::vector<double>(2, std::numeric_limits<double>::quiet_NaN()));
        register_output("/r4_classical/flat/preparation_effort", preparation_effort_, wheel_leg::LegVector{});
        register_output("/r4_classical/flat/preparation_ready", preparation_ready_output_, false);
        register_output("/r4_classical/flat/swing", swing_output_, std::vector<double>(2));
        register_output("/r4_classical/flat/spin_active", spin_active_output_, false);
        register_output("/r4_classical/flat/yaw_rate_reference", yaw_rate_reference_output_, 0.);
        register_output("/r4_classical/flat/roll_measured_rad", roll_measured_output_, 0.);
        register_output("/r4_classical/flat/roll_corrected_rad", roll_corrected_output_, 0.);
        register_output("/r4_classical/flat/feedback", telemetry_, std::vector<double>(13));
    }

    void before_updating() override {
        if (!std::isfinite(preparation_length_target_)
            || preparation_length_target_ < min_length_reference
            || preparation_length_target_ > max_length_reference)
            throw std::invalid_argument("R4 VMC preparation length is outside the reference limits");
        if (*rate_ != 1000.)
            throw std::invalid_argument("R4 flat chassis requires a 1000 Hz executor");
    }

    void update() override {
        auto feedback = measure_feedback();
        const bool reset = std::exchange(last_reset_, *reset_count_) != *reset_count_;
        update_state(feedback, reset);
        update_rl_handoff(feedback);
        *valid_ = state_ == R4ClassicalDriveState::active;
        *state_output_ = static_cast<int>(state_);
        *vmc_valid_ = feedback.vmc_valid;
        *engage_ = 0.;
        if (state_ == R4ClassicalDriveState::preparing)
            update_preparation(feedback);
        else if (!*valid_)
            preparation_torque_.fill(0.);
        *preparation_effort_ = preparation_torque_;
        *preparation_ready_output_ = state_ == R4ClassicalDriveState::preparing && preparation_ready_;
        for (std::size_t side = 0; side < feedback.sides.size(); ++side)
            (*swing_output_)[side] = feedback.vmc_valid ? feedback.sides[side].leg.swing
                : std::numeric_limits<double>::quiet_NaN();
        if (*valid_) {
            update_observation(feedback);
            const int ticks = prepared_handoff_ ? 1 : 25;
            engage_ticks_ = std::min(engage_ticks_ + 1, ticks);
            *engage_ = static_cast<double>(engage_ticks_) / ticks;
        } else if (state_ == R4ClassicalDriveState::locked) {
            // Make passive odometry available for direction checks with calibration locked.
            const bool fresh = feedback.vmc_valid && (*blockers_ & ~dm_enable_blockers) == 0;
            if (fresh && locked_odometry_ready_)
                update_distance(feedback);
            else if (fresh)
                previous_wheel_ = {(*position_)[4], (*position_)[5]};
            if (fresh)
                previous_ = feedback;
            locked_odometry_ready_ = fresh;
        }
        if (!*valid_) {
            spin_active_ = false;
            spin_rate_ref_ = 0.;
        }
        *spin_active_output_ = spin_active_;
        *yaw_rate_reference_output_ = spin_rate_ref_;
        const auto& left = feedback.sides[0].leg;
        const auto& right = feedback.sides[1].leg;
        *roll_measured_output_ = feedback.roll_measured;
        *roll_corrected_output_ = feedback.roll_corrected;
        *telemetry_ = {distance_, feedback.actual, speed_ref_, position_ref_, feedback.pitch,
                       feedback.roll_measured, feedback.yaw,
                       spin_active_ ? feedback.yaw : feedback.yaw_ref, length_ref_,
                       left.length, right.length, left.pose.pin_distance, right.pose.pin_distance};
    }

private:
    template <std::size_t N>
    std::array<double, N> calibration_array(const char* name, double initial, double min, double max) {
        const auto values = get_parameter_or<std::vector<double>>(name, std::vector<double>(N, initial));
        if (values.size() != N || !std::ranges::all_of(values, [=](double value) {
                return value >= min && value <= max;
            }))
            throw std::invalid_argument(std::string{"Invalid R4 calibration parameter: "} + name);
        std::array<double, N> result{};
        std::ranges::copy(values, result.begin());
        return result;
    }

    Feedback measure_feedback() const {
        Feedback f;
        const auto& g = *gravity_;
        const auto& q = *orientation_;
        if (!g.allFinite() || !q.coeffs().allFinite() || !omega_->allFinite()
            || std::abs(q.squaredNorm() - 1.) > .01 || !std::isfinite(*gimbal_yaw_)
            || !std::ranges::all_of(*position_, [](double x) { return std::isfinite(x); })
            || !std::ranges::all_of(*velocity_, [](double x) { return std::isfinite(x); }))
            return f;

        const Eigen::Matrix3d rotation = q.normalized().toRotationMatrix();
        f.pitch = std::atan2(g.x(), -g.z());
        f.roll_measured = std::atan2(-g.y(), -g.z());
        f.roll_corrected = f.roll_measured - roll_zero_rad_;
        f.yaw = std::atan2(rotation(1, 0), rotation(0, 0));
        f.yaw_rate = omega_->z();
        f.yaw_ref = std::remainder(f.yaw + *gimbal_yaw_, tau);
        f.finite = true;
        const Eigen::Vector3d forward_body =
            rotation.transpose() * Eigen::Vector3d{std::cos(f.yaw), std::sin(f.yaw), 0.};
        const Eigen::Vector3d rolling = Eigen::Vector3d::UnitY().cross(-g);
        f.rolling_projection = rolling.stableNormalized().dot(forward_body);

        const auto& q_joint = *position_;
        const auto& dq = *velocity_;
        const auto legs = wheel_leg::continuous_legs(
            {q_joint[0] + offsets_[0], q_joint[1] + offsets_[1],
             q_joint[2] + offsets_[2], q_joint[3] + offsets_[3]}, wheel_leg::kWindingBounds);
        const Eigen::Vector3d down = rl_handoff_
            ? Eigen::Vector3d{Eigen::AngleAxisd{roll_zero_rad_, Eigen::Vector3d::UnitX()} * g.normalized()}
            : Eigen::Vector3d::Zero();
        for (std::size_t side = 0; side < f.sides.size(); ++side) {
            const auto i = 2 * side;
            auto& sample = f.sides[side];
            auto& leg = sample.leg;
            const std::array joint{legs[i], legs[i + 1]};
            if (!r4_vmc::measure(side, joint, springs_, leg, &wheel_map_))
                return f;
            if (rl_handoff_) {
                std::array<double, 3> center{};
                if (!wheel_map_.body_center(side, joint, center))
                    return f;
                // Wheel axes are parallel to body Y. Project the wheel radius onto world Z.
                const double vertical_radius =
                    wheel_radius_ * std::sqrt(std::max(0., 1. - down.y() * down.y()));
                f.support_height[side] = down.dot(Eigen::Map<const Eigen::Vector3d>{center.data()})
                    + vertical_radius;
            }

            const auto wheel = leg.pose.wheel;
            const auto endpoint_rate = dq[i] * leg.wheel_jac[0] + dq[i + 1] * leg.wheel_jac[1];
            const Eigen::Vector3d center{wheel.x, 0., wheel.z};
            sample.horizontal_offset = forward_body.dot(center);
            sample.endpoint_speed = forward_body.dot(
                Eigen::Vector3d{endpoint_rate.x, 0., endpoint_rate.z} + omega_->cross(center));
            sample.carrier_rate =
                leg.carrier_pitch_jac[0] * dq[i] + leg.carrier_pitch_jac[1] * dq[i + 1];
            sample.length_rate = leg.length_jac[0] * dq[i] + leg.length_jac[1] * dq[i + 1];
            sample.swing_rate = omega_->y() - leg.swing_jac[0] * dq[i] - leg.swing_jac[1] * dq[i + 1];

            // The encoder measures spin relative to the moving wheel carrier. Subtract
            // wheel-center motion relative to the chassis from the inferred ground speed.
            f.actual += .5 * (wheel_radius_ * f.rolling_projection
                * (wheel_forward_signs[side] * dq[4 + side] + omega_->y() + sample.carrier_rate)
                - sample.endpoint_speed);
        }
        f.vmc_valid = true;
        return f;
    }

    void update_state(const Feedback& f, bool reset) {
        using enum R4ClassicalDriveState;
        using rmcs_msgs::ChassisMode;
        using rmcs_msgs::Switch;
        const auto left = *left_, right = *right_;
        const bool middle = left == Switch::MIDDLE && right == Switch::MIDDLE;
        const bool run_position = middle || (rl_handoff_ && state_ == active
            && left == Switch::MIDDLE && right == Switch::UP);
        const bool down = left == Switch::DOWN && right == Switch::DOWN;
        const bool switch_transition = (left == Switch::DOWN && right == Switch::MIDDLE)
                                    || (right == Switch::DOWN && left == Switch::MIDDLE);
        const bool prepare_requested = vmc_preparation_ && left == Switch::MIDDLE && right == Switch::DOWN;
        const bool preparing_now = state_ == preparing;
        const bool in_preparation = preparing_now || state_ == preparation_arming;
        const bool neutral = left_stick_->allFinite() && right_stick_->allFinite()
                          && left_stick_->cwiseAbs().maxCoeff() <= .05
                          && right_stick_->cwiseAbs().maxCoeff() <= .05
                          && !keyboard_->w && !keyboard_->s && !keyboard_->a && !keyboard_->d;
        const bool upright = f.finite && std::abs(f.pitch) <= 45. * degree
                           && std::abs(f.roll_corrected) <= 45. * degree;
        const bool flat = *mode_ == ChassisMode::AUTO || *mode_ == ChassisMode::STEP_DOWN;
        const bool spinning = state_ == active && *mode_ == ChassisMode::SPIN_FAST
            && spin_rate_.ready() && std::isfinite(*spin_rate_);

        const double capture_pitch_limit = preparing_now ? 30. * degree : 10. * degree;
        const bool capture_pose = neutral && std::abs(f.pitch) <= capture_pitch_limit
            && std::abs(f.roll_corrected) <= 10. * degree && omega_->norm() <= .5 && std::abs(f.actual) <= .15;
        const bool feedback_ok = f.vmc_valid && (*blockers_ & ~dm_enable_blockers) == 0;
        if (!calibrated_) {
            state_ = locked;
        } else if (!*remote_fresh_) {
            state_ = fault;
        } else if (down) {
            state_ = standby;
            preparation_ready_ = prepared_handoff_ = false;
        } else if (prepare_requested && (state_ == standby || in_preparation)) {
            if (reset || !neutral || !flat || !feedback_ok || std::abs(f.roll_corrected) > 20. * degree
                || !std::ranges::all_of(velocity_->begin(), velocity_->begin() + 4,
                                       [](double speed) { return std::abs(speed) <= 12.; })) {
                state_ = fault;
            } else if (preparing_now) {
                if (!*ready_ || *blockers_ != 0)
                    state_ = fault;
            } else {
                if (state_ == standby)
                    arming_ticks_ = 0;
                if (++arming_ticks_ > 150) {
                    state_ = fault;
                } else if (*ready_ && *blockers_ == 0) {
                    for (std::size_t side = 0; side < f.sides.size(); ++side) {
                        preparation_length_ref_[side] = std::max(
                            f.sides[side].leg.length, min_length_reference);
                        preparation_swing_ref_[side] = f.sides[side].leg.swing;
                    }
                    preparation_ticks_ = preparation_settled_ticks_ = 0;
                    preparation_ready_ = false;
                    state_ = preparing;
                } else {
                    state_ = preparation_arming;
                }
            }
        } else if (state_ == standby && switch_transition) {
            return;
        } else if (reset || !run_position || !*enabled_ || *stop_ || !(flat || spinning) || !upright || !f.vmc_valid
                   || (*blockers_ & ~dm_enable_blockers) != 0
                   || !left_stick_->allFinite() || !right_stick_->allFinite()
                   || !std::isfinite(*forward_) || !std::isfinite(*lift_)) {
            state_ = fault;
        } else if (state_ == active) {
            if (!*ready_ || *blockers_ != 0)
                state_ = fault;
        } else if (in_preparation) {
            // The preparation target is informational. The operator requests capture with the switch.
            if (preparing_now && capture_pose && capture_swing_ok(f, false)
                && *ready_ && *blockers_ == 0) {
                activate(f, true);
            } else {
                state_ = fault;
            }
        } else if (state_ == standby || state_ == arming) {
            if (state_ == standby)
                arming_ticks_ = 0;
            const bool capture_ok = capture_pose && capture_swing_ok(f, vmc_preparation_);
            if (!capture_ok || ++arming_ticks_ > 150) {
                state_ = fault;
            } else if (*ready_ && *blockers_ == 0) {
                activate(f, false);
            } else {
                state_ = arming;
            }
        }
    }

    void update_rl_handoff(const Feedback& f) {
        if (!rl_handoff_)
            return;
        using rmcs_msgs::Switch;
        const bool dual_middle = *left_ == Switch::MIDDLE && *right_ == Switch::MIDDLE;
        const bool was_dual_middle = std::exchange(last_dual_middle_, dual_middle);
        const bool left_middle_right_up = *left_ == Switch::MIDDLE && *right_ == Switch::UP;
        const bool fresh_right_up = *remote_fresh_ && left_middle_right_up;
        const bool entered_right_up =
            !std::exchange(last_left_middle_right_up_, fresh_right_up) && fresh_right_up;
        if (entered_right_up)
            *rl_switch_up_tick_ = *update_count_;
        const bool request_edge = was_dual_middle && left_middle_right_up;
        const bool height_ok = f.vmc_valid && std::ranges::all_of(
            f.support_height, [](double height) {
                return std::isfinite(height) && height >= rl_min_support_height
                    && height <= rl_max_support_height;
            });
        for (std::size_t side = 0; side < f.support_height.size(); ++side)
            (*rl_support_height_)[side] =
                f.vmc_valid ? f.support_height[side] : std::numeric_limits<double>::quiet_NaN();
        using enum R4ClassicalDriveState;
        if (state_ == standby) {
            rl_requested_ = false;
            *rl_height_fault_output_ = false;
        }
        const bool in_flat_mode = *mode_ == rmcs_msgs::ChassisMode::AUTO
            || *mode_ == rmcs_msgs::ChassisMode::STEP_DOWN;
        const bool active_flat = state_ == active && in_flat_mode;
        const std::array stick_peak{left_stick_->cwiseAbs().maxCoeff(),
                                    right_stick_->cwiseAbs().maxCoeff()};
        const bool movement_key = keyboard_->w || keyboard_->s || keyboard_->a || keyboard_->d;
        const bool settled = active_flat && height_ok && stick_peak[0] <= .05
            && stick_peak[1] <= .05 && !movement_key
            && std::abs(f.pitch) <= 10. * degree && std::abs(f.roll_corrected) <= 10. * degree
            && std::abs(f.actual) <= rl_capture_max_forward_speed && omega_->norm() <= .5;
        *rl_capture_prior_ticks_ = rl_settled_ticks_;
        *rl_capture_settled_ = settled;
        *rl_capture_flat_mode_ = in_flat_mode;
        *rl_capture_movement_key_ = movement_key;
        *rl_capture_switches_ = {static_cast<double>(*left_), static_cast<double>(*right_)};
        *rl_capture_stick_peak_ = stick_peak;
        if (request_edge && settled && rl_settled_ticks_ == rl_capture_hold_ticks)
            rl_requested_ = true;
        rl_settled_ticks_ = dual_middle && settled
            ? std::min(rl_settled_ticks_ + 1, rl_capture_hold_ticks) : 0;

        if (rl_requested_ && (!active_flat || !height_ok)) {
            *rl_height_fault_output_ = !height_ok;
            state_ = fault;
            rl_requested_ = false;
        }
        *rl_requested_output_ = rl_requested_;
    }

    void activate(const Feedback& f, bool prepared) {
        state_ = R4ClassicalDriveState::active;
        prepared_handoff_ = prepared;
        engage_ticks_ = 0;
        distance_ = speed_ref_ = position_ref_ = 0.;
        const double length = mean_length(f);
        length_ref_ = std::clamp(length, min_length_reference, max_length_reference);
        length_feedback_.reset(length);
        previous_ = f;
        previous_wheel_ = {(*position_)[4], (*position_)[5]};
    }

    static bool capture_swing_ok(const Feedback& f, bool require_compact_pose) {
        const double swing_limit = (require_compact_pose ? 15. : 80.) * degree;
        return std::ranges::all_of(f.sides, [&](const Side& side) {
            return std::abs(side.leg.swing) <= swing_limit
                && (!require_compact_pose || side.leg.length <= .315);
        });
    }

    bool preparation_pose(const Feedback& f) const {
        return std::ranges::all_of(f.sides, [this](const Side& side) {
            return std::abs(side.leg.length - preparation_length_target_) <= .015
                && std::abs(side.leg.swing) <= 10. * degree;
        });
    }

    void update_preparation(const Feedback& f) {
        preparation_ticks_ = std::min(preparation_ticks_ + 1, preparation_ramp_ticks);
        const double engage = static_cast<double>(preparation_ticks_) / preparation_ramp_ticks;
        // Counter the gas spring before it can push a nearly extended leg past the map boundary.
        const double spring_engage = static_cast<double>(std::min(preparation_ticks_, spring_ramp_ticks))
            / spring_ramp_ticks;
        const auto& dq = *velocity_;
        bool settled = preparation_pose(f) && std::abs(f.pitch) <= 10. * degree
            && std::abs(f.roll_corrected) <= 10. * degree && std::abs(f.actual) <= .15 && omega_->norm() <= .5;
        for (std::size_t side = 0; side < f.sides.size(); ++side) {
            const auto& leg = f.sides[side].leg;
            const std::size_t i = 2 * side;
            auto& length = preparation_length_ref_[side];
            auto& swing = preparation_swing_ref_[side];
            length += std::clamp(preparation_length_target_ - length, -dt * preparation_length_rate,
                                 dt * preparation_length_rate);
            swing += std::clamp(-swing, -dt * preparation_swing_rate, dt * preparation_swing_rate);
            const double length_rate = leg.length_jac[0] * dq[i] + leg.length_jac[1] * dq[i + 1];
            const double swing_rate = leg.swing_jac[0] * dq[i] + leg.swing_jac[1] * dq[i + 1];
            const double radial = 5000. * (length - leg.length) - 128. * length_rate;
            const double angular = 75. * (swing - leg.swing) - 3. * swing_rate;
            for (std::size_t j = 0; j < 2; ++j) {
                // The length reference starts at the measured pose and is rate limited.
                const double radial_torque = leg.spring_torque[j] + leg.length_jac[j] * radial;
                const double swing_torque = leg.swing_jac[j] * angular;
                const double limited_radial = std::clamp(
                    radial_torque, -preparation_torque_limit, preparation_torque_limit);
                preparation_torque_[i + j] = std::clamp(
                    spring_engage * limited_radial + engage * swing_torque,
                    -preparation_torque_limit, preparation_torque_limit);
            }
            settled = settled && std::abs(length - preparation_length_target_) <= .001 && std::abs(swing) <= degree
                && std::abs(length_rate) <= .04 && std::abs(swing_rate) <= .25;
        }
        preparation_settled_ticks_ = settled ? std::min(preparation_settled_ticks_ + 1, 100) : 0;
        preparation_ready_ = preparation_settled_ticks_ == 100;
    }

    static double mean_length(const Feedback& f) {
        return std::midpoint(f.sides[0].leg.length, f.sides[1].leg.length);
    }

    void update_distance(const Feedback& f) {
        for (std::size_t side = 0; side < f.sides.size(); ++side) {
            const auto& measured = f.sides[side];
            const auto& prior = previous_.sides[side];
            const double wheel = (*position_)[side + 4];
            const double roll = wheel_forward_signs[side] * std::remainder(wheel - previous_wheel_[side], tau)
                + std::remainder(f.pitch - previous_.pitch
                    + measured.leg.pose.carrier_pitch - prior.leg.pose.carrier_pitch, tau);
            distance_ += .5 * (wheel_radius_ * std::midpoint(f.rolling_projection, previous_.rolling_projection)
                * roll - (measured.horizontal_offset - prior.horizontal_offset));
            previous_wheel_[side] = wheel;
        }
    }

    void update_observation(const Feedback& f) {
        auto& obs = *observation_;
        update_distance(f);
        const bool spin_requested = *mode_ == rmcs_msgs::ChassisMode::SPIN_FAST;
        const double spin_target = spin_requested ? *spin_rate_ : 0.;
        spin_rate_ref_ = std::lerp(spin_rate_ref_, spin_target, spin_requested ? .001 : .002);
        // Keep the spin schedule during braking, until both the command and chassis turn slowly.
        spin_active_ = spin_requested || (spin_active_
            && (std::abs(spin_rate_ref_) > spin_stop_rate || std::abs(f.yaw_rate) > spin_stop_rate));
        if (!spin_active_)
            spin_rate_ref_ = 0.;
        const double target_speed = spin_active_ ? 0. :
            std::clamp(*forward_, -max_forward_speed_, max_forward_speed_);
        const double new_speed = speed_ref_ + std::clamp(
            target_speed - speed_ref_, -max_forward_acceleration_ * dt, max_forward_acceleration_ * dt);
        position_ref_ += std::midpoint(speed_ref_, new_speed) * dt;
        if (spin_active_)
            position_ref_ = std::clamp(position_ref_, distance_ - .25, distance_ + .25);
        speed_ref_ = new_speed;
        length_ref_ = std::clamp(length_ref_ + std::clamp(*lift_, -.04, .04) * dt,
                                 min_length_reference, max_length_reference);
        *line_b_length_ = {length_ref_, f.sides[0].length_rate, f.sides[1].length_rate};
        const double radial = length_feedback_.force(length_ref_, mean_length(f), spin_active_);
        const double roll_force = spin_active_
            ? std::clamp(1600. * f.roll_corrected, -80., 80.) + std::clamp(12. * omega_->x(), -50., 50.)
            : 500. * f.roll_corrected + 30. * omega_->x();
        const double yaw_error = spin_active_ ? 0. : std::remainder(f.yaw - f.yaw_ref, tau);
        obs[0] = distance_ - position_ref_;
        obs[1] = f.actual - speed_ref_;
        obs[2] = std::clamp(yaw_error, -1.5, 1.5);
        obs[3] = f.yaw_rate - spin_rate_ref_;
        obs[8] = f.pitch;
        obs[9] = omega_->y();
        for (std::size_t side = 0; side < f.sides.size(); ++side) {
            const auto& measured = f.sides[side];
            const auto& leg = measured.leg;
            const auto wheel = leg.pose.wheel;
            obs[4 + side * 2] = f.pitch - leg.swing;
            obs[5 + side * 2] = measured.swing_rate;
            obs[10 + side] = leg.length;
            obs[12 + side * 4] = leg.wheel_jac[0].x;
            obs[13 + side * 4] = leg.wheel_jac[1].x;
            obs[14 + side * 4] = leg.wheel_jac[0].z;
            obs[15 + side * 4] = leg.wheel_jac[1].z;
            obs[20 + side * 2] = wheel.x;
            obs[21 + side * 2] = wheel.z;
            obs[24 + side] = radial + supported_mass_ * .5 * 9.81
                * (wheel.x * gravity_->x() + wheel.z * gravity_->z()) / leg.length
                - wheel_forward_signs[side] * roll_force;
            std::ranges::copy(leg.spring_torque, obs.begin() + 27 + side * 2);
        }
        const double split_error = obs[6] - obs[4];
        double split_rate = obs[5] - obs[7];
        if (std::abs(split_rate) <= std::numeric_limits<double>::epsilon()) {
            const double last_split = previous_.sides[0].leg.swing - previous_.sides[1].leg.swing;
            split_rate = (split_error - last_split) / dt;
        }
        obs[26] = std::clamp(360. * split_error + .005 * split_rate, -10., 10.);
        previous_ = f;
        // The effort model ABI uses schedule 2 for spin and 0 for normal control.
        obs[33] = spin_active_ ? 2. : 0.;
        obs[39] = 1.;
    }

    const bool calibrated_, vmc_preparation_, rl_handoff_;
    const double preparation_length_target_;
    bool last_dual_middle_{}, last_left_middle_right_up_{}, rl_requested_{};
    int rl_settled_ticks_{};
    const std::array<double, 4> offsets_;
    const r4_vmc::Calibration springs_;
    const r4_vmc::WheelMap wheel_map_;
    const double supported_mass_, wheel_radius_, roll_zero_rad_, max_forward_speed_, max_forward_acceleration_;
    R4ClassicalDriveState state_ = R4ClassicalDriveState::locked;
    int arming_ticks_{}, engage_ticks_{}, preparation_ticks_{}, preparation_settled_ticks_{};
    bool preparation_ready_ = false, prepared_handoff_ = false;
    std::array<double, 2> preparation_length_ref_{}, preparation_swing_ref_{};
    wheel_leg::LegVector preparation_torque_{};
    bool locked_odometry_ready_ = false, spin_active_ = false;
    std::size_t last_reset_{};
    double distance_{}, position_ref_{}, speed_ref_{}, length_ref_{}, spin_rate_ref_{};
    Feedback previous_;
    std::array<double, 2> previous_wheel_{};
    LengthFeedback length_feedback_;
    InputInterface<double> rate_, gimbal_yaw_, forward_, lift_, spin_rate_;
    InputInterface<wheel_leg::JointVector> position_, velocity_;
    InputInterface<Eigen::Vector3d> gravity_, omega_;
    InputInterface<Eigen::Quaterniond> orientation_;
    InputInterface<rmcs_msgs::Switch> left_, right_;
    InputInterface<Eigen::Vector2d> left_stick_, right_stick_;
    InputInterface<rmcs_msgs::Keyboard> keyboard_;
    InputInterface<rmcs_msgs::ChassisMode> mode_;
    InputInterface<bool> enabled_, stop_, ready_, remote_fresh_;
    InputInterface<int> blockers_;
    InputInterface<std::size_t> reset_count_, update_count_;
    OutputInterface<int> state_output_;
    OutputInterface<double> engage_;
    OutputInterface<bool> valid_, vmc_valid_, preparation_ready_output_, spin_active_output_;
    OutputInterface<bool> rl_requested_output_, rl_height_fault_output_;
    OutputInterface<std::size_t> rl_switch_up_tick_;
    OutputInterface<int> rl_capture_prior_ticks_;
    OutputInterface<bool> rl_capture_settled_, rl_capture_flat_mode_, rl_capture_movement_key_;
    OutputInterface<std::array<double, 2>> rl_capture_switches_, rl_capture_stick_peak_;
    OutputInterface<std::vector<double>> rl_support_height_;
    OutputInterface<double> yaw_rate_reference_output_, roll_measured_output_, roll_corrected_output_;
    OutputInterface<wheel_leg::LegVector> preparation_effort_;
    OutputInterface<std::vector<double>> swing_output_;
    OutputInterface<std::array<double, 3>> line_b_length_;
    OutputInterface<std::vector<double>> observation_, telemetry_;
};

} // namespace rmcs_core::controller::chassis

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::R4ClassicalChassisController, rmcs_executor::Component)
