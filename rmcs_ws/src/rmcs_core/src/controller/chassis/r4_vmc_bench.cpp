#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <eigen3/Eigen/Core>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

#include "r4_vmc_bench.hpp"
#include "wheel_leg/joint_coordinates.hpp"

namespace rmcs_core::controller::chassis {

class R4VmcBench final
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    R4VmcBench()
        : Node{get_component_name(), node::options()}
        , offset_{parameter<4>("leg_encoder_offset_correction_rad", 0., -.5, .5)}
        , controller_{
              {parameter<2>("spring_full_extension_m", .232, .20, .25),
               parameter<2>("spring_force_scale", 1., .5, 1.5)},
              get_parameter_or<bool>("calibration_confirmed", false)} {
        for (std::size_t i = 0; i < wheel_leg::kJointNames.size(); ++i) {
            const auto name = std::string{wheel_leg::kJointNames[i]};
            const auto path = "/wheel_leg/" + name;
            if (i < 4) {
                register_input(path + "/angle", angle_[i]);
                register_input(path + "/velocity", velocity_[i]);
                register_output("/r4_vmc/feedback/" + name + "/angle_rad", model_angle_[i], kNan);
                register_output("/r4_vmc/feedback/" + name + "/spring_torque_nm",
                                spring_torque_[i], kNan);
            }
            register_output(path + "/control_torque", command_[i], i < 4 ? kNan : 0.);
        }
        register_input("/remote/joystick/right", right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/wheel_leg/control_ready_blockers", blockers_);
        register_input("/wheel_leg/remote_fresh", remote_fresh_);
        register_input("/predefined/update_rate", rate_);
        register_output("/r4_vmc/state", state_, 0.);
        register_output("/r4_vmc/pose_valid", pose_valid_, 0.);
        register_output("/r4_vmc/clipped", clipped_, 0.);
        register_output("/chassis/control_enable", gimbal_enable_, false);
        for (std::size_t side = 0; side < 2; ++side) {
            const auto prefix = std::string{side == 0 ? "/r4_vmc/left/" : "/r4_vmc/right/"};
            register_output(prefix + "length_m", length_[side], kNan);
            register_output(prefix + "swing_rad", swing_[side], kNan);
            register_output(prefix + "length_ref_m", length_ref_[side], kNan);
            register_output(prefix + "swing_ref_rad", swing_ref_[side], kNan);
            register_output(prefix + "spring_force_n", spring_force_[side], kNan);
        }
    }

    void before_updating() override {
        if (*rate_ != 1. / r4_vmc::kDt)
            throw std::invalid_argument("R4VmcBench requires a 1000 Hz executor");
    }

    void update() override {
        wheel_leg::JointVector angle{}, velocity{}, torque{};
        for (std::size_t i = 0; i < angle_.size(); ++i) {
            angle[i] = *angle_[i];
            velocity[i] = *velocity_[i];
        }
        const auto q = wheel_leg::model_position(angle);
        const auto dq = wheel_leg::model_velocity(velocity);
        const auto position = wheel_leg::continuous_legs(
            {q[0] + offset_[0], q[1] + offset_[1], q[2] + offset_[2], q[3] + offset_[3]},
            wheel_leg::kWindingBounds);
        // WheelLeg assigns bits 0–5 to encoder freshness and bits 7–10 to DM enable status.
        // The fixed-body controller has no IMU dependency.
        constexpr int encoder_mask = 0x3f;
        constexpr int drive_mask = 0x780;
        const bool fresh = *blockers_ >= 0 && (*blockers_ & encoder_mask) == 0;
        const auto result = controller_.update({
            position, {dq[0], dq[1], dq[2], dq[3]},
            static_cast<r4_vmc::Switch>(*switch_left_), static_cast<r4_vmc::Switch>(*switch_right_),
            -right_->y(), right_->x(), fresh, (*blockers_ & drive_mask) == 0, *remote_fresh_,
        });
        std::copy(result.torque.begin(), result.torque.end(), torque.begin());
        const auto motor_torque = wheel_leg::motor_torque(torque);
        *state_ = static_cast<double>(result.state);
        *pose_valid_ = fresh && result.pose_valid;
        *clipped_ = result.clipped;
        for (std::size_t i = 0; i < angle_.size(); ++i) {
            *command_[i] = result.request_drive ? motor_torque[i] : kNan;
            *model_angle_[i] = fresh ? position[i] : kNan;
            *spring_torque_[i] = *pose_valid_ ? result.measured[i / 2].spring_torque[i % 2] : kNan;
        }
        for (std::size_t side = 0; side < 2; ++side) {
            *length_[side] = *pose_valid_ ? result.measured[side].length : kNan;
            *swing_[side] = *pose_valid_ ? result.measured[side].swing : kNan;
            *spring_force_[side] = *pose_valid_ ? result.measured[side].spring_force : kNan;
            *length_ref_[side] = *pose_valid_ ? result.length_ref[side] : kNan;
            *swing_ref_[side] = *pose_valid_ ? result.swing_ref[side] : kNan;
        }
    }

private:
    template <std::size_t N>
    std::array<double, N> parameter(const char* name, double initial, double low, double high) {
        const auto values = get_parameter_or<std::vector<double>>(name, std::vector<double>(N, initial));
        if (values.size() != N || !std::ranges::all_of(values, [=](double value) {
                return std::isfinite(value) && value >= low && value <= high;
            }))
            throw std::invalid_argument(std::string{"Invalid R4 VMC parameter "} + name);
        std::array<double, N> result{};
        std::copy(values.begin(), values.end(), result.begin());
        return result;
    }

    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    InputInterface<Eigen::Vector2d> right_;
    InputInterface<rmcs_msgs::Switch> switch_left_, switch_right_;
    InputInterface<int> blockers_;
    InputInterface<bool> remote_fresh_;
    InputInterface<double> rate_;
    std::array<InputInterface<double>, 4> angle_, velocity_;
    std::array<OutputInterface<double>, 6> command_;
    std::array<OutputInterface<double>, 4> model_angle_, spring_torque_;
    std::array<OutputInterface<double>, 2> length_, swing_, length_ref_, swing_ref_, spring_force_;
    OutputInterface<double> state_, pose_valid_, clipped_;
    OutputInterface<bool> gimbal_enable_;
    std::array<double, 4> offset_;
    r4_vmc::Controller controller_;
};

} // namespace rmcs_core::controller::chassis

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::chassis::R4VmcBench, rmcs_executor::Component)
