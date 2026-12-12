#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rmcs_executor/component.hpp>

#include "r4_classical_gating.hpp"
#include "wheel_leg/joint_coordinates.hpp"

namespace rmcs_core::controller::chassis {

class R4ClassicalTorqueGate final : public rmcs_executor::Component {
public:
    R4ClassicalTorqueGate() {
        register_input("/r4_classical/flat/state", state_);
        register_input("/r4_classical/flat/engage", engage_);
        register_input("/r4_classical/flat/preparation_effort", preparation_effort_, false);
        register_input("/r4_classical/model_effort_valid", effort_valid_);
        register_input("/r4_classical/raw_effort", model_effort_);
        register_input("/r4_classical/line_b/valid", line_b_valid_, false);
        register_input("/r4_classical/line_b/effort", line_b_effort_, false);
        register_output("/r4_classical/line_b/selected", selected_, false);
        register_output("/r4_classical/flat/drive_active", active_, false);
        for (std::size_t i = 0; i < wheel_leg::kJointNames.size(); ++i)
            register_output(std::string{"/wheel_leg/"} + wheel_leg::kJointNames[i] + "/control_torque",
                            commands_[i], i < 4 ? nan : 0.);
    }

    void update() override {
        const auto state = static_cast<R4ClassicalDriveState>(*state_);
        const auto& effort = *model_effort_;
        const bool drive_active = gating_.active(state, *effort_valid_ && valid_flat_effort(effort));
        *active_ = drive_active;
        const wheel_leg::LegVector preparation =
            preparation_effort_.ready() ? *preparation_effort_ : wheel_leg::LegVector{};
        const bool preparation_active = gating_.preparing(state, preparation);
        wheel_leg::JointVector model{};
        *selected_ = false;
        if (drive_active) {
            const bool use_line_b = *engage_ == 1. && line_b_valid_.ready() && *line_b_valid_
                && line_b_effort_.ready() && valid_flat_effort(*line_b_effort_);
            *selected_ = use_line_b;
            const auto& selected = use_line_b ? *line_b_effort_ : effort;
            const auto motor = gating_.model_command(selected, *engage_, preparation);
            model = {motor[0], motor[1], motor[3], motor[4], motor[2], motor[5]};
        } else if (preparation_active) {
            std::ranges::copy(preparation, model.begin());
        }
        const auto api = wheel_leg::motor_torque(model);
        for (std::size_t i = 0; i < commands_.size(); ++i)
            *commands_[i] = drive_active || preparation_active
                || gating_.arming(state)
                ? api[i] : (i < 4 ? nan : 0.);
    }

private:
    static constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    R4ClassicalGating gating_;
    InputInterface<int> state_;
    InputInterface<double> engage_;
    InputInterface<bool> effort_valid_;
    InputInterface<std::vector<double>> model_effort_, line_b_effort_;
    InputInterface<bool> line_b_valid_;
    InputInterface<wheel_leg::LegVector> preparation_effort_;
    OutputInterface<bool> active_, selected_;
    std::array<OutputInterface<double>, 6> commands_;
};

} // namespace rmcs_core::controller::chassis

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::R4ClassicalTorqueGate, rmcs_executor::Component)
