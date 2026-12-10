#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rmcs_executor/component.hpp>

#include "r4_classical_drive_state.hpp"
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
        register_output("/r4_classical/flat/drive_active", active_, false);
        for (std::size_t i = 0; i < wheel_leg::kJointNames.size(); ++i)
            register_output(std::string{"/wheel_leg/"} + wheel_leg::kJointNames[i] + "/control_torque",
                            commands_[i], i < 4 ? nan : 0.);
    }

    void update() override {
        using enum R4ClassicalDriveState;
        const auto state = static_cast<R4ClassicalDriveState>(*state_);
        if (state == standby)
            inference_fault_ = false;
        const auto& effort = *model_effort_;
        if (state == active && (!*effort_valid_ || effort.size() != commands_.size()
            || !std::ranges::all_of(effort, [](double x) { return std::isfinite(x); })))
            inference_fault_ = true;

        const bool drive_active = state == active && !inference_fault_;
        *active_ = drive_active;
        const wheel_leg::LegVector preparation =
            preparation_effort_.ready() ? *preparation_effort_ : wheel_leg::LegVector{};
        const bool preparation_active = state == preparing
            && std::ranges::all_of(preparation, [](double torque) { return std::isfinite(torque); });
        wheel_leg::JointVector model{};
        if (drive_active) {
            // Raw effort is in actuator order (LH, LK, LW, RH, RK, RW).
            model = {effort[0], effort[1], effort[3], effort[4], effort[2], effort[5]};
            for (std::size_t i = 0; i < model.size(); ++i) {
                const double limit = i < 4 ? 30. : 4.5;
                model[i] = *engage_ * std::clamp(model[i], -limit, limit);
            }
            for (std::size_t i = 0; i < preparation.size(); ++i)
                model[i] += (1. - *engage_) * preparation[i];
        } else if (preparation_active) {
            std::ranges::copy(preparation, model.begin());
        }
        const auto api = wheel_leg::motor_torque(model);
        for (std::size_t i = 0; i < commands_.size(); ++i)
            *commands_[i] = drive_active || preparation_active
                || ((state == arming || state == preparation_arming) && !inference_fault_)
                ? api[i] : (i < 4 ? nan : 0.);
    }

private:
    static constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    bool inference_fault_{};
    InputInterface<int> state_;
    InputInterface<double> engage_;
    InputInterface<bool> effort_valid_;
    InputInterface<std::vector<double>> model_effort_;
    InputInterface<wheel_leg::LegVector> preparation_effort_;
    OutputInterface<bool> active_;
    std::array<OutputInterface<double>, 6> commands_;
};

} // namespace rmcs_core::controller::chassis

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::R4ClassicalTorqueGate, rmcs_executor::Component)
