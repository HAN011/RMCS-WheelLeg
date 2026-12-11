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
        register_input("/r4_classical/flat/rl_requested", rl_requested_, false);
        register_input("/wheel_leg/rl/action_applied", rl_action_applied_, false);
        register_input("/wheel_leg/rl/healthy", rl_healthy_, false);
        register_output("/r4_classical/flat/drive_active", active_, false);
        register_output("/r4_classical/flat/rl_blend", rl_blend_output_, 0.);
        register_output("/r4_classical/flat/rl_output_fault", rl_output_fault_, false);
        for (std::size_t i = 0; i < wheel_leg::kJointNames.size(); ++i) {
            const std::string name{wheel_leg::kJointNames[i]};
            register_input("/wheel_leg/rl/effort/" + name, rl_effort_[i], false);
            register_output("/wheel_leg/" + name + "/control_torque", commands_[i], i < 4 ? nan : 0.);
        }
    }

    void update() override {
        using enum R4ClassicalDriveState;
        const auto state = static_cast<R4ClassicalDriveState>(*state_);
        if (state == standby) {
            inference_fault_ = false;
            rl_wait_ticks_ = rl_blend_ticks_ = 0;
            *rl_output_fault_ = false;
        }
        wheel_leg::JointVector rl_api{};
        *rl_blend_output_ = 0.;
        if (state == active)
            update_rl(rl_api);
        const auto& effort = *model_effort_;
        if (state == active && rl_blend_ticks_ < kBlendTicks && (!*effort_valid_ || effort.size() != commands_.size()
            || !std::ranges::all_of(effort, [](double x) { return std::isfinite(x); })))
            inference_fault_ = true;

        const bool drive_active = state == active && !inference_fault_ && !*rl_output_fault_;
        *active_ = drive_active;
        const wheel_leg::LegVector preparation =
            preparation_effort_.ready() ? *preparation_effort_ : wheel_leg::LegVector{};
        const bool preparation_active = state == preparing
            && std::ranges::all_of(preparation, [](double torque) { return std::isfinite(torque); });
        wheel_leg::JointVector model{};
        if (drive_active && rl_blend_ticks_ < kBlendTicks) {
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
        auto api = wheel_leg::motor_torque(model);
        if (drive_active && rl_blend_ticks_ != 0) {
            const double blend = static_cast<double>(rl_blend_ticks_) / kBlendTicks;
            *rl_blend_output_ = blend;
            for (std::size_t i = 0; i < api.size(); ++i)
                api[i] = std::lerp(api[i], rl_api[i], blend);
        }
        for (std::size_t i = 0; i < commands_.size(); ++i)
            *commands_[i] = drive_active || preparation_active
                || ((state == arming || state == preparation_arming) && !inference_fault_ && !*rl_output_fault_)
                ? api[i] : (i < 4 ? nan : 0.);
    }

private:
    static constexpr int kBlendTicks = 100, kFirstActionTimeoutTicks = 200;

    void update_rl(wheel_leg::JointVector& effort) {
        if (!rl_requested_.ready() || !*rl_requested_) {
            if (rl_wait_ticks_ != 0 || rl_blend_ticks_ != 0)
                *rl_output_fault_ = true;
            return;
        }
        if (*rl_output_fault_)
            return;
        const bool action_ready = rl_action_applied_.ready() && *rl_action_applied_
            && std::ranges::all_of(rl_effort_, [](const auto& input) {
                   return input.ready() && std::isfinite(*input);
               });
        if (!rl_healthy_.ready() || !*rl_healthy_
            || (!action_ready && (rl_blend_ticks_ != 0 || ++rl_wait_ticks_ >= kFirstActionTimeoutTicks))) {
            *rl_output_fault_ = true;
            return;
        }
        if (action_ready) {
            for (std::size_t i = 0; i < effort.size(); ++i)
                effort[i] = *rl_effort_[i];
            rl_blend_ticks_ = std::min(rl_blend_ticks_ + 1, kBlendTicks);
        }
    }

    static constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    bool inference_fault_{};
    int rl_wait_ticks_{}, rl_blend_ticks_{};
    InputInterface<bool> rl_requested_, rl_action_applied_, rl_healthy_;
    std::array<InputInterface<double>, 6> rl_effort_;
    OutputInterface<double> rl_blend_output_;
    OutputInterface<bool> rl_output_fault_;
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
