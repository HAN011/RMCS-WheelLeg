#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rmcs_executor/component.hpp>

#include "controller/chassis/r4_classical_gating.hpp"
#include "native.hpp"

namespace rmcs_core::controller::chassis {

class R4LineBMpc final : public rmcs_executor::Component {
public:
    R4LineBMpc() {
        register_input("/predefined/update_rate", rate_);
        register_input("/r4_classical/observation", observation_);
        register_input("/r4_classical/flat/spin_active", spin_);
        register_input("/r4_classical/observation_valid", observation_valid_);
        register_input("/r4_classical/flat/state", state_);
        register_input("/r4_classical/raw_effort", baseline_);
        register_input("/r4_classical/model_effort_valid", baseline_valid_);
        register_input("/r4_classical/flat/engage", engage_);
        register_input("/r4_classical/line_b/length", length_);
        register_output("/r4_classical/line_b/effort", effort_, std::vector<double>(6));
        register_output("/r4_classical/line_b/attempted", attempted_, false);
        register_output("/r4_classical/line_b/duration_us", duration_, 0.);
        register_output("/r4_classical/line_b/valid", valid_, false);
    }

    void before_updating() override {
        if (*rate_ != 1000.)
            throw std::invalid_argument("R4LineBMpc requires a 1 kHz executor");
    }

    void update() override {
        *valid_ = *attempted_ = false;
        *duration_ = 0.;
        std::ranges::fill(*effort_, 0.);
        const auto drive_state = static_cast<R4ClassicalDriveState>(*state_);
        const auto& baseline = *baseline_;
        if (!gating_.active(drive_state, *observation_valid_ && *baseline_valid_ && valid_flat_effort(baseline))) {
            grid_ = -1;
            return;
        }

        // R10 owns spin/braking. A completed handoff no longer needs a classical solve.
        if (*engage_ == 1. && !*spin_ && !rl_controls_) {
            *attempted_ = true;
            const auto start = std::chrono::steady_clock::now();
            r4_line_b::MotorTorque motor{};
            *valid_ = candidate(motor);
            *duration_ = std::chrono::duration<double, std::micro>(
                std::chrono::steady_clock::now() - start).count();
            if (*valid_)
                std::ranges::copy(motor, effort_->begin());
        }
        if (!*valid_)
            grid_ = -1;  // Reset the QP warm start; retain the command history on fallback.
    }

private:
    class AppliedCommand final : public rmcs_executor::Component {
    public:
        explicit AppliedCommand(R4LineBMpc& mpc) : mpc_(mpc) {
            register_input("/r4_classical/line_b/applied", applied_);
            register_input("/r4_classical/flat/rl_blend", rl_blend_);
        }

        void update() override {
            mpc_.rl_controls_ = *rl_blend_ == 1.;
            // Use the command that passed the gate, including any RL blend.
            if (applied_->has_value() && !mpc_.rl_controls_)
                mpc_.transport_.record(**applied_);
            else {
                mpc_.transport_ = {};
                mpc_.grid_ = -1;
            }
        }

    private:
        R4LineBMpc& mpc_;
        InputInterface<std::optional<r4_line_b::MotorTorque>> applied_;
        InputInterface<double> rl_blend_;
    };

    bool candidate(r4_line_b::MotorTorque& motor) {
        const auto& obs = *observation_;
        if (obs.size() != 40 || !std::ranges::all_of(obs, [](double x) { return std::isfinite(x); }))
            return false;
        const double reference = (*length_)[0];
        const r4_line_b::State state{
            obs[0], obs[2], obs[4], obs[6], obs[8], obs[10]-reference, obs[11]-reference,
            obs[1], obs[3], obs[5], obs[7], obs[9], (*length_)[1], (*length_)[2]};

        r4_line_b::Mapping mapping{};
        mapping[2*6] = 1.;
        mapping[5*6+1] = -1.;
        for (int side = 0; side < 2; ++side) {
            const double x = obs[20+side*2], z = obs[21+side*2];
            const double radius = std::hypot(x, z);
            if (!std::isfinite(radius) || radius < .10)
                return false;
            for (int joint = 0; joint < 2; ++joint) {
                const double dx = obs[12 + side*4 + joint], dz = obs[14 + side*4 + joint];
                const int row = side*3 + joint;
                mapping[row*6 + 2 + side] = (-z*dx + x*dz) / (radius*radius);
                mapping[row*6 + 4 + side] = (x*dx + z*dz) / radius;
            }
        }
        const r4_line_b::Spring spring{obs[27], obs[28], obs[29], obs[30]};
        return r4_line_b::solve(state, reference, mapping, spring, transport_, grid_, motor);
    }

    R4ClassicalGating gating_;
    r4_line_b::Transport transport_;
    int grid_ = -1;
    bool rl_controls_ = false;
    InputInterface<double> rate_, engage_;
    InputInterface<int> state_;
    InputInterface<std::vector<double>> observation_, baseline_;
    InputInterface<std::array<double, 3>> length_;
    InputInterface<bool> baseline_valid_, observation_valid_, spin_;
    OutputInterface<std::vector<double>> effort_;
    OutputInterface<bool> valid_, attempted_;
    OutputInterface<double> duration_;
    std::shared_ptr<rmcs_executor::Component> applied_command_ =
        create_partner_component<AppliedCommand>(get_component_name() + "_applied", *this);
};

} // namespace rmcs_core::controller::chassis

PLUGINLIB_EXPORT_CLASS(rmcs_core::controller::chassis::R4LineBMpc, rmcs_executor::Component)
