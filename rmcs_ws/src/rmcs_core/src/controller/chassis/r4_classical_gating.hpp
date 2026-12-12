#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <span>

#include "r4_classical_drive_state.hpp"
#include "wheel_leg/joint_coordinates.hpp"

namespace rmcs_core::controller::chassis {

inline bool valid_flat_effort(std::span<const double> effort) {
    return effort.size() == 6 &&
        std::ranges::all_of(effort, [](double value) { return std::isfinite(value); });
}

class R4ClassicalGating {
public:
    bool active(R4ClassicalDriveState state, bool effort_valid) {
        if (state == R4ClassicalDriveState::standby)
            fault_ = false;
        if (state == R4ClassicalDriveState::active && !effort_valid)
            fault_ = true;
        return state == R4ClassicalDriveState::active && !fault_;
    }

    bool arming(R4ClassicalDriveState state) const {
        return !fault_ && (state == R4ClassicalDriveState::arming ||
                           state == R4ClassicalDriveState::preparation_arming);
    }

    static bool preparing(R4ClassicalDriveState state, const wheel_leg::LegVector& preparation) {
        return state == R4ClassicalDriveState::preparing &&
            std::ranges::all_of(preparation, [](double value) { return std::isfinite(value); });
    }

    static std::array<double, 6> model_command(std::span<const double> effort, double engage,
                                              const wheel_leg::LegVector& preparation) {
        std::array<double, 6> motor{};
        constexpr std::array leg_axes{0, 1, 3, 4};
        for (int i = 0; i < 6; ++i) {
            const double limit = (i == 2 || i == 5) ? 4.5 : 30.;
            motor[i] = engage * std::clamp(effort[i], -limit, limit);
        }
        for (int i = 0; i < 4; ++i)
            motor[leg_axes[i]] += (1.-engage) * preparation[i];
        return motor;
    }

private:
    bool fault_{};
};

} // namespace rmcs_core::controller::chassis
