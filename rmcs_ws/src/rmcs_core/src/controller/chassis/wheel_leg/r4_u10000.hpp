#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace rmcs_core::controller::chassis::wheel_leg::r4_u10000 {

inline constexpr std::array<double, 4> kNominal{-.42, .13737813111770503, .42, -.13738154187880267};

inline double position_delta(double position, std::size_t axis) {
    const double delta = position - kNominal[axis];
    return std::atan2(std::sin(delta), std::cos(delta));
}

inline double clip_action(double action, std::size_t axis) {
    const double limit = axis < 4 ? 3. : 9.;
    return std::clamp(action, -limit, limit);
}

inline std::array<double, 4> paired_targets(
    std::array<double, 4> desired, const std::array<double, 4>& measured) {
    constexpr double turn = 2 * std::numbers::pi;
    for (std::size_t hip : {0U, 2U}) {
        const std::size_t knee = hip + 1;
        const double offset = ((measured[hip] - desired[hip]) + (measured[knee] - desired[knee])) / 2;
        const double winding = turn * std::floor(offset / turn + .5);
        desired[hip] += winding;
        desired[knee] += winding;
    }
    return desired;
}

} // namespace rmcs_core::controller::chassis::wheel_leg::r4_u10000
