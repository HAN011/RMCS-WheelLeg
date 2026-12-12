#pragma once

#include "line_b_profile.hpp"

#include <array>

namespace r4_line_b {

using MotorTorque = std::array<double, 6>;
using State = std::array<double, 14>;
using Mapping = std::array<double, 36>;
using Spring = std::array<double, 4>;

struct Transport {
    MotorTorque previous{}, endpoint{};
    std::array<MotorTorque, delay_steps> pending{};
    bool has_previous = false;

    // Call once per executor tick with the selected, gated command in model axis order.
    void record(const MotorTorque& command);
};

bool solve(const State& state, double length_ref, const Mapping& mapping, const Spring& spring,
           const Transport& transport, int& last_grid, MotorTorque& motor);

} // namespace r4_line_b
