#pragma once

#include <array>
#include <vector>

#include "r4_vmc_geometry.hpp"

namespace rmcs_core::controller::chassis::r4_vmc {

class WheelMap {
public:
    WheelMap();

    bool body_center(std::size_t side, const std::array<double, 2>& q,
                     std::array<double, 3>& center) const;

    bool evaluate(std::size_t side, const std::array<double, 2>& q, Xz& center,
                  std::array<Xz, 2>& jacobian) const;

private:
    bool sample(std::size_t side, const std::array<double, 2>& q,
                std::array<double, 3>& center) const;

    std::vector<double> mean_, delta_;
    std::array<std::array<double, 3>, 2> hips_;
    std::vector<std::array<std::array<double, 3>, 2>> centers_;
    std::vector<bool> valid_;
};

} // namespace rmcs_core::controller::chassis::r4_vmc
