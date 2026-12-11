#include "r4_vmc_wheel_map.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <numbers>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>

namespace rmcs_core::controller::chassis::r4_vmc {
namespace {

bool is_strict_grid(const std::vector<double>& grid) {
    return grid.size() >= 2
        && std::ranges::all_of(grid, [](double value) { return std::isfinite(value); })
        && std::adjacent_find(grid.begin(), grid.end(), std::greater_equal<>{}) == grid.end();
}

std::size_t lower_index(const std::vector<double>& grid, double value) {
    return std::clamp<std::size_t>(
               std::lower_bound(grid.begin(), grid.end(), value) - grid.begin(),
               1, grid.size() - 1)
         - 1;
}

nlohmann::json read_json(const std::filesystem::path& path) {
    std::ifstream input(path);
    if (!input)
        throw std::runtime_error("Cannot open R4 VMC data: " + path.string());
    return nlohmann::json::parse(input);
}

} // namespace

WheelMap::WheelMap() {
    const auto directory = std::filesystem::path{
        ament_index_cpp::get_package_share_directory("rmcs_core")} / "data/r4_vmc";
    const auto geometry = read_json(directory / "r4_controller_geometry.json");
    const auto data = read_json(directory / "wheel_map.json");
    mean_ = data.at("mean_rad").get<std::vector<double>>();
    delta_ = data.at("delta_rad").get<std::vector<double>>();
    const auto& xyz = data.at("xyz_m");
    const auto& valid = data.at("valid");
    if (!is_strict_grid(mean_) || !is_strict_grid(delta_) ||
        xyz.size() != mean_.size() || valid.size() != mean_.size())
        throw std::invalid_argument("Invalid R4 VMC grid");

    hips_ = geometry.at("hip_m").get<std::array<std::array<double, 3>, 2>>();
    centers_.resize(mean_.size() * delta_.size());
    valid_.reserve(centers_.size());
    for (std::size_t m = 0; m < mean_.size(); ++m) {
        if (valid.at(m).size() != delta_.size() || xyz.at(m).size() != hips_.size())
            throw std::invalid_argument("Invalid R4 VMC row");
        for (const auto& side : xyz.at(m))
            if (side.size() != delta_.size())
                throw std::invalid_argument("Invalid R4 VMC side");
        for (std::size_t d = 0; d < delta_.size(); ++d) {
            const bool cell_valid = valid.at(m).at(d).get<bool>();
            valid_.push_back(cell_valid);
            if (!cell_valid)
                continue;
            auto& entry = centers_[m * delta_.size() + d];
            for (std::size_t side = 0; side < entry.size(); ++side) {
                const auto point = xyz.at(m).at(side).at(d).get<std::array<double, 3>>();
                entry[side] = point;
                if (!std::ranges::all_of(point, [](double x) { return std::isfinite(x); }))
                    throw std::invalid_argument("Invalid R4 VMC wheel center");
            }
        }
    }
}

bool WheelMap::sample(
    std::size_t side, const std::array<double, 2>& q, std::array<double, 3>& center) const {
    // Match the MuJoCo WheelMap joint sign convention and interpolate only valid cells.
    const double sign = side == 0 ? 1. : -1.;
    const double mean = sign * (q[0] + q[1]) * 0.5;
    const double delta = sign * (q[1] - q[0]);
    if (mean < mean_.front() || mean > mean_.back() ||
        delta < delta_.front() || delta > delta_.back())
        return false;

    const auto m = lower_index(mean_, mean);
    const auto d = lower_index(delta_, delta);
    const auto low = m * delta_.size() + d;
    const auto high = low + delta_.size();
    if (!valid_[low] || !valid_[low + 1] || !valid_[high] || !valid_[high + 1])
        return false;

    const double mw = (mean - mean_[m]) / (mean_[m + 1] - mean_[m]);
    const double dw = (delta - delta_[d]) / (delta_[d + 1] - delta_[d]);
    for (std::size_t axis = 0; axis < center.size(); ++axis) {
        center[axis] = std::lerp(
            std::lerp(centers_[low][side][axis], centers_[low + 1][side][axis], dw),
            std::lerp(centers_[high][side][axis], centers_[high + 1][side][axis], dw), mw);
    }
    return true;
}

bool WheelMap::body_center(std::size_t side, const std::array<double, 2>& q,
                           std::array<double, 3>& center) const {
    if (side >= hips_.size() || !std::isfinite(q[0]) || !std::isfinite(q[1]))
        return false;
    constexpr double turn = 2. * std::numbers::pi;
    const double winding = turn * std::nearbyint((q[0] * .5 + q[1] * .5) / turn);
    return sample(side, {q[0] - winding, q[1] - winding}, center);
}

bool WheelMap::evaluate(std::size_t side, const std::array<double, 2>& q, Xz& center,
                        std::array<Xz, 2>& jacobian) const {
    constexpr double step = .005;
    std::array<double, 3> body{};
    if (side >= hips_.size() || !std::isfinite(q[0]) || !std::isfinite(q[1])
        || !sample(side, q, body))
        return false;
    center = {body[0] - hips_[side][0], body[2] - hips_[side][2]};
    for (std::size_t i = 0; i < jacobian.size(); ++i) {
        auto plus = q, minus = q;
        plus[i] += step;
        minus[i] -= step;
        std::array<double, 3> above{}, below{};
        if (!sample(side, plus, above) || !sample(side, minus, below))
            return false;
        jacobian[i] = {(above[0] - below[0]) / (2. * step), (above[2] - below[2]) / (2. * step)};
    }
    return true;
}

} // namespace rmcs_core::controller::chassis::r4_vmc
