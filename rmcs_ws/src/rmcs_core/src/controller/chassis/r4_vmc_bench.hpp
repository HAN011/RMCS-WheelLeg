#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "r4_vmc_kinematics.hpp"

namespace rmcs_core::controller::chassis::r4_vmc {

inline constexpr double kDt = 0.001;
inline constexpr double kDeadzone = 0.06;
inline constexpr double kTorqueLimit = 30.0;
inline constexpr double kArmingTime = 0.15;
inline constexpr double kEngageTime = 0.025;

enum class Switch { unknown = 0, up = 1, down = 2, middle = 3 };
enum class State { locked, standby, arming, active, fault };

struct Feedback {
    std::array<double, 4> position{}, velocity{};
    Switch left = Switch::unknown, right = Switch::unknown;
    double length_stick = 0., swing_stick = 0.;
    bool fresh = false, drives_enabled = false, remote_fresh = false;
};

struct Result {
    State state = State::locked;
    bool pose_valid = false, clipped = false, request_drive = false;
    std::array<Leg, 2> measured{};
    std::array<double, 2> length_ref{}, swing_ref{};
    std::array<double, 4> torque{};
};

class Controller {
public:
    explicit Controller(Calibration calibration = {}, bool enabled = true)
        : calibration_{calibration}
        , enabled_{enabled} {}

    Result update(const Feedback& f) {
        Result result;
        result.pose_valid = measure(0, {f.position[0], f.position[1]}, calibration_, result.measured[0])
                         && measure(1, {f.position[2], f.position[3]}, calibration_, result.measured[1])
                         && std::ranges::all_of(f.velocity, [](double x) {
                                return std::isfinite(x) && std::abs(x) <= 12.;
                            });
        const bool neutral = std::abs(f.length_stick) <= kDeadzone
                          && std::abs(f.swing_stick) <= kDeadzone;
        const bool down = f.left == Switch::down && f.right == Switch::down;
        const bool middle = f.left == Switch::middle && f.right == Switch::middle;
        const bool moving_to_middle = (f.left == Switch::down && f.right == Switch::middle)
                                   || (f.left == Switch::middle && f.right == Switch::down);
        if (!enabled_) {
            state_ = State::locked;
        } else if (!f.remote_fresh) {
            state_ = State::fault;
        } else if (down) {
            state_ = State::standby;
        } else if (state_ == State::standby && moving_to_middle) {
            // A physical operator moves the two switches in sequence.
        } else if (!middle || !f.fresh || !result.pose_valid
                   || !std::isfinite(f.length_stick) || !std::isfinite(f.swing_stick)) {
            state_ = State::fault;
        } else if (state_ == State::standby) {
            state_ = neutral ? State::arming : State::fault;
            arming_seconds_ = 0.;
        }

        if (state_ == State::arming) {
            if (!neutral || arming_seconds_ >= kArmingTime) {
                state_ = State::fault;
            } else if (f.drives_enabled) {
                for (std::size_t side = 0; side < 2; ++side) {
                    length_ref_[side] = result.measured[side].length;
                    swing_ref_[side] = result.measured[side].swing;
                }
                engage_seconds_ = 0.;
                state_ = State::active;
            } else {
                arming_seconds_ += kDt;
            }
        }
        if (state_ == State::active && !f.drives_enabled)
            state_ = State::fault;

        result.state = state_;
        result.request_drive = state_ == State::arming || state_ == State::active;
        if (state_ == State::active) {
            engage_seconds_ = std::min(kEngageTime, engage_seconds_ + kDt);
            const double engage = engage_seconds_ / kEngageTime;
            constexpr double swing_limit = 15. * std::numbers::pi / 180.;
            for (std::size_t side = 0; side < 2; ++side) {
                const auto& leg = result.measured[side];
                move_reference(length_ref_[side], f.length_stick, .035, .220, .300);
                move_reference(swing_ref_[side], f.swing_stick, .50, -swing_limit, swing_limit);
                const auto at = side * 2;
                const double dl = leg.length_jac[0] * f.velocity[at]
                                + leg.length_jac[1] * f.velocity[at + 1];
                const double ds = leg.swing_jac[0] * f.velocity[at]
                                + leg.swing_jac[1] * f.velocity[at + 1];
                const double radial = 2300. * (length_ref_[side] - leg.length) - 32. * dl;
                const double swing = 75. * (swing_ref_[side] - leg.swing) - 3. * ds;
                for (std::size_t i = 0; i < 2; ++i) {
                    const double torque = engage * (leg.spring_torque[i]
                                        + leg.length_jac[i] * radial + leg.swing_jac[i] * swing);
                    result.clipped |= std::abs(torque) > kTorqueLimit;
                    result.torque[at + i] = std::clamp(torque, -kTorqueLimit, kTorqueLimit);
                }
            }
        } else if (result.pose_valid) {
            for (std::size_t side = 0; side < 2; ++side) {
                length_ref_[side] = result.measured[side].length;
                swing_ref_[side] = result.measured[side].swing;
            }
        } else {
            length_ref_.fill(0.);
            swing_ref_.fill(0.);
        }
        result.length_ref = length_ref_;
        result.swing_ref = swing_ref_;
        return result;
    }

private:
    static void move_reference(double& reference, double stick, double speed, double low, double high) {
        const double channel = std::clamp(stick, -1., 1.);
        const double input = std::copysign(std::max(0., std::abs(channel) - kDeadzone), channel)
                           / (1. - kDeadzone);
        // Capture the measured pose at arming, then permit movement back into the command range
        // when a hanging leg starts outside it.
        reference = std::clamp(reference + kDt * speed * input,
                               std::min(low, reference), std::max(high, reference));
    }

    Calibration calibration_;
    bool enabled_;
    State state_ = State::locked;
    std::array<double, 2> length_ref_{}, swing_ref_{};
    double arming_seconds_ = 0., engage_seconds_ = 0.;
};

} // namespace rmcs_core::controller::chassis::r4_vmc
