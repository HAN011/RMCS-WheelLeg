#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "r4_vmc_geometry.hpp"
#include "r4_vmc_wheel_map.hpp"

namespace rmcs_core::controller::chassis::r4_vmc {

inline Xz operator+(Xz a, Xz b) { return {a.x + b.x, a.z + b.z}; }
inline Xz operator-(Xz a, Xz b) { return {a.x - b.x, a.z - b.z}; }
inline Xz operator*(double scale, Xz a) { return {scale * a.x, scale * a.z}; }
inline double dot(Xz a, Xz b) { return a.x * b.x + a.z * b.z; }
inline double cross(Xz a, Xz b) { return a.x * b.z - a.z * b.x; }
inline double norm(Xz a) { return std::hypot(a.x, a.z); }

inline Xz rotate(Xz point, double angle) {
    const double c = std::cos(angle), s = std::sin(angle);
    return {c * point.x - s * point.z, s * point.x + c * point.z};
}

inline Xz rotate_from(Xz point, Xz reference, Xz actual) {
    const double scale = dot(reference, reference);
    return (dot(reference, actual) / scale) * point
         + (cross(reference, actual) / scale) * Xz{-point.z, point.x};
}

// The two circle intersections stay on the assembly branch of the nominal CAD pose.
inline bool intersect(Xz a, Xz b, double ra, double rb, double branch, Xz& point) {
    const Xz axis = b - a;
    const double distance = norm(axis);
    if (distance < 1e-6)
        return false;
    const double along = (ra * ra - rb * rb + distance * distance) / (2 * distance);
    const double height_squared = ra * ra - along * along;
    if (height_squared < 1e-8)
        return false;
    point = a + (along / distance) * axis
              + (std::copysign(std::sqrt(height_squared), branch) / distance) * Xz{-axis.z, axis.x};
    return true;
}

struct Geometry {
    Xz wheel{};
    double pin_distance = 0., carrier_pitch = 0.;
};

inline bool forward(const Linkage& g, const std::array<double, 2>& q, Geometry& pose) {
    const double main_angle = g.rotation_sign[0] * (q[0] - g.nominal_q[0]);
    const double knee_angle = g.rotation_sign[1] * (q[1] - g.nominal_q[1]);
    const Xz a = rotate(g.main_elbow, main_angle);
    const Xz p = rotate(g.main_rocker_pin, main_angle);
    const Xz knee_elbow = g.knee_pivot + rotate(g.knee_elbow, knee_angle);
    Xz b, e;
    if (!intersect(knee_elbow, p, norm(g.rocker_from_knee), norm(g.rocker_from_pin),
                   cross(g.rocker_from_knee - g.rocker_from_pin, g.rocker_from_knee), b))
        return false;
    const Xz c = p + rotate_from(g.distal_from_pin, g.rocker_from_pin, b - p);
    if (!intersect(a, c, norm(g.upper_pin_from_main), norm(g.upper_pin_from_distal),
                   cross(g.upper_pin_from_main, g.upper_pin_from_distal), e))
        return false;
    const Xz carrier = e - a;
    pose.carrier_pitch = -std::atan2(cross(g.upper_pin_from_main, carrier),
                                     dot(g.upper_pin_from_main, carrier));
    pose.wheel = a + rotate_from(g.wheel_from_main, g.upper_pin_from_main, e - a);
    const Xz lower = a + rotate_from(g.spring_lower_from_main, g.upper_pin_from_main, e - a);
    pose.pin_distance = norm(rotate(g.spring_upper, main_angle) - lower);
    return true;
}

struct Calibration {
    std::array<double, 2> full_extension_m{0.232, 0.232};
    std::array<double, 2> force_scale{1., 1.};
};

struct Leg {
    Geometry pose{};
    double length = 0., swing = 0., spring_force = 0.;
    std::array<Xz, 2> wheel_jac{};
    std::array<double, 2> carrier_pitch_jac{};
    std::array<double, 2> length_jac{}, swing_jac{}, spring_torque{};
};

inline bool measure(std::size_t side, std::array<double, 2> q, const Calibration& cal, Leg& leg,
                    const WheelMap* wheel_map = nullptr) {
    constexpr double step = 0.0001;
    constexpr double tau = 2 * std::numbers::pi;
    constexpr double hard_swing = 32. * std::numbers::pi / 180.;
    const auto& g = kLinkage[side];
    if (!std::isfinite(q[0]) || !std::isfinite(q[1]))
        return false;

    // Wrap a common turn only. The caller resolves the relative motor branch.
    const double turns = std::nearbyint((q[0] * .5 + q[1] * .5) / tau);
    for (auto& angle : q)
        angle -= turns * tau;
    const double delta = g.rotation_sign[1] * (q[0] - q[1]);
    // The flat controller's measured 150 mm boundary lies near -0.24 rad.
    const double minimum_delta = wheel_map ? -.25 : -.14;
    if (!std::isfinite(delta) || delta < minimum_delta || delta > 1.42)
        return false;

    Geometry pose;
    if (!forward(g, q, pose))
        return false;
    if (wheel_map && !wheel_map->evaluate(side, q, pose.wheel, leg.wheel_jac))
        return false;
    leg.pose = pose;
    leg.length = norm(pose.wheel);
    leg.swing = std::atan2(pose.wheel.x, -pose.wheel.z);
    const double compression = cal.full_extension_m[side] - pose.pin_distance;
    const double maximum_measured_length = wheel_map ? .375 : .345;
    constexpr double maximum_compensated_compression = .072;
    const double maximum_compression = wheel_map ? .085 : maximum_compensated_compression;
    if (leg.length <= 0. || leg.length > maximum_measured_length
        || (!wheel_map && (leg.length < .175 || std::abs(leg.swing) > hard_swing))
        || compression < -.001 || compression > maximum_compression)
        return false;

    const double compensated_compression =
        std::clamp(compression, 0., maximum_compensated_compression);
    const double u = compensated_compression / kSpringStroke;
    const auto& k = kSpringCoefficients;
    leg.spring_force = cal.force_scale[side] * (((k[3] * u + k[2]) * u + k[1]) * u + k[0]);
    for (std::size_t i = 0; i < 2; ++i) {
        auto plus = q, minus = q;
        plus[i] += step;
        minus[i] -= step;
        Geometry above, below;
        if (!forward(g, plus, above) || !forward(g, minus, below))
            return false;
        if (!wheel_map)
            leg.wheel_jac[i] = (0.5 / step) * (above.wheel - below.wheel);
        const auto wheel_jac = leg.wheel_jac[i];
        leg.carrier_pitch_jac[i] =
            std::remainder(above.carrier_pitch - below.carrier_pitch, tau) / (2 * step);
        leg.length_jac[i] = dot(pose.wheel, wheel_jac) / leg.length;
        leg.swing_jac[i] = cross(pose.wheel, wheel_jac) / (leg.length * leg.length);
        // The gas spring pushes toward larger pin distance. Cancel its generalized force.
        leg.spring_torque[i] = -leg.spring_force * (above.pin_distance - below.pin_distance)
                             / (2 * step);
    }
    return true;
}

} // namespace rmcs_core::controller::chassis::r4_vmc
