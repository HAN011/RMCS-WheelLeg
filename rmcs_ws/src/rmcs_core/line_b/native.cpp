#include "line_b_generated.hpp"
#include "native.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

extern "C" int r4_line_b_qp(int grid, bool reset, const double* q, const double* lo,
                            const double* hi, const double* ax, const double* warm,
                            double* answer)
{
    OSQPSolver* solver = solvers[grid];
    constexpr int count = ax_indices[0].size();
    std::array<double, constraint_count> upper;
    for (int i = 0; i < constraint_count; ++i)
        upper[i] = std::min(hi[i], static_cast<double>(OSQP_INFTY));
    if (reset) {
        osqp_cold_start(solver);
        if (warm != nullptr && osqp_warm_start(solver, warm, nullptr))
            return -1;
    }
    if (osqp_update_data_vec(solver, q, lo, upper.data()) ||
        osqp_update_data_mat(solver, nullptr, nullptr, 0, ax, ax_indices[grid].data(), count) ||
        osqp_solve(solver))
        return -1;
    std::copy_n(solver->solution->x, decision_count, answer);
    return solver->info->status_val;
}

namespace r4_line_b {
namespace {

constexpr std::array leg_axis{0, 1, 3, 4};
constexpr std::array wheel_axis{2, 5};

bool unmap(const Mapping& mapping, const Spring& spring, const MotorTorque& motor,
           MotorTorque& result)
{
    for (int i = 0; i < 2; ++i) {
        const int wheel = wheel_axis[i], hip = leg_axis[2*i], knee = leg_axis[2*i+1];
        const int swing = 2+i, radial = 4+i;
        const double a = mapping[hip*6+swing], b = mapping[hip*6+radial];
        const double c = mapping[knee*6+swing], d = mapping[knee*6+radial];
        const double det = a*d - b*c, sign = mapping[wheel*6+i];
        if (!std::isfinite(det) || std::abs(det) < 1e-9 || std::abs(sign) != 1.)
            return false;
        const double h = motor[hip]-spring[2*i], k = motor[knee]-spring[2*i+1];
        result[i] = sign * motor[wheel];
        result[swing] = (d*h - b*k) / det;
        result[radial] = (a*k - c*h) / det;
    }
    return std::all_of(result.begin(), result.end(), [](double v) { return std::isfinite(v); });
}

} // namespace

void Transport::record(const MotorTorque& command)
{
    auto sent = command;
    if constexpr (delay_steps > 0) {
        sent = pending.front();
        std::rotate(pending.begin(), pending.begin()+1, pending.end());
        pending.back() = command;
    }
    if constexpr (has_actuator)
        for (int i = 0; i < 6; ++i)
            endpoint[i] = sent[i] + actuator_pole * (endpoint[i]-sent[i]);
    previous = command;
    has_previous = true;
}

bool solve(const State& state, double length_ref, const Mapping& mapping, const Spring& spring,
           const Transport& transport, int& last_grid, MotorTorque& motor)
{
    static_assert(state_count == State{}.size() + MotorTorque{}.size() *
        (1 + delay_steps + has_actuator));
    if (!std::isfinite(length_ref) || length_ref <= 0. ||
        !std::all_of(state.begin(), state.end(), [](double v) { return std::isfinite(v); }))
        return false;

    const double length = length_ref + (state[5] + state[6]) / 2.;
    int grid = 0;
    for (int i = 1; i < static_cast<int>(solvers.size()); ++i)
        if (std::abs(length - lengths[i]) < std::abs(length - lengths[grid]))
            grid = i;

    std::array<double, state_count> x{};
    std::copy(state.begin(), state.end(), x.begin());
    for (int i = 0; i < 3; ++i)
        x[2+i] -= angles[grid][i];
    auto next = x.begin() + state.size();
    const auto append = [&](const MotorTorque& command) {
        MotorTorque virt;
        if (!unmap(mapping, spring, command, virt))
            return false;
        for (int i = 0; i < 6; ++i)
            *next++ = (virt[i]-trims[grid][i]) / input_scale[i];
        return true;
    };
    if constexpr (has_actuator)
        if (!append(transport.endpoint))
            return false;
    for (const auto& command : transport.pending)
        if (!append(command))
            return false;
    if (transport.has_previous && !append(transport.previous))
        return false;

    std::array<double, decision_count> q{}, warm{}, answer{};
    std::array<double, constraint_count> lo{}, hi{};
    std::array<double, ax_indices[0].size()> ax{};
    for (int i = 0; i < decision_count; ++i) {
        for (int j = 0; j < state_count; ++j) {
            q[i] += linear[grid][i*state_count+j] * x[j];
            warm[i] -= gain[grid][(i%6)*state_count+j] * x[j];
        }
        lo[i] = (input_lo[i%6] - trims[grid][i%6]) / input_scale[i%6];
        hi[i] = (input_hi[i%6] - trims[grid][i%6]) / input_scale[i%6];
    }

    for (int i = 0; i < block_count; ++i) {
        const double* map = i == 0 ? mapping.data() : nominal_mapping[grid].data();
        for (int j = 0; j < 4; ++j) {
            double offset = spring[j];
            for (int k = 2; k < 6; ++k)
                offset += map[leg_axis[j]*6+k] * trims[grid][k];
            const int row = decision_count + i*4 + j;
            lo[row] = -1. - offset / motor_limit;
            hi[row] =  1. - offset / motor_limit;
        }
    }

    for (int i = 0; i < normal_count; ++i) {
        double normal = normal_base[grid][i%2];
        for (int j = 0; j < state_count; ++j)
            normal += normal_free[grid][i*state_count+j] * x[j];
        for (int j = 0; j < 2; ++j)
            normal += normal_length[grid][(i%2)*2+j] * (length_ref - trim_lengths[grid][j]);
        const int row = constraint_count - normal_count + i;
        lo[row] = -normal;
        hi[row] = OSQP_INFTY;
    }

    for (std::size_t i = 0; i < ax.size(); ++i) {
        const int col = ax_columns[grid][i];
        ax[i] = mapping[leg_axis[ax_rows[grid][i]]*6 + col] * input_scale[col] / motor_limit;
    }
    const int status = r4_line_b_qp(grid, grid != last_grid, q.data(), lo.data(), hi.data(),
                                   ax.data(), warm.data(), answer.data());
    last_grid = grid;
    if (status != OSQP_SOLVED && status != OSQP_SOLVED_INACCURATE)
        return false;

    MotorTorque virtual_output;
    for (int i = 0; i < 6; ++i) {
        const double result = trims[grid][i] + input_scale[i]*answer[i];
        if (!std::isfinite(result) || result < input_lo[i]-.025 || result > input_hi[i]+.025)
            return false;
        virtual_output[i] = std::clamp(result, input_lo[i], input_hi[i]);
        motor[i] = 0.;
    }
    for (int i = 0; i < 4; ++i)
        motor[leg_axis[i]] = spring[i];
    for (int i = 0; i < 6; ++i) {
        for (int j = 0; j < 6; ++j)
            motor[i] += mapping[i*6+j] * virtual_output[j];
        const double bound = (i == 2 || i == 5) ? input_hi[0] : motor_limit;
        if (!std::isfinite(motor[i]) || std::abs(motor[i]) > bound+.025)
            return false;
        motor[i] = std::clamp(motor[i], -bound, bound);
    }
    return true;
}

} // namespace r4_line_b
