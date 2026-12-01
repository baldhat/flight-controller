#include "Controller.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr double minimum_pwm = Controller::minimum_pwm;
constexpr double maximum_pwm = Controller::maximum_pwm;
constexpr double integral_limit = 250.0; // PWM units per axis.
constexpr double anti_windup_gain = 10.0; // 1/s.

std::int32_t to_pwm(double output) {
    return static_cast<std::int32_t>(std::lround(std::clamp(output, minimum_pwm, maximum_pwm)));
}
}

Controller::Controller(float rp_kp, float rp_ki, float rp_kd, float yaw_kp, float yaw_ki, float yaw_kd)
    : axes_{Axis{rp_kp, rp_ki, rp_kd}, Axis{rp_kp, rp_ki, rp_kd}, Axis{yaw_kp, yaw_ki, yaw_kd}} {}

void Controller::reset() {
    for (auto& axis : axes_) {
        axis.integral = 0.0;
    }
    invalidateDerivative();
}

void Controller::invalidateDerivative() {
    have_previous_rates_ = false;
}

Command Controller::update(const State& state, const Input& input, float dt) {
    return tryUpdate(state, input, dt).value_or(
        Command{minimum_pwm, minimum_pwm, minimum_pwm, minimum_pwm});
}

std::optional<Command> Controller::tryUpdate(const State& state, const Input& input, float dt) {
    if (!(dt > 0.0f && dt <= max_dt_seconds) || !std::isfinite(input.throttle)) {
        invalidateDerivative();
        return std::nullopt;
    }

    const std::array<double, 3> rates{state.omega_x, state.omega_y, state.omega_z};
    const std::array<double, 3> setpoints{input.roll, input.pitch, input.yaw};
    std::array<double, 3> errors{};
    std::array<double, 3> requested{};
    for (std::size_t i = 0; i < axes_.size(); ++i) {
        const auto& axis = axes_[i];
        errors[i] = setpoints[i] - rates[i];
        const double derivative = have_previous_rates_ ? (rates[i] - axis.previous_rate) / dt : 0.0;
        requested[i] = axis.kp * errors[i] + axis.integral - axis.kd * derivative;
        if (!std::isfinite(requested[i]) || !std::isfinite(axis.ki)) {
            invalidateDerivative();
            return std::nullopt;
        }
    }

    const auto [roll, pitch, yaw] = requested;
    // Top view, nose up on the page. Motors 2 and 3 spin CW, 0 and 1 CCW.
    //   2     0
    //      x
    //   1     3
    const std::array<double, 4> offsets{
         pitch - roll + yaw,
        -pitch + roll + yaw,
         pitch + roll - yaw,
        -pitch - roll - yaw,
    };
    const auto [low, high] = std::minmax_element(offsets.begin(), offsets.end());
    const double span = *high - *low;
    const double available = maximum_pwm - minimum_pwm;
    // If the offsets already consume the whole range, anchor the lowest motor at minimum.
    const double scale = span >= available ? available / span : 1.0;
    const double collective = span >= available
        ? minimum_pwm - scale * *low
        : std::clamp(static_cast<double>(input.throttle), minimum_pwm - *low, maximum_pwm - *high);

    for (std::size_t i = 0; i < axes_.size(); ++i) {
        auto& axis = axes_[i];
        if (axis.ki != 0.0) {
            const double shortfall = (scale - 1.0) * requested[i];
            const double change = dt * (axis.ki * errors[i] + anti_windup_gain * shortfall);
            axis.integral = std::clamp(axis.integral + change, -integral_limit, integral_limit);
        }
        axis.previous_rate = rates[i];
    }
    have_previous_rates_ = true;

    // Offset order 0-3 maps to Command fields motor1_pwm through motor4_pwm.
    return Command{
        to_pwm(collective + scale * offsets[0]),
        to_pwm(collective + scale * offsets[1]),
        to_pwm(collective + scale * offsets[2]),
        to_pwm(collective + scale * offsets[3]),
    };
}
