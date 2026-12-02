#include "vehicle.hpp"
#include "strategy.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace santafe {
namespace {

constexpr double gravity = 9.80665;
constexpr double air_density = 1.225;
constexpr double pi = 3.14159265358979323846;
constexpr double idle_rpm = 850;
constexpr double shift_seconds = 0.40;
constexpr double load_response_seconds = 0.28;
constexpr double coast_downshift_rpm = 950;

template <std::size_t N>
double interpolate(const std::array<std::pair<double, double>, N>& curve, double x) {
    auto upper = std::upper_bound(curve.begin(), curve.end(), x, [](double value, const auto& point) {
        return value < point.first;
    });
    if (upper == curve.begin()) return upper->second;
    if (upper == curve.end()) return curve.back().second;
    const auto& [x1, y1] = *upper;
    const auto& [x0, y0] = *(upper - 1);
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
}

// K-factor in RPM/sqrt(Nm) and torque multiplication. Illustrative converter curves.
constexpr std::array<std::pair<double, double>, 7> capacity{{
    {0, 112}, {0.30, 124}, {0.60, 142}, {0.80, 175}, {0.90, 230}, {0.97, 340}, {1, 900}
}};
constexpr std::array<std::pair<double, double>, 5> multiplication{{
    {0, 1.85}, {0.25, 1.63}, {0.55, 1.34}, {0.80, 1.13}, {1, 1}
}};

struct Converter {
    double engine_rpm;
    double turbine_torque_nm;
    bool locked;
};

Converter converter(double turbine_rpm, double load, bool locked) {
    if (load < 0.012) {
        double engine_rpm = std::max(idle_rpm, turbine_rpm);
        double torque = turbine_rpm < idle_rpm ? 13 * (1 - turbine_rpm / idle_rpm)
                      : -(8 + turbine_rpm * 0.009) * (locked ? 1 : 0.48);
        return {engine_rpm, torque, locked};
    }
    if (locked) return {turbine_rpm, full_load_torque_nm(turbine_rpm) * load, true};

    auto pump_load = [turbine_rpm](double rpm) {
        double speed_ratio = std::min(turbine_rpm / rpm, 1.0);
        double k = interpolate(capacity, speed_ratio);
        return (rpm / k) * (rpm / k);
    };
    double low = std::max(idle_rpm, turbine_rpm);
    double high = std::max(low, 4750.0);
    for (int i = 0; i < 20; ++i) {
        double rpm = (low + high) / 2;
        if (full_load_torque_nm(rpm) * load > pump_load(rpm)) low = rpm;
        else high = rpm;
    }
    double engine_rpm = (low + high) / 2;
    double speed_ratio = std::min(turbine_rpm / engine_rpm, 1.0);
    double pump_torque = std::min(full_load_torque_nm(engine_rpm) * load, pump_load(engine_rpm));
    return {engine_rpm, pump_torque * interpolate(multiplication, speed_ratio), false};
}

}

RoadForces road_forces(const VehicleSpec& spec, double speed_mps, double grade_percent) {
    double angle = std::atan(grade_percent / 100);
    double weight = spec.mass_kg * gravity;
    return {weight * std::sin(angle), weight * std::cos(angle) * spec.rolling_coefficient,
            0.5 * air_density * spec.drag_area_m2 * speed_mps * speed_mps};
}

double full_load_torque_nm(double engine_rpm) {
    // Factory anchors at 1800–2500 RPM and 4000 RPM. Other points are estimates.
    constexpr double torque_at_rated_power = 114000 / (4000 * (2 * pi / 60));
    constexpr std::array<std::pair<double, double>, 11> curve{{
        {850, 105}, {1000, 140}, {1200, 200}, {1500, 285}, {1800, 343}, {2500, 343},
        {3000, 329}, {3500, 300}, {4000, torque_at_rated_power}, {4400, 170}, {4750, 0}
    }};
    return interpolate(curve, engine_rpm);
}

Vehicle::Vehicle(double speed_mps, int gear, VehicleSpec spec) : spec_(spec) {
    state_.speed_mps = std::max(0.0, speed_mps);
    state_.gear = std::clamp(gear, 1, static_cast<int>(a5hf1_ratios.size()));
    update_shaft_speeds(a5hf1_ratios[state_.gear - 1]);
    state_.engine_rpm = std::max(idle_rpm, state_.input_rpm);
}

void Vehicle::update_shaft_speeds(double gear_ratio) {
    double wheel_rpm = state_.speed_mps / spec_.rolling_radius_m * 60 / (2 * pi);
    state_.output_rpm = wheel_rpm * spec_.final_drive;
    state_.input_rpm = state_.output_rpm * gear_ratio;
}

bool Vehicle::request_shift(int target) {
    if (state_.target || target < 1 || target > static_cast<int>(a5hf1_ratios.size()) ||
        std::abs(target - state_.gear) != 1) return false;
    state_.target = target;
    shift_elapsed_ = 0;
    return true;
}

void Vehicle::advance(DriverInput driver, double grade_percent, double seconds) {
    if (seconds <= 0) return;
    double demand = driver.brake > 0.02 ? 0 : std::clamp(driver.accelerator, 0.0, 1.0);
    load_ += (demand - load_) * (1 - std::exp(-seconds / load_response_seconds));

    if (demand < 0.08 && state_.input_rpm < coast_downshift_rpm &&
        state_.gear > 1 && state_.speed_mps > 0 && !state_.target) {
        request_shift(state_.gear - 1);
    }

    double ratio = a5hf1_ratios[state_.gear - 1];
    double transfer = 1;
    if (state_.target) {
        shift_elapsed_ += seconds;
        if (shift_elapsed_ >= shift_seconds) {
            state_.gear = state_.target;
            state_.target = 0;
            ++state_.shifts_completed;
            ratio = a5hf1_ratios[state_.gear - 1];
        } else {
            double progress = shift_elapsed_ / shift_seconds;
            ratio += (a5hf1_ratios[state_.target - 1] - ratio) * progress;
            transfer = 1 - 0.6 * std::sin(pi * progress);
        }
    }
    update_shaft_speeds(ratio);
    bool locked = state_.gear >= 3 && !state_.target && state_.input_rpm >= 1200 && load_ < 0.8;
    auto fluid = converter(state_.input_rpm, load_, locked);
    state_.road = road_forces(spec_, state_.speed_mps, grade_percent);
    double normal_force = spec_.mass_kg * gravity * std::cos(std::atan(grade_percent / 100));
    double grip_limited_force = spec_.tyre_friction * normal_force;
    double wheel_force = fluid.turbine_torque_nm * ratio * spec_.final_drive
                         * spec_.driveline_efficiency * transfer / spec_.rolling_radius_m;
    state_.wheel_force_n = std::clamp(wheel_force, -grip_limited_force, grip_limited_force);
    state_.brake_force_n = grip_limited_force * std::clamp(driver.brake, 0.0, 1.0);
    double acceleration = (state_.wheel_force_n - state_.road.grade_n - state_.road.rolling_n
                           - state_.road.air_n - state_.brake_force_n) /
                          (spec_.mass_kg * spec_.effective_mass_factor);
    double previous_speed = state_.speed_mps;
    state_.speed_mps = std::max(0.0, previous_speed + acceleration * seconds);
    state_.acceleration_mps2 = (state_.speed_mps - previous_speed) / seconds;
    double travelled = (previous_speed + state_.speed_mps) * seconds / 2;
    state_.distance_m += travelled;
    state_.traction_energy_kwh += std::max(0.0, state_.wheel_force_n) * travelled / 3600000;
    if (state_.speed_mps == 0 && driver.brake > 0.02) {
        state_.gear = 1;
        state_.target = 0;
        ratio = a5hf1_ratios.front();
    }
    update_shaft_speeds(ratio);
    state_.engine_rpm = fluid.engine_rpm;
    state_.converter_locked = fluid.locked;
}

}
