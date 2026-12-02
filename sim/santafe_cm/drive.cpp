#include "drive.hpp"

#include <algorithm>
#include <cmath>

namespace santafe {
namespace {

constexpr std::int64_t plant_step_ms = 10;
constexpr std::int64_t sample_period_ms = 160;
constexpr double plant_step_s = plant_step_ms / 1000.0;
constexpr double mountain_end_m = 1400;

double mountain_grade(double distance) {
    if (distance < 180) return 0;
    if (distance < 300) return (distance - 180) * 7 / 120;
    if (distance < 560) return 7;
    if (distance < 710) return 7 - (distance - 560) * 14 / 150;
    if (distance < 1020) return -7;
    if (distance < 1120) return -7 + (distance - 1020) * 7 / 100;
    return 0;
}

double grade(Scenario scenario, double distance) {
    switch (scenario) {
    case Scenario::Flat: return 0;
    case Scenario::Uphill: return 6;
    case Scenario::Downhill: return -6;
    case Scenario::Passing: return 3;
    case Scenario::Mountain: return mountain_grade(distance);
    }
    return 0;
}

DriverInput route_driver(const VehicleState& car, double target_kmh, double grade_percent,
                         double& integral) {
    double error = target_kmh - car.speed_mps * 3.6;
    double feedforward = grade_percent * 0.037 + 0.10;
    double demand = 0.045 * error + integral + feedforward;
    if ((demand < 0.82 || error < 0) && (demand > -0.5 || error > 0)) {
        integral = std::clamp(integral + error * 0.006 * plant_step_s, -0.28, 0.28);
    }
    return {std::clamp(demand, 0.0, 0.82), std::clamp(-demand * 0.54, 0.0, 0.55)};
}

Sample take_sample(const VehicleState& car, DriverInput driver, std::int64_t now) {
    Sample sample;
    sample.time_ms = now;
    sample.speed_kmh = car.speed_mps * 3.6;
    sample.output_rpm = car.output_rpm;
    sample.input_rpm = car.input_rpm;
    sample.engine_rpm = car.engine_rpm;
    sample.atf_c = 70;
    sample.raw_gear = static_cast<std::uint8_t>(car.gear + 1);
    sample.raw_selector = 0x80;
    sample.sport_switch = true;
    sample.brake = driver.brake > 0.02;
    sample.paddle_up = false;
    sample.paddle_down = false;
    return sample;
}

}

const char* name(Scenario scenario) {
    switch (scenario) {
    case Scenario::Flat: return "flat-0-100";
    case Scenario::Uphill: return "uphill-0-100";
    case Scenario::Downhill: return "downhill-0-100";
    case Scenario::Passing: return "uphill-60-100";
    case Scenario::Mountain: return "mountain-route";
    }
    return "unknown";
}

DriveSummary simulate_drive(Scenario scenario, Mode mode, const std::function<void(const DrivePoint&)>& observe) {
    bool passing = scenario == Scenario::Passing;
    bool mountain = scenario == Scenario::Mountain;
    bool is_normal = mode == Mode::Normal;
    Vehicle vehicle(passing ? 60.0 / 3.6 : 0, passing ? 4 : 1);
    Strategy strategy;
    DriveSummary summary;
    double integral = 0;
    double elevation = 0;
    double previous_speed_kmh = vehicle.state().speed_mps * 3.6;
    int max_duration_ms = mountain ? 110000 : 50000;
    for (std::int64_t now = 0; now <= max_duration_ms; now += plant_step_ms) {
        const auto& car = vehicle.state();
        double inclination = grade(scenario, car.distance_m);
        double speed = car.speed_mps * 3.6;
        summary.peak_speed_kmh = std::max(summary.peak_speed_kmh, speed);
        bool crossed = !summary.time_to_100_s && speed >= 100;
        if (crossed) {
            double fraction = (100 - previous_speed_kmh) / (speed - previous_speed_kmh);
            summary.time_to_100_s = (now - plant_step_ms * (1 - fraction)) / 1000;
        }
        bool finish = now >= max_duration_ms || (!mountain && crossed)
                   || (mountain && car.distance_m >= mountain_end_m && speed == 0);
        double target_kmh = std::min(80.0, 3.6 * std::sqrt(1.7 * std::max(0.0, mountain_end_m - car.distance_m)));
        auto driver = mountain ? route_driver(car, target_kmh, inclination, integral) : DriverInput{1, 0};
        if (mountain && car.distance_m >= mountain_end_m) driver = {0, 0.12};

        Decision decision{Request::Hold, is_normal ? Reason::Normal : Reason::WithinBand};
        int requested = 0;
        if (now % sample_period_ms == 0 || finish) {
            if (!finish) {
                // Both policies operate on synthetic feedback. Normal's external output
                // remains Hold while a separate map supplies its reference gearbox.
                auto sensing = take_sample(car, driver, now);
                auto evaluated = strategy.step(is_normal ? Mode::AutomaticReference : mode,
                                               sensing, Pedal{now, driver.accelerator * 100});
                if (!is_normal) decision = evaluated;
                if (evaluated.request != Request::Hold && vehicle.request_shift(evaluated.target)) {
                    requested = evaluated.target;
                }
            }
            if (observe) observe({now, inclination, elevation,
                                  mountain ? std::optional<double>(target_kmh) : std::nullopt,
                                  driver, car, decision, requested});
        }

        if (finish) {
            summary.duration_s = now / 1000.0;
            summary.shifts_completed = car.shifts_completed;
            summary.distance_m = car.distance_m;
            summary.end_speed_kmh = speed;
            summary.traction_energy_kwh = car.traction_energy_kwh;
            return summary;
        }
        double start = car.distance_m;
        vehicle.advance(driver, inclination, plant_step_s);
        elevation += (vehicle.state().distance_m - start) * std::sin(std::atan(inclination / 100));
        previous_speed_kmh = speed;
    }
    return summary;
}

}
