#pragma once

#include "strategy.hpp"
#include "vehicle.hpp"

#include <array>
#include <functional>
#include <optional>

namespace santafe {

enum class Scenario { Flat, Uphill, Downhill, Passing, Mountain };
constexpr std::array<Scenario, 5> scenarios{
    Scenario::Flat, Scenario::Uphill, Scenario::Downhill, Scenario::Passing, Scenario::Mountain
};

struct DrivePoint {
    std::int64_t time_ms;
    double grade_percent;
    double elevation_m;
    std::optional<double> driver_target_kmh;
    DriverInput driver;
    VehicleState vehicle;
    Decision decision;
    int requested_gear;
};

struct DriveSummary {
    std::optional<double> time_to_100_s;
    double duration_s{};
    double peak_speed_kmh{};
    int shifts_completed{};
    double distance_m{};
    double end_speed_kmh{};
    double traction_energy_kwh{};
};

const char* name(Scenario scenario);
DriveSummary simulate_drive(Scenario scenario, Mode mode,
                            const std::function<void(const DrivePoint&)>& observe = {});

}
