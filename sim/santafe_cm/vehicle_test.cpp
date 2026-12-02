#include "drive.hpp"
#include "vehicle.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

using namespace santafe;

namespace {

void check(bool condition, const char* message) {
    if (condition) return;
    std::cerr << message << '\n';
    std::exit(1);
}

void forces_have_correct_sign_and_scale() {
    VehicleSpec spec;
    auto flat = road_forces(spec, 10, 0);
    auto uphill = road_forces(spec, 20, 6);
    auto downhill = road_forces(spec, 20, -6);
    check(flat.grade_n == 0 && std::abs(uphill.grade_n - 1175) < 1 &&
          std::abs(uphill.grade_n + downhill.grade_n) < 1e-8, "Grade force has wrong sign or units");
    check(std::abs(uphill.air_n / flat.air_n - 4) < 1e-8 &&
          std::abs(flat.rolling_n - 255) < 1, "Road-load coefficients or velocity scaling are wrong");
    check(full_load_torque_nm(2000) == 343 && std::abs(full_load_torque_nm(4000) * (4000 * 0.104719755) - 114000) < 1,
          "The D4EB torque curve misses the published anchors");
}

void speed_is_computed_and_brakes_slow_the_car() {
    constexpr double start = 80 / 3.6;
    Vehicle flat(start, 4), uphill(start, 4), downhill(start, 4), braking(start, 4);
    for (int step = 0; step < 100; ++step) {
        flat.advance({0, 0}, 0, 0.01);
        uphill.advance({0, 0}, 6, 0.01);
        downhill.advance({0, 0}, -6, 0.01);
        braking.advance({0, 0.2}, -6, 0.01);
    }
    check(uphill.state().speed_mps < flat.state().speed_mps &&
          flat.state().speed_mps < start && start < downhill.state().speed_mps,
          "Coasting ignored road grade or the speed was imposed");
    check(braking.state().speed_mps < start && braking.state().distance_m < downhill.state().distance_m,
          "Braking did not reduce speed and distance with the same downhill grade");
    check(flat.state().traction_energy_kwh == 0, "Coasting was counted as positive wheel work");
}

void shifting_changes_shaft_speed_and_wheel_torque() {
    Vehicle shifting(32 / 3.6), fixed(32 / 3.6);
    check(!shifting.request_shift(3) && shifting.request_shift(2) && !shifting.request_shift(2),
          "Allowed a skip or queued a second shift before the first finished");
    for (int step = 0; step < 20; ++step) {
        shifting.advance({0.7, 0}, 0, 0.01);
        fixed.advance({0.7, 0}, 0, 0.01);
    }
    auto& mid = shifting.state();
    check(mid.gear == 1 && mid.target == 2 && mid.wheel_force_n < fixed.state().wheel_force_n,
          "Simulated shift did not keep the prior gear and interrupt wheel torque");
    for (int step = 0; step < 21; ++step) shifting.advance({0.7, 0}, 0, 0.01);
    const auto& done = shifting.state();
    check(done.gear == 2 && done.target == 0 && done.shifts_completed == 1 &&
          std::abs(done.input_rpm / done.output_rpm - 2.442) < 1e-8,
          "Shift missed the new mechanical ratio or its completion");
}

void scenarios_use_physical_feedback() {
    bool normal_sent_external_request = false;
    auto flat = simulate_drive(Scenario::Flat, Mode::Normal, [&](const DrivePoint& point) {
        normal_sent_external_request |= point.decision.request != Request::Hold;
    });
    auto up = simulate_drive(Scenario::Uphill, Mode::Normal);
    auto down = simulate_drive(Scenario::Downhill, Mode::Normal);
    check(!normal_sent_external_request && flat.shifts_completed > 0, "Normal needs only virtual stock shifts");
    check(flat.time_to_100_s && up.time_to_100_s && down.time_to_100_s &&
          *down.time_to_100_s < *flat.time_to_100_s && *flat.time_to_100_s < *up.time_to_100_s,
          "Grade did not affect the time to the same target speed");
    check(down.traction_energy_kwh < flat.traction_energy_kwh &&
          flat.traction_energy_kwh < up.traction_energy_kwh, "Wheel work should rise with grade");
    auto eco = simulate_drive(Scenario::Passing, Mode::Eco);
    auto sport = simulate_drive(Scenario::Passing, Mode::Sport);
    check(eco.time_to_100_s && sport.time_to_100_s && *sport.time_to_100_s < *eco.time_to_100_s &&
          sport.shifts_completed > eco.shifts_completed, "The passing scenario cannot distinguish the two maps");

    bool climbed = false, descended = false, braked_downhill = false;
    double peak_elevation = 0;
    auto mountain = simulate_drive(Scenario::Mountain, Mode::Eco, [&](const DrivePoint& point) {
        climbed |= point.grade_percent > 6;
        descended |= point.grade_percent < -6;
        braked_downhill |= point.grade_percent < -6 && point.driver.brake > 0.02;
        if (peak_elevation < point.elevation_m) peak_elevation = point.elevation_m;
    });
    check(climbed && descended && braked_downhill && peak_elevation > 20,
          "The mountain route missed a grade change or braking on descent");
    check(std::abs(mountain.distance_m - 1400) < 3 && mountain.end_speed_kmh == 0 &&
          mountain.duration_s < 110, "The feedback driver failed to get to the finish and stop");
}

}

int main() {
    forces_have_correct_sign_and_scale();
    speed_is_computed_and_brakes_slow_the_car();
    shifting_changes_shaft_speed_and_wheel_torque();
    scenarios_use_physical_feedback();
    std::cout << "Road forces, gearbox dynamics and closed-loop drive scenarios passed\n";
}
