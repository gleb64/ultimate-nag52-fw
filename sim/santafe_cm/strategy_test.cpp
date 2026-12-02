#include "strategy.hpp"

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

Sample moving(int gear, double speed = 25) {
    Sample sample;
    sample.speed_kmh = speed;
    sample.output_rpm = speed * 26;
    sample.input_rpm = sample.output_rpm * a5hf1_ratios[gear - 1];
    sample.raw_gear = static_cast<std::uint8_t>(gear + 1);
    sample.raw_selector = 0x80;
    sample.sport_switch = true;
    sample.brake = false;
    sample.paddle_up = false;
    sample.paddle_down = false;
    return sample;
}

void decode_fields_and_check_gear_sources() {
    std::array<std::uint8_t, 46> payload{};
    payload[0] = 0x61;
    payload[1] = 0xA0;
    payload[6] = 0x0E;
    payload[7] = 0x10;
    payload[8] = 2;
    payload[9] = 0x20;
    payload[10] = 0x05;
    payload[11] = 0xF2;
    payload[12] = 0x01;
    payload[13] = 0x52;
    payload[35] = 0x30;
    payload[38] = 2;
    payload[39] = 4;
    payload[42] = 0x10;
    auto decoded = decode_a0(payload.data(), payload.size(), 103);
    check(decoded && decoded->time_ms == 103 && decoded->engine_rpm == 900 && decoded->speed_kmh == 2 &&
          decoded->input_rpm == 380.5 && decoded->output_rpm == 84.5 && decoded->atf_c == 8 &&
          std::abs(decoded->tcm_throttle_percent - 12.549) < 0.001 && decoded->brake == true,
          "MT02 fields were read from wrong offsets or with the wrong scale");
    check(!decode_a0(payload.data(), payload.size() - 1, 0), "Accepted a short A0 frame");
    payload[1] = 0xA1;
    check(!decode_a0(payload.data(), payload.size(), 0), "Accepted a different response group as A0");
    auto gear = identify_gear(*decoded);
    check(gear.source == GearSource::A0Code && gear.reported == 1 && gear.from_ratio == 1, "A0:38 must take priority");
    decoded->raw_gear = 0xFF;
    gear = identify_gear(*decoded);
    check(gear.source == GearSource::ShaftRatio && gear.number() == 1, "Missing A0 gear did not use a valid ratio");
    decoded->output_rpm = 0;
    check(identify_gear(*decoded).number() == 0, "Inferred a gear from a stopped output shaft");
    for (auto selector : {0x01, 0x02, 0xFF}) {
        auto stray = moving(1);
        stray.raw_selector = static_cast<std::uint8_t>(selector);
        check(identify_gear(stray).number() == 0, "Treated a non-forward range as a forward gear");
    }
}

void map_and_interlock_behavior() {
    auto sample = moving(1);
    sample.time_ms = 1000;
    auto pedal = Pedal{1000, 25};
    auto gear = identify_gear(sample);
    check(assess(Mode::Normal, sample, gear, pedal).request == Request::Hold, "Normal issued a request");
    auto eco = assess(Mode::Eco, sample, gear, pedal);
    check(eco.request == Request::Up && eco.target == 2, "Eco did not request the adjacent higher gear");
    check(assess(Mode::Sport, sample, gear, pedal).request == Request::Hold, "Sport failed to hold longer than Eco");
    auto between = moving(2, 17);
    between.time_ms = sample.time_ms;
    check(assess(Mode::Eco, between, identify_gear(between), pedal).request == Request::Hold,
          "The gap between maps did not hold the current gear");
    auto down = moving(3, 25);
    down.time_ms = sample.time_ms;
    auto sport = assess(Mode::Sport, down, identify_gear(down), pedal);
    check(sport.request == Request::Down && sport.target == 2, "Sport did not request the adjacent lower gear");

    check(assess(Mode::Eco, sample, gear, Pedal{699, 25}).reason == Reason::PedalUnavailable &&
          assess(Mode::Eco, sample, gear, Pedal{1001, 25}).reason == Reason::PedalUnavailable,
          "Accepted stale or future pedal information");
    sample.paddle_up = true;
    check(assess(Mode::Eco, sample, gear, pedal).reason == Reason::DriverInput, "Driver paddle action was ignored");
    sample.paddle_up = false;
    sample.brake = true;
    check(assess(Mode::Eco, sample, gear, pedal).reason == Reason::Braking, "Brake did not inhibit proposals");
    sample.brake = false;
    sample.raw_gear = 3;
    auto mismatch = identify_gear(sample);
    check(mismatch.number() == 2 && mismatch.from_ratio == 1 && mismatch.conflict() &&
          assess(Mode::Eco, sample, mismatch, pedal).reason == Reason::GearConflict,
          "Conflicting ratio silently replaced the primary gear or allowed a request");
}

Decision step(Strategy& controller, Sample sample, std::int64_t now) {
    sample.time_ms = now;
    return controller.step(Mode::Eco, sample, Pedal{now, 25});
}

void stateful_confirmation_and_timeout() {
    Strategy controller;
    auto first = moving(1);
    for (std::int64_t now = 0; now < 800; now += 100) {
        check(step(controller, first, now).request == Request::Hold, "Requested before the condition persisted");
    }
    check(step(controller, first, 800).target == 2, "Persistent condition failed to issue a request");
    check(step(controller, first, 900).reason == Reason::AwaitingGear, "Repeated a pending request");
    check(step(controller, moving(2), 1000).reason == Reason::Confirmed, "Observed gear did not finish the shift");

    Strategy lost;
    int requests = 0;
    for (std::int64_t now = 0; now <= 2200; now += 100) {
        requests += step(lost, first, now).request == Request::Up;
    }
    check(requests == 1 && step(lost, first, 2300).reason == Reason::ShiftTimeout,
          "A lost shift request was emitted again");

    Strategy gap;
    for (std::int64_t now = 0; now <= 600; now += 100) step(gap, first, now);
    check(step(gap, first, 1000).reason == Reason::Settling, "Confirmation survived a telemetry gap");
}

void sport_at_full_load_accounts_for_loss_of_wheel_force() {
    auto first = moving(1, 35);
    auto gear = identify_gear(first);
    check(assess(Mode::Sport, first, gear, Pedal{0, 100}).request == Request::Up,
          "Sport waited too long in first at full load");
    check(assess(Mode::Sport, first, gear, Pedal{0, 80}).request == Request::Hold,
          "Full-load correction shifted the partial-pedal map");
    check(assess(Mode::AutomaticReference, first, gear, Pedal{0, 100}).request == Request::Hold,
          "Sport calibration modified the Normal reference");
    auto third = moving(3, 90);
    check(assess(Mode::Sport, third, identify_gear(third), Pedal{0, 100}).request == Request::Hold,
          "Sport did not retain third near its full-load crossover");
}

void sport_kickdown_requires_two_samples_but_confirms_sooner() {
    auto fourth = moving(4, 63);
    Strategy sport;
    Strategy reference;
    for (std::int64_t now = 0; now <= 800; now += 160) {
        fourth.time_ms = now;
        auto pedal = Pedal{now, 100};
        auto sport_result = sport.step(Mode::Sport, fourth, pedal);
        auto normal_result = reference.step(Mode::AutomaticReference, fourth, pedal);
        check(sport_result.request == (now == 800 ? Request::Down : Request::Hold),
              "Sport kickdown missed the second agreeing sample or fired on the first");
        check(normal_result.request == Request::Hold, "Sport kickdown changed Normal's confirmation");
    }
    fourth.time_ms = 960;
    check(reference.step(Mode::AutomaticReference, fourth, Pedal{960, 100}).target == 3,
          "Normal reference lost its downshift after the regular confirmation");
}

}

int main() {
    decode_fields_and_check_gear_sources();
    map_and_interlock_behavior();
    stateful_confirmation_and_timeout();
    sport_at_full_load_accounts_for_loss_of_wheel_force();
    sport_kickdown_requires_two_samples_but_confirms_sooner();
    std::cout << "A0, gear source, strategy and confirmation checks passed\n";
}
