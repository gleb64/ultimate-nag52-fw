#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace santafe {

constexpr std::array<double, 5> a5hf1_ratios{4.497, 2.442, 1.686, 1.233, 0.868};

enum class Range { Unknown, ParkNeutral, Reverse, Drive, Sports };
enum class GearSource { None, A0Code, ShaftRatio };
enum class Mode { Normal, Eco, Sport, AutomaticReference };
enum class Request { Hold, Up, Down };
enum class Reason {
    Normal, ManualGateOff, GearUnknown, GearConflict, BrakeUnknown, Braking,
    DriverInput, PedalUnavailable, LowSpeed, TargetRpm, WithinBand, Map,
    Confirming, Settling, AwaitingGear, ShiftTimeout, Confirmed
};

struct Sample {
    std::int64_t time_ms{};
    double engine_rpm{};
    double speed_kmh{};
    double input_rpm{};
    double output_rpm{};
    double atf_c{};
    double tcm_throttle_percent{};
    std::uint8_t raw_gear{};
    std::uint8_t raw_selector{};
    std::optional<bool> sport_switch;
    std::optional<bool> brake;
    std::optional<bool> paddle_up;
    std::optional<bool> paddle_down;
};

struct Pedal {
    std::int64_t time_ms;
    double percent;
};

struct Gear {
    std::optional<int> reported;
    std::optional<int> from_ratio;
    GearSource source{GearSource::None};

    int number() const;
    bool conflict() const;
};

struct Decision {
    Request request;
    Reason reason;
    int target{};
};

std::optional<Sample> decode_a0(const std::uint8_t* payload, std::size_t length, std::int64_t time_ms);
Range range(const Sample& sample);
Gear identify_gear(const Sample& sample);
bool pedal_is_fresh(const Sample& sample, std::optional<Pedal> pedal);
Decision assess(Mode mode, const Sample& sample, const Gear& gear, std::optional<Pedal> pedal);
const char* name(Reason reason);
const char* name(GearSource source);
const char* name(Request request);

class Strategy {
public:
    Decision step(Mode mode, const Sample& sample, std::optional<Pedal> pedal);

private:
    Mode mode_{Mode::Normal};
    int last_gear_{};
    std::int64_t last_sample_ms_{-1};
    std::int64_t last_gear_change_ms_{};
    int candidate_target_{};
    std::int64_t candidate_since_ms_{};
    int pending_target_{};
    std::int64_t request_ms_{};
    bool timed_out_{};
};

}
