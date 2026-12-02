#include "strategy.hpp"

#include <algorithm>
#include <cmath>

namespace santafe {

namespace {

constexpr std::array<double, 4> pedal_bins{0, 25, 60, 100};
using Curves = std::array<std::array<double, 4>, 4>;

struct Maps {
    Curves up;
    Curves down;
};

// Starter curves for the synthetic model. Each row is an adjacent gear pair.
constexpr Maps eco{
    {{{14, 19, 26, 34}, {24, 33, 43, 55}, {36, 48, 61, 76}, {52, 65, 81, 104}}},
    {{{9,  13, 19, 25}, {17, 24, 34, 43}, {27, 38, 49, 60}, {38, 51, 65, 83}}}
};
constexpr Maps sport{
    {{{20, 29, 34, 37}, {34, 47, 57, 65}, {47, 63, 76, 88}, {64, 82, 98, 119}}},
    {{{13, 19, 25, 30}, {23, 33, 43, 52}, {34, 48, 60, 72}, {48, 64, 80, 95}}}
};
// Modelled wheel-force crossovers are near 37, 65 and 93 km/h. The request
// must arrive earlier to account for confirmation and the simulated shift.
constexpr std::array<double, 3> sport_full_load_up{33, 62, 91};
constexpr double sport_full_load_blend_min = 80;
constexpr double kickdown_min_pedal = 90;

constexpr double min_ratio_output_rpm = 80;
constexpr double max_ratio_error = 0.04;
constexpr double min_upshift_input_rpm = 1050;
constexpr double max_downshift_input_rpm = 4000;
constexpr std::int64_t max_pedal_age_ms = 300;
constexpr std::int64_t max_sample_gap_ms = 350;
constexpr std::int64_t confirm_ms = 300;
constexpr std::int64_t sport_kickdown_confirm_ms = 160;
constexpr std::int64_t settle_ms = 500;
constexpr std::int64_t shift_timeout_ms = 1200;

int word(const std::uint8_t* bytes) {
    return static_cast<int>(bytes[0]) * 256 + bytes[1];
}

std::optional<bool> switch_value(std::uint8_t value, unsigned shift) {
    auto code = (value >> shift) & 3;
    if (code > 1) return std::nullopt;
    return code == 1;
}

double threshold(const Curves::value_type& curve, double pedal) {
    auto upper = std::upper_bound(pedal_bins.begin(), pedal_bins.end(), pedal);
    if (upper == pedal_bins.end()) return curve.back();
    auto right = static_cast<std::size_t>(upper - pedal_bins.begin());
    auto left = right - 1;
    auto fraction = (pedal - pedal_bins[left]) / (pedal_bins[right] - pedal_bins[left]);
    return curve[left] + fraction * (curve[right] - curve[left]);
}

double shift_speed(Mode mode, bool up, int transition, double pedal) {
    const auto& eco_curve = up ? eco.up[transition] : eco.down[transition];
    const auto& sport_curve = up ? sport.up[transition] : sport.down[transition];
    if (mode == Mode::AutomaticReference) {
        return (threshold(eco_curve, pedal) + threshold(sport_curve, pedal)) / 2;
    }
    auto speed = threshold(mode == Mode::Eco ? eco_curve : sport_curve, pedal);
    if (mode == Mode::Sport && up && transition < static_cast<int>(sport_full_load_up.size()) &&
        pedal > sport_full_load_blend_min) {
        double weight = (pedal - sport_full_load_blend_min) / (100 - sport_full_load_blend_min);
        speed += weight * (sport_full_load_up[transition] - sport_curve.back());
    }
    return speed;
}

Decision hold(Reason reason) {
    return {Request::Hold, reason};
}

}

std::optional<Sample> decode_a0(const std::uint8_t* p, std::size_t length, std::int64_t time_ms) {
    if (length != 46 || p[0] != 0x61 || p[1] != 0xA0) return std::nullopt;
    Sample sample;
    sample.time_ms = time_ms;
    sample.engine_rpm = word(p + 6) * 0.25;
    sample.speed_kmh = p[8];
    sample.tcm_throttle_percent = p[9] * 100.0 / 255.0;
    sample.input_rpm = word(p + 10) * 0.25;
    sample.output_rpm = word(p + 12) * 0.25;
    sample.atf_c = static_cast<int>(p[35]) - 40;
    sample.raw_gear = p[38];
    sample.raw_selector = p[39];
    sample.brake = switch_value(p[42], 4);
    sample.sport_switch = switch_value(p[44], 0);
    sample.paddle_up = switch_value(p[44], 2);
    sample.paddle_down = switch_value(p[44], 4);
    return sample;
}

Range range(const Sample& sample) {
    switch (sample.raw_selector) {
    case 0x01: return Range::ParkNeutral;
    case 0x02: return Range::Reverse;
    case 0x04: return Range::Drive;
    case 0x80: return sample.sport_switch == true ? Range::Sports : Range::Unknown;
    default: return Range::Unknown;
    }
}

int Gear::number() const {
    return reported.value_or(from_ratio.value_or(0));
}

bool Gear::conflict() const {
    return reported && from_ratio && reported != from_ratio;
}

Gear identify_gear(const Sample& sample) {
    Gear gear;
    auto selected = range(sample);
    if (selected != Range::Drive && selected != Range::Sports) return gear;

    if (sample.raw_gear >= 2 && sample.raw_gear <= 6) gear.reported = sample.raw_gear - 1;
    if (sample.output_rpm >= min_ratio_output_rpm && sample.input_rpm > 0) {
        auto ratio = sample.input_rpm / sample.output_rpm;
        for (std::size_t index = 0; index < a5hf1_ratios.size(); ++index) {
            if (std::abs(ratio / a5hf1_ratios[index] - 1) <= max_ratio_error) {
                gear.from_ratio = static_cast<int>(index + 1);
                break;
            }
        }
    }
    gear.source = gear.reported ? GearSource::A0Code :
                  gear.from_ratio ? GearSource::ShaftRatio : GearSource::None;
    return gear;
}

bool pedal_is_fresh(const Sample& sample, std::optional<Pedal> pedal) {
    return pedal && sample.time_ms >= pedal->time_ms && sample.time_ms - pedal->time_ms <= max_pedal_age_ms &&
           std::isfinite(pedal->percent) && pedal->percent >= 0 && pedal->percent <= 100;
}

Decision assess(Mode mode, const Sample& sample, const Gear& gear, std::optional<Pedal> pedal) {
    if (mode == Mode::Normal) return hold(Reason::Normal);
    if (range(sample) != Range::Sports) return hold(Reason::ManualGateOff);
    if (gear.conflict()) return hold(Reason::GearConflict);
    auto actual = gear.number();
    if (actual < 1 || actual > static_cast<int>(a5hf1_ratios.size())) return hold(Reason::GearUnknown);
    if (!sample.brake) return hold(Reason::BrakeUnknown);
    if (*sample.brake) return hold(Reason::Braking);
    if (sample.paddle_up != false || sample.paddle_down != false) return hold(Reason::DriverInput);
    if (!pedal_is_fresh(sample, pedal)) return hold(Reason::PedalUnavailable);
    if (sample.speed_kmh < 6 || sample.output_rpm < min_ratio_output_rpm) return hold(Reason::LowSpeed);

    if (actual < static_cast<int>(a5hf1_ratios.size()) &&
        sample.speed_kmh > shift_speed(mode, true, actual - 1, pedal->percent)) {
        auto target_rpm = sample.output_rpm * a5hf1_ratios[actual];
        if (target_rpm < min_upshift_input_rpm) return hold(Reason::TargetRpm);
        return {Request::Up, Reason::Map, actual + 1};
    }
    if (actual > 1 && sample.speed_kmh < shift_speed(mode, false, actual - 2, pedal->percent)) {
        auto target_rpm = sample.output_rpm * a5hf1_ratios[actual - 2];
        if (target_rpm > max_downshift_input_rpm) return hold(Reason::TargetRpm);
        return {Request::Down, Reason::Map, actual - 1};
    }
    return hold(Reason::WithinBand);
}

Decision Strategy::step(Mode mode, const Sample& sample, std::optional<Pedal> pedal) {
    if (mode != mode_ || range(sample) != Range::Sports) {
        *this = Strategy{};
        mode_ = mode;
    }
    auto now = sample.time_ms;
    auto gear = identify_gear(sample);
    auto preview = assess(mode, sample, gear, pedal);
    if (last_sample_ms_ >= 0 && (now <= last_sample_ms_ || now - last_sample_ms_ > max_sample_gap_ms)) {
        candidate_target_ = 0;
        last_gear_change_ms_ = now;
    }
    last_sample_ms_ = now;
    auto actual = gear.number();
    if (!gear.conflict() && actual > 0 && actual != last_gear_) {
        last_gear_ = actual;
        last_gear_change_ms_ = now;
        candidate_target_ = 0;
        if (pending_target_ == actual && now - request_ms_ < shift_timeout_ms) {
            pending_target_ = 0;
            return hold(Reason::Confirmed);
        }
        pending_target_ = 0;
        timed_out_ = false;
    }
    if (pending_target_ != 0) {
        if (now - request_ms_ < shift_timeout_ms) return hold(Reason::AwaitingGear);
        pending_target_ = 0;
        timed_out_ = true;
    }
    if (timed_out_) return hold(Reason::ShiftTimeout);
    if (preview.request == Request::Hold) {
        candidate_target_ = 0;
        return preview;
    }
    if (now - last_gear_change_ms_ < settle_ms) return hold(Reason::Settling);
    if (candidate_target_ != preview.target) {
        candidate_target_ = preview.target;
        candidate_since_ms_ = now;
    }
    const bool sport_kickdown = mode == Mode::Sport && preview.request == Request::Down &&
                                pedal && pedal->percent >= kickdown_min_pedal;
    const auto confirmation_ms = sport_kickdown ? sport_kickdown_confirm_ms : confirm_ms;
    if (now - candidate_since_ms_ < confirmation_ms) return hold(Reason::Confirming);
    pending_target_ = preview.target;
    request_ms_ = now;
    candidate_target_ = 0;
    return preview;
}

const char* name(Reason reason) {
    switch (reason) {
    case Reason::Normal: return "normal";
    case Reason::ManualGateOff: return "manual_gate_off";
    case Reason::GearUnknown: return "gear_unknown";
    case Reason::GearConflict: return "gear_conflict";
    case Reason::BrakeUnknown: return "brake_unknown";
    case Reason::Braking: return "braking";
    case Reason::DriverInput: return "paddle_input_or_unknown";
    case Reason::PedalUnavailable: return "pedal_missing_or_stale";
    case Reason::LowSpeed: return "low_speed";
    case Reason::TargetRpm: return "target_rpm";
    case Reason::WithinBand: return "within_band";
    case Reason::Map: return "shift_map";
    case Reason::Confirming: return "confirming";
    case Reason::Settling: return "settling";
    case Reason::AwaitingGear: return "awaiting_gear";
    case Reason::ShiftTimeout: return "shift_timeout";
    case Reason::Confirmed: return "confirmed";
    }
    return "unknown";
}

const char* name(GearSource source) {
    switch (source) {
    case GearSource::None: return "unavailable";
    case GearSource::A0Code: return "a0_gear_code";
    case GearSource::ShaftRatio: return "shaft_ratio";
    }
    return "unknown";
}

const char* name(Request request) {
    switch (request) {
    case Request::Hold: return "hold";
    case Request::Up: return "up";
    case Request::Down: return "down";
    }
    return "unknown";
}

}
