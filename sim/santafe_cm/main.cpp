#include "strategy.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace santafe;

namespace {

using Reader = std::istream;
using Writer = std::ostream;
constexpr std::array<Mode, 3> modes{Mode::Normal, Mode::Eco, Mode::Sport};

const char* mode_name(Mode mode) {
    switch (mode) {
    case Mode::Normal: return "normal";
    case Mode::Eco: return "eco";
    case Mode::Sport: return "sport";
    }
    return "unknown";
}

void header(Writer& out) {
    out << "time_ms,mode,speed_kmh,engine_rpm,input_rpm,output_rpm,atf_c,raw_selector,raw_gear,"
           "reported_gear,ratio_gear,gear_source,gear_conflict,observed_gear,manual_gate,brake,paddle_up,paddle_down,"
           "tcm_throttle_percent,pedal_percent,pedal_age_ms,request,target_gear,reason\n";
}

template <class T>
void optional_column(Writer& out, std::optional<T> value) {
    if (value) out << *value;
    out << ',';
}

void row(Writer& out, const Sample& sample, const Gear& gear, Mode mode, std::optional<Pedal> pedal,
         const Decision& decision) {
    out << sample.time_ms << ',' << mode_name(mode) << ',' << sample.speed_kmh << ',' << sample.engine_rpm
        << ',' << sample.input_rpm << ',' << sample.output_rpm << ',' << sample.atf_c << ','
        << static_cast<int>(sample.raw_selector) << ',' << static_cast<int>(sample.raw_gear) << ',';
    optional_column(out, gear.reported);
    optional_column(out, gear.from_ratio);
    out << name(gear.source) << ',' << gear.conflict() << ',';
    if (gear.number() != 0) out << gear.number();
    out << ',' << (range(sample) == Range::Sports) << ',';
    optional_column(out, sample.brake);
    optional_column(out, sample.paddle_up);
    optional_column(out, sample.paddle_down);
    out << sample.tcm_throttle_percent << ',';
    if (pedal) out << pedal->percent << ',' << sample.time_ms - pedal->time_ms;
    else out << ',';
    out << ',' << name(decision.request) << ',';
    if (decision.target != 0) out << decision.target;
    out << ',' << name(decision.reason) << '\n';
}

struct Counts {
    int frames{};
    int direct{};
    int fallback{};
    int matches{};
    int conflicts{};
    int sports{};
    int fresh_pedal{};
    std::array<int, 3> suggestions{};
};

std::vector<std::uint8_t> read_hex(const std::string& text) {
    std::istringstream input(text);
    std::vector<std::uint8_t> bytes;
    for (std::string value; input >> value;) {
        if (value.size() != 2 || !std::isxdigit(static_cast<unsigned char>(value[0])) ||
            !std::isxdigit(static_cast<unsigned char>(value[1]))) return {};
        bytes.push_back(static_cast<std::uint8_t>(std::stoul(value, nullptr, 16)));
    }
    return bytes;
}

Counts replay(Reader& input, Writer& out) {
    const std::regex frame(
        R"(^\+([0-9]{1,9})\.([0-9]{3})s \[ECU\] ISO-TP 21 (A0|01) \| frames (7E9|7EF)=true \| (46|36) bytes \| ([0-9A-Fa-f ]{1,138})\r?$)");
    std::optional<Pedal> pedal;
    Counts counts;
    header(out);
    for (std::string line; std::getline(input, line);) {
        std::smatch parts;
        if (!std::regex_match(line, parts, frame)) continue;
        auto time = std::stoll(parts[1]) * 1000 + std::stoll(parts[2]);
        auto bytes = read_hex(parts[6]);
        if (bytes.size() != std::stoul(parts[5])) continue;
        if (parts[3] == "01") {
            if (parts[4] == "7EF" && bytes.size() == 36 && bytes[0] == 0x61 && bytes[1] == 1) {
                pedal = Pedal{time, bytes[6] * 100.0 / 255.0};
            }
            continue;
        }
        if (parts[4] != "7E9") continue;
        auto sample = decode_a0(bytes.data(), bytes.size(), time);
        if (!sample) continue;
        ++counts.frames;
        auto gear = identify_gear(*sample);
        counts.direct += gear.source == GearSource::A0Code;
        counts.fallback += gear.source == GearSource::ShaftRatio;
        counts.matches += gear.reported && gear.reported == gear.from_ratio;
        counts.conflicts += gear.conflict();
        counts.sports += range(*sample) == Range::Sports;
        counts.fresh_pedal += pedal_is_fresh(*sample, pedal);
        for (std::size_t i = 0; i < modes.size(); ++i) {
            auto decision = assess(modes[i], *sample, gear, pedal);
            counts.suggestions[i] += decision.request != Request::Hold;
            row(out, *sample, gear, modes[i], pedal, decision);
        }
    }
    return counts;
}

void simulate(Writer& out) {
    header(out);
    for (auto mode : {Mode::Eco, Mode::Sport}) {
        Strategy strategy;
        int gear_number = 1;
        int pending = 0;
        std::int64_t finish_ms = 0;
        for (std::int64_t now = 0; now <= 28000; now += 100) {
            double elapsed = now / 1000.0;
            double speed = elapsed <= 15 ? std::max(0.0, elapsed - 1) * 7.5
                                         : std::clamp(105 - (elapsed - 19) * 13.125, 0.0, 105.0);
            double demand = elapsed <= 15 ? 32 : elapsed < 19 ? 20 : 0;
            if (pending && now >= finish_ms) {
                gear_number = pending;
                pending = 0;
            }
            if (elapsed >= 27 && speed == 0) {
                gear_number = 1;
                pending = 0;
            }
            // The speed trace is scripted. The virtual gearbox changes its ratio
            // after a fixed delay, so the state machine sees an observed gear later.
            Sample sample;
            sample.time_ms = now;
            sample.speed_kmh = speed;
            sample.output_rpm = speed * 26;
            sample.input_rpm = sample.output_rpm * a5hf1_ratios[gear_number - 1];
            sample.engine_rpm = std::max(850.0, sample.input_rpm + 80);
            sample.atf_c = 70;
            sample.tcm_throttle_percent = demand;
            sample.raw_gear = static_cast<std::uint8_t>(gear_number + 1);
            sample.raw_selector = 0x80;
            sample.sport_switch = true;
            sample.brake = elapsed >= 26;
            sample.paddle_up = false;
            sample.paddle_down = false;
            auto pedal = Pedal{now, demand};
            auto decision = strategy.step(mode, sample, pedal);
            row(out, sample, identify_gear(sample), mode, pedal, decision);
            if (decision.request == Request::Hold) continue;
            pending = decision.target;
            finish_ms = now + 400;
            std::cerr << mode_name(mode) << ' ' << now << " ms: " << gear_number << " -> " << pending
                      << " at " << speed << " km/h\n";
        }
    }
}

}

int main(int argc, char** argv) {
    try {
        bool drive = argc >= 2 && std::string(argv[1]) == "drive" && argc <= 3;
        bool log = (argc == 3 || argc == 4) && std::string(argv[1]) == "replay";
        if (!drive && !log) {
            std::cerr << "Usage: santafe_shift_sim drive [output.csv]\n"
                         "       santafe_shift_sim replay viecar.txt [output.csv]\n";
            return 2;
        }
        std::ifstream input;
        if (log) {
            input.open(argv[2]);
            if (!input) throw std::runtime_error("Cannot open input log");
        }
        std::ofstream file;
        if ((drive && argc == 3) || (log && argc == 4)) {
            std::error_code file_error;
            if (log && std::filesystem::equivalent(argv[2], argv[3], file_error)) {
                throw std::runtime_error("Input log and output CSV must be different files");
            }
            file.open(argv[argc - 1]);
            if (!file) throw std::runtime_error("Cannot open output CSV");
        }
        Writer& output = file.is_open() ? file : std::cout;
        if (drive) {
            simulate(output);
        } else {
            auto counts = replay(input, output);
            if (counts.frames == 0) throw std::runtime_error("No complete 21 A0 payloads in the log");
            std::cerr << "A0 frames: " << counts.frames << ", manual gate: " << counts.sports
                      << ", gear from A0:38: " << counts.direct << ", ratio fallback: " << counts.fallback
                      << ", A0 and ratio agree: " << counts.matches << ", conflict: " << counts.conflicts
                      << ", A0 frames with fresh verified pedal: " << counts.fresh_pedal << '\n'
                      << "Proposals normal/eco/sport: " << counts.suggestions[0] << '/'
                      << counts.suggestions[1] << '/' << counts.suggestions[2] << '\n';
        }
        output.flush();
        if (!output) throw std::runtime_error("Cannot write output CSV");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
