#include "drive.hpp"
#include "strategy.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iomanip>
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
    case Mode::AutomaticReference: return "automatic-reference";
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
    out << "scenario,mode,time_ms,distance_m,elevation_m,grade_percent,speed_kmh,driver_target_kmh,"
           "pedal_percent,brake_percent,acceleration_mps2,engine_rpm,input_rpm,output_rpm,gear,"
           "requested_gear,shifting_to,external_request,decision_reason,converter_locked,"
           "wheel_force_n,grade_force_n,rolling_force_n,air_force_n,brake_force_n,traction_energy_kwh\n";
    for (auto scenario : scenarios) {
        for (auto mode : modes) {
            auto result = simulate_drive(scenario, mode, [&out, scenario, mode](const DrivePoint& point) {
                const auto& car = point.vehicle;
                out << name(scenario) << ',' << mode_name(mode) << ',' << point.time_ms << ','
                    << car.distance_m << ',' << point.elevation_m << ',' << point.grade_percent << ','
                    << car.speed_mps * 3.6 << ',';
                optional_column(out, point.driver_target_kmh);
                out << point.driver.accelerator * 100 << ',' << point.driver.brake * 100 << ','
                    << car.acceleration_mps2 << ',' << car.engine_rpm << ',' << car.input_rpm << ','
                    << car.output_rpm << ',' << car.gear << ',' << point.requested_gear << ','
                    << car.target << ',' << name(point.decision.request) << ',' << name(point.decision.reason)
                    << ',' << car.converter_locked << ',' << car.wheel_force_n << ',' << car.road.grade_n
                    << ',' << car.road.rolling_n << ',' << car.road.air_n << ',' << car.brake_force_n << ','
                    << car.traction_energy_kwh << '\n';
            });
            std::cerr << name(scenario) << ' ' << mode_name(mode) << std::fixed << std::setprecision(2);
            if (scenario != Scenario::Mountain) {
                std::cerr << ": time to 100 ";
                if (result.time_to_100_s) std::cerr << *result.time_to_100_s << " s";
                else std::cerr << "not reached";
            }
            std::cerr << " | " << result.distance_m << " m in " << result.duration_s << " s"
                      << " | peak " << result.peak_speed_kmh << " km/h"
                      << " | end " << result.end_speed_kmh << " km/h"
                      << " | " << result.shifts_completed << " shifts"
                      << " | " << result.traction_energy_kwh << " kWh at wheels\n";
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
