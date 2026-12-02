#pragma once

namespace santafe {

struct VehicleSpec {
    double mass_kg{2000};
    double rolling_radius_m{0.36};
    double final_drive{3.333};
    double drag_area_m2{0.94};
    double rolling_coefficient{0.013};
    double driveline_efficiency{0.86};
    double effective_mass_factor{1.05};
    double tyre_friction{0.70};
};

struct DriverInput {
    double accelerator{};
    double brake{};
};

struct RoadForces {
    double grade_n{};
    double rolling_n{};
    double air_n{};
};

RoadForces road_forces(const VehicleSpec& spec, double speed_mps, double grade_percent);
double full_load_torque_nm(double engine_rpm);

struct VehicleState {
    double distance_m{};
    double speed_mps{};
    double acceleration_mps2{};
    double engine_rpm{};
    double input_rpm{};
    double output_rpm{};
    double wheel_force_n{};
    double brake_force_n{};
    double traction_energy_kwh{};
    RoadForces road{};
    int gear{1};
    int target{};
    int shifts_completed{};
    bool converter_locked{};
};

class Vehicle {
public:
    explicit Vehicle(double speed_mps = 0, int gear = 1, VehicleSpec spec = {});
    const VehicleState& state() const { return state_; }
    bool request_shift(int target);
    void advance(DriverInput driver, double grade_percent, double seconds);

private:
    VehicleSpec spec_;
    VehicleState state_;
    double load_{};
    double shift_elapsed_{};

    void update_shaft_speeds(double gear_ratio);
};

}
