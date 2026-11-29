#include "vehicle_model.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace vehicle_model {
    void validate_parameters(Parameters const &parameters) {
        auto positive = [](char const *name, double value) {
            if (!std::isfinite(value) || value <= 0.0) {
                throw std::invalid_argument(std::string("vehicle.") + name + " must be finite and positive");
            }
        };
        auto nonnegative = [](char const *name, double value) {
            if (!std::isfinite(value) || value < 0.0) {
                throw std::invalid_argument(std::string("vehicle.") + name + " must be finite and nonnegative");
            }
        };
        auto fraction = [](char const *name, double value) {
            if (!std::isfinite(value) || value < 0.0 || value > 1.0) {
                throw std::invalid_argument(std::string("vehicle.") + name + " must be in [0, 1]");
            }
        };

        positive("mass", parameters.mass);
        positive("inertia", parameters.inertia);
        positive("length_front", parameters.length_front);
        positive("length_rear", parameters.length_rear);
        positive("track_front", parameters.track_front);
        positive("track_rear", parameters.track_rear);
        positive("wheel_radius", parameters.wheel_radius);
        positive("gear_ratio", parameters.gear_ratio);
        positive("wheel_inertia", parameters.wheel_inertia);
        nonnegative("motor_inertia", parameters.motor_inertia);
        positive("friction_coefficient", parameters.friction_coefficient);
        nonnegative("load_sensitivity", parameters.load_sensitivity);
        positive("cornering_stiffness_front", parameters.cornering_stiffness_front);
        positive("cornering_stiffness_rear", parameters.cornering_stiffness_rear);
        positive("tire_b_longitudinal", parameters.tire_b_longitudinal);
        positive("tire_c_longitudinal", parameters.tire_c_longitudinal);
        positive("tire_c_lateral", parameters.tire_c_lateral);
        fraction("tire_e_longitudinal", parameters.tire_e_longitudinal);
        fraction("tire_e_lateral", parameters.tire_e_lateral);
        positive("air_density", parameters.air_density);
        nonnegative("drag", parameters.drag);
        nonnegative("frontal_aera", parameters.frontal_aera);
        nonnegative("rolling_resistance_coefficient", parameters.rolling_resistance_coefficient);
        nonnegative("downforce_coefficient", parameters.downforce_coefficient);
        nonnegative("cog_height", parameters.cog_height);
        nonnegative("drag_height", parameters.drag_height);
        nonnegative("max_motor_torque", parameters.max_motor_torque);
        nonnegative("max_motor_speed", parameters.max_motor_speed);
        fraction("roll_balance_front", parameters.roll_balance_front);
        fraction("aero_balance_front", parameters.aero_balance_front);
        fraction("ackermann_ratio", parameters.ackermann_ratio);
        positive("drivetrain_efficiency", parameters.drivetrain_efficiency);
        fraction("drivetrain_efficiency", parameters.drivetrain_efficiency);
        positive("slip_regularization_speed", parameters.slip_regularization_speed);
        positive("integration_step", parameters.integration_step);
    }

    auto steering_angles(double steering, Parameters const &p) -> std::array<double, 4> {
        double const tangent = std::tan(steering);
        double const offset = p.ackermann_ratio * p.track_front * tangent / (2.0 * (p.length_front + p.length_rear));
        return {std::atan2(tangent, 1.0 - offset), 0.0, std::atan2(tangent, 1.0 + offset), 0.0};
    }

    void set_rolling(State &state, double speed, Parameters const &p) {
        validate_parameters(p);
        if (!std::isfinite(speed) || speed < 0.0) {
            throw std::invalid_argument("Speed must be finite and nonnegative");
        }
        state = State{};
        state.car.vx = speed;
        state.wheel_angular_velocity.fill(speed / p.wheel_radius);
    }
}// namespace vehicle_model
