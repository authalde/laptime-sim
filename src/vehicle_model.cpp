#include "vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

namespace vehicle_model {
    auto default_tire_profile() -> std::vector<TireLoadPoint> {
        // {load, {mu, b, c, e} longitudinal, {mu, b, c, e} lateral}
        return {
            {250.0, {2.95873, 40.99821, 1.53447, 0.0}, {2.70265, 13.94478, 1.49955, 0.00600}},
            {500.0, {2.97686, 43.93244, 1.53305, 0.0}, {2.60835, 12.50871, 1.49791, 0.01041}},
            {750.0, {2.99054, 42.55113, 1.53161, 0.0}, {2.51372, 10.61892, 1.49424, 0.01043}},
            {1080.0, {2.99684, 38.07477, 1.53042, 0.0}, {2.38835, 8.30061, 1.48446, 0.0}},
            {1500.0, {2.98735, 31.27327, 1.53461, 0.0}, {2.22853, 6.08040, 1.47784, 0.0}},
            {2000.0, {2.96181, 23.50238, 1.54664, 0.0}, {2.03508, 4.38198, 1.48075, 0.0}},
            {2500.0, {2.93695, 16.73532, 1.56606, 0.0}, {1.83678, 3.33409, 1.49929, 0.0}},
        };
    }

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

        positive("tire_road_factor", parameters.tire_road_factor);
        for (std::size_t i = 0; i < parameters.tire_profile.size(); ++i) {
            auto const &row = parameters.tire_profile[i];
            positive("tire_profile.normal_load", row.normal_load);
            for (TireCurve const *curve : {&row.longitudinal, &row.lateral}) {
                positive("tire_profile.mu", curve->mu);
                positive("tire_profile.b", curve->b);
                positive("tire_profile.c", curve->c);
                nonnegative("tire_profile.e", curve->e);
            }
            if (i > 0 && row.normal_load <= parameters.tire_profile[i - 1].normal_load) {
                throw std::invalid_argument("vehicle.tire_profile must be sorted by increasing normal_load");
            }
        }
        fraction("front_drive_power_fraction", parameters.front_drive_power_fraction);
        nonnegative("motor_torque_at_max_rpm", parameters.motor_torque_at_max_rpm);
        nonnegative("motor_torque_fade_start_rpm", parameters.motor_torque_fade_start_rpm);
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

    auto motor_loss(double motor_speed, bool enable_losses) -> MotorLoss {
        if (!enable_losses) {
            return {};
        }
        // V2.1 motor, about 510 V DC (loss points supplied by the team, from the motor data sheet simulation):
        // copper loss = factor * T^2 with a larger factor in field weakening, plus a speed-dependent loss.
        constexpr double speed_low = 13250.0, speed_middle = 14000.0, speed_high = 22500.0;
        constexpr double copper_low = 261.0 / (8.7 * 8.7);
        constexpr double copper_middle = 1889.0 / (22.8 * 22.8);
        constexpr double copper_high = 2081.0 / (15.0 * 15.0);
        constexpr double loss_low = 265.0, loss_middle = 315.0, loss_high = 303.0;
        double const rpm = std::abs(motor_speed) * 60.0 / (2.0 * std::numbers::pi);
        if (rpm >= speed_high) {
            return {copper_high, loss_high};
        }
        if (rpm >= speed_middle) {
            double const f = (rpm - speed_middle) / (speed_high - speed_middle);
            return {std::lerp(copper_middle, copper_high, f), std::lerp(loss_middle, loss_high, f)};
        }
        if (rpm >= speed_low) {
            double const f = (rpm - speed_low) / (speed_middle - speed_low);
            return {std::lerp(copper_low, copper_middle, f), std::lerp(loss_low, loss_middle, f)};
        }
        return {copper_low, loss_low * (rpm / speed_low) * (rpm / speed_low)};
    }

    auto motor_torque_envelope(double motor_speed, Parameters const &p) -> double {
        if (p.max_motor_speed <= 0.0) {
            return p.max_motor_torque;
        }
        double const to_rpm = 60.0 / (2.0 * std::numbers::pi);
        double const rpm = std::abs(motor_speed) * to_rpm;
        double const max_rpm = p.max_motor_speed * to_rpm;
        if (rpm <= p.motor_torque_fade_start_rpm) {
            return p.max_motor_torque;
        }
        if (rpm >= max_rpm) {
            return 0.0;
        }
        return std::lerp(p.max_motor_torque, p.motor_torque_at_max_rpm,
                         (rpm - p.motor_torque_fade_start_rpm) / (max_rpm - p.motor_torque_fade_start_rpm));
    }

    namespace {
        /** Torque per motor if `count` motors at the same speed share the electrical budget (envelope applied). */
        double torque_for_budget(double motor_speed, double budget_per_motor, Parameters const &p) {
            double const envelope = motor_torque_envelope(motor_speed, p);
            if (p.max_power_total <= 0.0) {
                return envelope;
            }
            auto const loss = motor_loss(motor_speed, p.enable_motor_losses);
            double const available = budget_per_motor - loss.speed_loss;
            if (available <= 0.0) {
                return 0.0;
            }
            double const w = std::abs(motor_speed);
            // solve w*T + copper*T^2 = available
            double const t = loss.copper_factor > 0.0
                                 ? (-w + std::sqrt(w * w + 4.0 * loss.copper_factor * available)) / (2.0 * loss.copper_factor)
                                 : available / std::max(w, 1e-9);
            return std::min(envelope, t);
        }
    }// namespace

    auto motor_drive_force(double speed, Parameters const &p) -> double {
        double const motor_speed = std::max(speed, 0.0) / p.wheel_radius * p.gear_ratio;
        double const front = torque_for_budget(motor_speed, p.max_power_total * p.front_drive_power_fraction / 2.0, p);
        double const rear = torque_for_budget(motor_speed, p.max_power_total * (1.0 - p.front_drive_power_fraction) / 2.0, p);
        return 2.0 * (front + rear) * p.gear_ratio * p.drivetrain_efficiency / p.wheel_radius;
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
