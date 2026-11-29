#include "vehicle_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace vehicle_model {
    namespace {
        // Pose x/y/yaw, body vx/vy/yaw rate, wheel speeds {FL, RL, FR, RR}.
        /** Packed x/y/yaw, body vx/vy/yaw rate and four wheel speeds for RK4. */
        using IntegratedState = std::array<double, 10>;

        /** Evaluate the reduced tire Magic Formula.
         * @param slip Longitudinal slip ratio or slip angle.
         * @param b Stiffness factor.
         * @param c Shape factor.
         * @param d Peak force.
         * @param e Curvature factor.
         * @return Tire force magnitude with the sign of slip.
         */
        auto magic_formula(double slip, double b, double c, double d, double e) -> double {
            double const bs = b * slip;
            return d * std::sin(c * std::atan(bs - (e * (bs - std::atan(bs)))));
        }

        /** Scale the positive torques of one axle so that its drive power fits the budget [W]. */
        void limit_axle_power(std::array<double, 4> &torque, std::array<double, 4> const &speed, std::array<std::size_t, 2> axle,
                              double budget, bool losses) {
            double fixed = 0.0, shaft = 0.0, copper = 0.0;
            for (std::size_t i : axle) {
                auto const loss = motor_loss(speed.at(i), losses);
                if (torque.at(i) > 0.0) {
                    fixed += loss.speed_loss;
                    shaft += speed.at(i) * torque.at(i);
                    copper += loss.copper_factor * torque.at(i) * torque.at(i);
                } else {
                    // regeneration does not raise the allowance; only its losses count
                    fixed += std::max(0.0, speed.at(i) * torque.at(i) + loss.copper_factor * torque.at(i) * torque.at(i) + loss.speed_loss);
                }
            }
            double const available = std::max(0.0, budget - fixed);
            if (shaft + copper <= available) {
                return;
            }
            double scale = 0.0;
            if (available > 0.0) {
                scale = copper > 0.0 ? (-shaft + std::sqrt(shaft * shaft + 4.0 * copper * available)) / (2.0 * copper)
                                     : available / shaft;
            }
            for (std::size_t i : axle) {
                if (torque.at(i) > 0.0) {
                    torque.at(i) *= scale;
                }
            }
        }

        /** Commanded motor torques after the torque envelope and the power limit [Nm]. */
        auto limited_torques(IntegratedState const &q, Input const &input, Parameters const &p) -> std::array<double, 4> {
            std::array<double, 4> torque{}, speed{};
            for (std::size_t i = 0; i < 4; ++i) {
                speed.at(i) = std::max(q.at(6 + i) * p.gear_ratio, 0.0);
                torque.at(i) = std::clamp(input.torque_target.at(i), -p.max_motor_torque, motor_torque_envelope(speed.at(i), p));
            }
            if (p.max_power_total > 0.0) {
                limit_axle_power(torque, speed, {0, 2}, p.max_power_total * p.front_drive_power_fraction, p.enable_motor_losses);
                limit_axle_power(torque, speed, {1, 3}, p.max_power_total * (1.0 - p.front_drive_power_fraction), p.enable_motor_losses);
            }
            return torque;
        }

        /** Tire curves of one wheel at its current load (peak mu already scaled for the road). */
        struct WheelTire {
            TireCurve longitudinal, lateral;
        };

        auto wheel_tire(Parameters const &p, double load, bool front) -> WheelTire {
            auto const &profile = p.tire_profile;
            if (profile.empty()) {
                // scalar fallback: mu falls linearly with load, lateral stiffness from the axle stiffness
                double const wheelbase = p.length_front + p.length_rear;
                double const static_wheel_load = p.mass * 9.81 / 4.0;
                double const mu = p.friction_coefficient *
                                  std::max(0.3, 1.0 - p.load_sensitivity * (load / static_wheel_load - 1.0));
                double const static_load = p.mass * 9.81 * (front ? p.length_rear : p.length_front) / (2.0 * wheelbase);
                double const stiffness = (front ? p.cornering_stiffness_front : p.cornering_stiffness_rear) / 2.0;
                return {{mu, p.tire_b_longitudinal, p.tire_c_longitudinal, p.tire_e_longitudinal},
                        {mu, stiffness / (p.tire_c_lateral * p.friction_coefficient * static_load), p.tire_c_lateral,
                         p.tire_e_lateral}};
            }
            auto lerp = [](TireCurve const &a, TireCurve const &b, double f) {
                return TireCurve{std::lerp(a.mu, b.mu, f), std::lerp(a.b, b.b, f), std::lerp(a.c, b.c, f), std::lerp(a.e, b.e, f)};
            };
            WheelTire tire;
            auto upper = std::lower_bound(profile.begin(), profile.end(), load, [](TireLoadPoint const &row, double value) {
                return row.normal_load < value;
            });
            if (upper == profile.begin()) {
                tire = {upper->longitudinal, upper->lateral};
            } else if (upper == profile.end()) {
                tire = {profile.back().longitudinal, profile.back().lateral};
            } else {
                auto lower = std::prev(upper);
                double const f = (load - lower->normal_load) / (upper->normal_load - lower->normal_load);
                tire = {lerp(lower->longitudinal, upper->longitudinal, f), lerp(lower->lateral, upper->lateral, f)};
            }
            tire.longitudinal.mu *= p.tire_road_factor;
            tire.lateral.mu *= p.tire_road_factor;
            return tire;
        }

        /** Create an intermediate RK state.
         * @param state Packed state.
         * @param derivative Packed state derivative.
         * @param step Integration increment [s].
         * @return Shifted packed state.
         */
        auto shifted(IntegratedState const &state, IntegratedState const &derivative, double step) -> IntegratedState {
            IntegratedState result{};
            for (std::size_t i = 0; i < state.size(); ++i) {
                result.at(i) = state.at(i) + step * derivative.at(i);
            }
            return result;
        }

        /** Enforce forward-only motion and remove numerical velocity residue.
         * @param state Packed state updated in place.
         */
        void project_forward_motion(IntegratedState &state) {
            state[3] = std::max(0.0, state[3]);
            for (std::size_t i = 6; i < state.size(); ++i) {
                state.at(i) = std::max(0.0, state.at(i));
            }
            // Damped motion approaches zero asymptotically. Remove numerical residue
            // well below measurable speeds before it produces floating-point underflow.
            for (std::size_t i = 3; i < state.size(); ++i) {
                if (std::abs(state.at(i)) < 1e-12) {
                    state.at(i) = 0.0;
                }
            }
        }

        /** Calculate quasistatic wheel normal loads.
         * @param q Packed vehicle state.
         * @param acceleration Physical CG acceleration in body coordinates [m/s^2].
         * @param p Vehicle parameters.
         * @return Nonnegative wheel loads in FL, RL, FR, RR order [N].
         */
        auto normal_loads(IntegratedState const &q, std::array<double, 2> const &acceleration, Parameters const &p)
            -> std::array<double, 4> {
            double const wheelbase = p.length_front + p.length_rear;
            double const aero = 0.5 * p.air_density * p.frontal_aera * q[3] * q[3];
            double const downforce = aero * p.downforce_coefficient;
            double const drag = aero * p.drag;
            double const total = (p.mass * 9.81) + downforce;
            double const transfer = (p.mass * acceleration[0] * p.cog_height + drag * p.drag_height) / wheelbase;

            double const front = std::clamp(
                (p.mass * 9.81 * p.length_rear / wheelbase) + (p.aero_balance_front * downforce) - transfer,
                0.0,
                total
            );
            double const rear = total - front;

            double const roll_moment = p.mass * acceleration[1] * p.cog_height;

            double const lateral_front =
                std::clamp(p.roll_balance_front * roll_moment / p.track_front, -front / 2.0, front / 2.0);
            double const lateral_rear =
                std::clamp((1.0 - p.roll_balance_front) * roll_moment / p.track_rear, -rear / 2.0, rear / 2.0);

            // A left turn unloads the left wheels. Clipping preserves each axle's total load.
            return {
                (front / 2.0) - lateral_front,
                (rear / 2.0) - lateral_rear,
                (front / 2.0) + lateral_front,
                (rear / 2.0) + lateral_rear
            };
        }

        /** Evaluate continuous dynamics at an RK stage.
         * @param q Packed integration state.
         * @param p Vehicle parameters.
         * @param output Named state receiving wheel diagnostics.
         * @param input Steering and motor-shaft torque commands.
         * @param loads Normal loads fixed over the current substep [N].
         * @param angles Individual wheel steering angles [rad].
         * @return Packed state derivative.
         */
        auto evaluate(
            IntegratedState const &q,
            Parameters const &p,
            State &output,
            Input const &input,
            std::array<double, 4> const &loads,
            std::array<double, 4> const &angles
        ) -> IntegratedState {
            std::array<double, 4> const x{p.length_front, -p.length_rear, p.length_front, -p.length_rear};
            std::array<double, 4> const
                y{p.track_front / 2.0, p.track_rear / 2.0, -p.track_front / 2.0, -p.track_rear / 2.0};

            double const inertia = p.wheel_inertia + (p.gear_ratio * p.gear_ratio * p.motor_inertia);

            // Rolling resistance: constant Crr * vertical load, faded out near standstill.
            double const total_load = std::accumulate(loads.begin(), loads.end(), 0.0);
            double const rolling = p.rolling_resistance_coefficient * total_load * std::tanh(q[3] / 0.1);
            double fx = -rolling - (0.5 * p.air_density * p.drag * p.frontal_aera * q[3] * std::abs(q[3]));
            double fy = 0.0;

            double yaw_moment = 0.0;
            IntegratedState derivative{};
            auto const motor_torques = limited_torques(q, input, p);

            for (std::size_t i = 0; i < 4; ++i) {
                double const cosine = std::cos(angles.at(i));
                double const sine = std::sin(angles.at(i));
                double const vx = q[3] - (q[5] * y.at(i));
                double const vy = q[4] + (q[5] * x.at(i));
                double const wheel_vx = (cosine * vx) + (sine * vy);
                double const wheel_vy = (-sine * vx) + (cosine * vy);
                double const denominator = std::max(std::abs(wheel_vx), p.slip_regularization_speed);
                double const slip = (p.wheel_radius * q.at(6 + i) - wheel_vx) / denominator;
                double const alpha = std::atan2(wheel_vy, denominator);
                bool const front = (i % 2 == 0);
                auto const tire = wheel_tire(p, loads.at(i), front);
                double const peak_x = tire.longitudinal.mu * loads.at(i);
                double const peak_y = tire.lateral.mu * loads.at(i);

                // Combined slip: normalised curves share one friction ellipse, with separate peaks per direction.
                double const nx = magic_formula(slip, tire.longitudinal.b, tire.longitudinal.c, 1.0, tire.longitudinal.e);
                double const ny = -magic_formula(alpha, tire.lateral.b, tire.lateral.c, 1.0, tire.lateral.e);
                double const ellipse = std::max(1.0, std::hypot(nx, ny));
                double const wheel_fx = peak_x * nx / ellipse;
                double const wheel_fy = peak_y * ny / ellipse;

                double const body_fx = (cosine * wheel_fx) - (sine * wheel_fy);
                double const body_fy = (sine * wheel_fx) + (cosine * wheel_fy);
                fx += body_fx;
                fy += body_fy;
                yaw_moment += x.at(i) * body_fy - y.at(i) * body_fx;

                // Limit each motor at its shaft, before applying gearing and efficiency.
                double const motor_torque = motor_torques.at(i);
                double const efficiency = motor_torque >= 0.0 ? p.drivetrain_efficiency : 1.0 / p.drivetrain_efficiency;
                double const drive_torque = p.gear_ratio * efficiency * motor_torque;

                derivative.at(6 + i) = (drive_torque - p.wheel_radius * wheel_fx) / inertia;
                if (q.at(6 + i) <= 0.0 && derivative.at(6 + i) < 0.0) {
                    derivative.at(6 + i) = 0.0;// braking can lock a wheel, but cannot drive it backwards
                }

                output.wheel_slip_ratio.at(i) = slip;
                output.wheel_slip_angle.at(i) = alpha;
                output.wheel_force_longitudinal.at(i) = wheel_fx;
                output.wheel_force_lateral.at(i) = wheel_fy;
            }

            derivative[0] = std::cos(q[2]) * q[3] - std::sin(q[2]) * q[4];
            derivative[1] = std::sin(q[2]) * q[3] + std::cos(q[2]) * q[4];
            derivative[2] = q[5];
            derivative[3] = fx / p.mass + q[5] * q[4];
            derivative[4] = fy / p.mass - q[5] * q[3];
            derivative[5] = yaw_moment / p.inertia;

            if (q[3] <= 0.0 && derivative[3] < 0.0) {
                derivative[3] = 0.0;
            }
            return derivative;
        }
    }// namespace


    namespace {
        void validate_step(double delta_time, State const &state, Input const &input, Parameters const &parameters) {
            if (!std::isfinite(delta_time) || delta_time < 0.0) {
                throw std::invalid_argument("Vehicle delta_time must be finite and nonnegative");
            }
            if (delta_time == 0.0) {
                return;
            }
            validate_parameters(parameters);
            if (!std::isfinite(input.steering_angle) || std::abs(input.steering_angle) >= 1.0) {
                throw std::invalid_argument("Vehicle steering angle must be finite and within (-1, 1) rad");
            }
            for (double const torque : input.torque_target) {
                if (!std::isfinite(torque)) {
                    throw std::invalid_argument("Vehicle motor torques must be finite");
                }
            }
            auto const &c = state.car;
            bool finite = std::isfinite(c.x) && std::isfinite(c.y) && std::isfinite(c.yaw) && std::isfinite(c.vx) &&
                          std::isfinite(c.vy) && std::isfinite(c.yaw_rate) && std::isfinite(c.ax) &&
                          std::isfinite(c.ay);
            for (double const w : state.wheel_angular_velocity) {
                finite = finite && std::isfinite(w);
            }
            if (!finite) {
                throw std::invalid_argument("Vehicle state must be finite");
            }
        }
    }// namespace

    void integrate(double delta_time, State &state, Input const &input, Parameters const &parameters) {
        validate_step(delta_time, state, input, parameters);
        if (delta_time == 0.0) {
            return;
        }

        IntegratedState q{
            state.car.x,
            state.car.y,
            state.car.yaw,
            state.car.vx,
            state.car.vy,
            state.car.yaw_rate,
            state.wheel_angular_velocity[0],
            state.wheel_angular_velocity[1],
            state.wheel_angular_velocity[2],
            state.wheel_angular_velocity[3]
        };

        project_forward_motion(q);
        auto const angles = steering_angles(input.steering_angle, parameters);
        std::array<double, 2> physical_acceleration{state.car.ax, state.car.ay};
        double elapsed = 0.0;

        IntegratedState derivative{};
        while (elapsed < delta_time) {
            auto const loads = normal_loads(q, physical_acceleration, parameters);
            double const max_load = *std::max_element(loads.begin(), loads.end());
            double const wheel_inertia =
                parameters.wheel_inertia + (parameters.gear_ratio * parameters.gear_ratio * parameters.motor_inertia);
            double stiffest = parameters.tire_b_longitudinal * parameters.tire_c_longitudinal * parameters.friction_coefficient;
            if (!parameters.tire_profile.empty()) {
                stiffest = 0.0;
                for (auto const &row : parameters.tire_profile) {
                    stiffest = std::max(stiffest, row.longitudinal.b * row.longitudinal.c * row.longitudinal.mu * parameters.tire_road_factor);
                }
            }
            double const slope = stiffest * max_load;
            // Conservative stability bound for the stiff wheel/tire coupling near zero slip.
            double const stable_step =
                0.5 * std::max(std::abs(q[3]), parameters.slip_regularization_speed) /
                (std::max(slope, 1.0) *
                 (parameters.wheel_radius * parameters.wheel_radius / wheel_inertia + 4.0 / parameters.mass));
            double const step = std::min({parameters.integration_step, stable_step, delta_time - elapsed});

            auto const k1 = evaluate(q, parameters, state, input, loads, angles);
            auto const k2 = evaluate(shifted(q, k1, step / 2.0), parameters, state, input, loads, angles);
            auto const k3 = evaluate(shifted(q, k2, step / 2.0), parameters, state, input, loads, angles);
            auto const k4 = evaluate(shifted(q, k3, step), parameters, state, input, loads, angles);

            for (std::size_t i = 0; i < q.size(); ++i) {
                q.at(i) += step * (k1.at(i) + 2.0 * k2.at(i) + 2.0 * k3.at(i) + k4.at(i)) / 6.0;
            }

            project_forward_motion(q);
            derivative = evaluate(q, parameters, state, input, loads, angles);
            physical_acceleration = {derivative[3] - (q[5] * q[4]), derivative[4] + (q[5] * q[3])};
            state.wheel_normal_load = loads;
            elapsed += step;
        }

        auto &car = state.car;
        car.x = q[0];
        car.y = q[1];
        car.yaw = q[2];
        car.vx = q[3];
        car.vy = q[4];
        car.yaw_rate = q[5];
        state.omega_dot = derivative[5];
        car.ax = derivative[3] - (q[5] * q[4]);
        car.ay = derivative[4] + (q[5] * q[3]);
        state.wheel_steering_angle = angles;
        std::copy(q.begin() + 6, q.end(), state.wheel_angular_velocity.begin());
    }

}// namespace vehicle_model
