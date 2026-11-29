// Baseline: standalone port of the 7-DOF AWD double-track model from
// autonomous-system-26, branch feature/improve-simulator-model-AS-0 (see BASELINE_COMMIT).
// Dynamics are unchanged; ROS/Eigen/common::CarState dependencies were removed.
#ifndef LAPTIME_VEHICLE_MODEL_HPP
#define LAPTIME_VEHICLE_MODEL_HPP

#include <array>
#include <vector>

namespace vehicle_model {

    /** Reduced, symmetric Magic Formula curve: F = mu * load * sin(c * atan(b*s - e*(b*s - atan(b*s)))). */
    struct TireCurve {
        double mu{};// peak force / load
        double b{}, c{}, e{};
    };

    /** Longitudinal (slip ratio) and lateral (slip angle in rad) curves fitted at one wheel load. */
    struct TireLoadPoint {
        double normal_load{};// [N]
        TireCurve longitudinal, lateral;
    };

    /** Tire curves from the vehicle-dynamics team's MF6.1 set (68 kPa, zero camber), 7 loads from 250 to 2500 N.
     * Copied from config/simulation/simulation_parameters.yaml of autonomous-system-26, branch
     * feature/slip-controll-and-power-limiter-for-dual-track-model-AS-0. Test-rig values: scale with tire_road_factor. */
    auto default_tire_profile() -> std::vector<TireLoadPoint>;

    struct Parameters {
        double mass = 256;// [kg] car + 68 kg driver: 123 kg front + 133 kg rear (provided)
        double cornering_stiffness_front = 20000.0;// PLACEHOLDER [N/rad per axle], not measured
        double cornering_stiffness_rear = 20000.0;// PLACEHOLDER [N/rad per axle], not measured
        double inertia = 120;// [kg*m^2] PLACEHOLDER (~m*0.69^2), not measured
        double drag = 1.0;// drag coefficient (times frontal_aera)
        double rolling_resistance_coefficient = 0.015;// Crr, force = Crr * vertical load (assumed value, not measured)
        double length_front = 1.535 * 133.0 / 256.0;// [m] CG to front axle, from 123/133 kg axle weights
        double length_rear = 1.535 * 123.0 / 256.0;// [m] CG to rear axle
        double frontal_aera = 1.05;// [m^2]
        double max_motor_torque = 23.0;// [Nm] per motor, at the motor shaft (provided)
        double max_motor_speed = 22500.0 * 2.0 * 3.14159265358979323846 / 60.0;// [rad/s] rpm ceiling 22500 (provided); 0 disables
        double max_power_total = 80000.0;// [W] total mechanical limit over 4 motors (FS rule value); 0 disables
        double wheel_radius = 0.203;// [m]
        double gear_ratio = 13.72;// 3.43 * 4.0 (provided)

        double track_front = 1.2;// [m] (provided)
        double track_rear = 1.2;// [m] (provided)
        double cog_height = 0.25;// [m]
        double roll_balance_front = 0.5;

        double air_density = 1.2041;// [kg/m^3]
        double downforce_coefficient = 4.556;// F = 0.5*rho*frontal_aera*v^2*coef; fitted to ~800 N at 60 km/h (provided)
        double aero_balance_front = 0.5;
        double drag_height = 0.25;// [m]

        double wheel_inertia = 0.3;// [kg*m^2]
        double motor_inertia = 0.0002;// [kg*m^2], reflected through gear_ratio^2
        double drivetrain_efficiency = 1.0;

        /** Tire curves by wheel load, sorted ascending; the peak force scales with the actual wheel load.
         * If empty, the scalar parameters below (friction_coefficient, load_sensitivity, cornering stiffness and
         * tire_*) are used instead. */
        std::vector<TireLoadPoint> tire_profile = default_tire_profile();
        /** Road scaling of the test-rig peak forces (mu). FITTED to the skidpad and the 75 m run, see README. */
        double tire_road_factor = 0.58;
        // Fallback tire model, used only when tire_profile is empty:
        double friction_coefficient = 1.6;// mu at the static wheel load
        double load_sensitivity = 0.2;// relative mu drop per unit relative load increase; 0 disables
        double tire_b_longitudinal = 10.0;
        double tire_c_longitudinal = 1.65;
        double tire_e_longitudinal = 0.0;
        double tire_c_lateral = 1.3;
        double tire_e_lateral = 0.0;
        double slip_regularization_speed = 0.5;// [m/s]
        double ackermann_ratio = 1.0;// 0: parallel, 1: ideal Ackermann
        double integration_step = 0.0001;// [s] max RK4 substep
    };

    /** Planar CG state. Body-frame velocity and acceleration, world-frame pose. */
    struct CarState {
        double x{}, y{}, yaw{};// [m], [m], [rad]
        double vx{}, vy{}, yaw_rate{};// [m/s], [m/s], [rad/s]
        double ax{}, ay{};// physical body acceleration [m/s^2]
    };

    /** Wheel arrays are in FL, RL, FR, RR order. */
    struct State {
        CarState car;
        double omega_dot{};
        std::array<double, 4> wheel_angular_velocity{};// [rad/s] at the wheel
        std::array<double, 4> wheel_steering_angle{};// [rad]
        std::array<double, 4> wheel_normal_load{};// [N]
        std::array<double, 4> wheel_slip_ratio{};
        std::array<double, 4> wheel_slip_angle{};// [rad]
        std::array<double, 4> wheel_force_longitudinal{};// [N] wheel frame
        std::array<double, 4> wheel_force_lateral{};// [N] wheel frame
    };

    struct Input {
        std::array<double, 4> torque_target{0, 0, 0, 0};// motor-shaft torque [Nm], FL, RL, FR, RR
        double steering_angle{};// equivalent road-wheel steering [rad]
    };

    /** @throws std::invalid_argument for invalid parameters. */
    void validate_parameters(Parameters const &parameters);

    /** Wheel steering angles (FL, RL, FR, RR) from the equivalent steering angle. */
    auto steering_angles(double steering, Parameters const &p) -> std::array<double, 4>;

    /** Set a rolling state at the given forward speed with matching wheel speeds. */
    void set_rolling(State &state, double speed, Parameters const &p);

    /** Advance state by delta_time [s] with RK4 substepping.
     * @throws std::invalid_argument for invalid interval, inputs, state or parameters. */
    void integrate(double delta_time, State &state, Input const &input, Parameters const &parameters);

}// namespace vehicle_model
#endif
