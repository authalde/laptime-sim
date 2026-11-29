#include "vehicle_model.hpp"

#include <cmath>
#include <cstdio>
#include <numeric>
#include <stdexcept>

using namespace vehicle_model;

static int failures = 0;
#define CHECK(cond)                                                                                                    \
    do {                                                                                                               \
        if (!(cond)) {                                                                                                 \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);                                                \
            ++failures;                                                                                                \
        }                                                                                                              \
    } while (0)
#define NEAR(a, b, tol) CHECK(std::abs((a) - (b)) <= (tol))

static void drive(State &s, Input const &in, Parameters const &p, double duration, double dt = 0.001) {
    int const n = static_cast<int>(std::round(duration / dt));
    for (int i = 0; i < n; ++i) {
        integrate(dt, s, in, p);
    }
}

static double sum(std::array<double, 4> const &a) {
    return std::accumulate(a.begin(), a.end(), 0.0);
}

static void standstill() {
    Parameters p;
    for (double torque : {0.0, -100.0}) {
        State s;
        Input in;
        in.torque_target.fill(torque);
        drive(s, in, p, 0.1);
        CHECK(s.car.vx == 0.0 && s.car.vy == 0.0 && s.car.yaw_rate == 0.0 && s.car.x == 0.0);
        NEAR(sum(s.wheel_normal_load), p.mass * 9.81, 1e-9);
    }
}

static void symmetric_launch() {
    Parameters p;
    State s;
    Input in;
    in.torque_target.fill(3.0);
    drive(s, in, p, 0.5);
    CHECK(s.car.vx > 1.0);
    NEAR(s.car.vy, 0.0, 1e-10);
    NEAR(s.car.yaw_rate, 0.0, 1e-10);
}

static void per_wheel_yaw_sign() {
    Parameters p;
    for (std::size_t i = 0; i < 4; ++i) {
        State s;
        set_rolling(s, 8.0, p);
        Input in;
        in.torque_target[i] = 2.0;
        drive(s, in, p, 0.02);
        CHECK(s.wheel_force_longitudinal[i] > 20.0);
        CHECK((i < 2 ? -1.0 : 1.0) * s.car.yaw_rate > 0.001);
    }
}

static void load_conservation_and_cornering() {
    Parameters p;
    State s;
    set_rolling(s, 10.0, p);
    Input in;
    in.steering_angle = 0.08;
    drive(s, in, p, 3.0);
    double const downforce = 0.5 * p.air_density * p.frontal_aera * s.car.vx * s.car.vx * p.downforce_coefficient;
    NEAR(sum(s.wheel_normal_load), p.mass * 9.81 + downforce, 1.0);
    CHECK(s.car.yaw_rate > 0.0);
    // left turn unloads the left wheels (FL=0, RL=1)
    CHECK(s.wheel_normal_load[0] < s.wheel_normal_load[2]);
    CHECK(s.wheel_normal_load[1] < s.wheel_normal_load[3]);
}

static void invalid_inputs_throw() {
    Parameters p;
    State s;
    Input in;
    bool thrown = false;
    try { integrate(-1.0, s, in, p); } catch (std::invalid_argument const &) { thrown = true; }
    CHECK(thrown);
    p.mass = -1;
    thrown = false;
    try { validate_parameters(p); } catch (std::invalid_argument const &) { thrown = true; }
    CHECK(thrown);
}

// Characterization of baseline behaviour (not a correctness claim): full-torque
// acceleration from standstill, used to see how the baseline limits top speed.
static void report_full_throttle() {
    Parameters p;
    State s;
    Input in;
    in.torque_target.fill(p.max_motor_torque);
    double t = 0.0;
    double t75 = -1.0;
    for (; t < 10.0; t += 0.001) {
        integrate(0.001, s, in, p);
        if (t75 < 0 && s.car.x >= 75.0) t75 = t;
    }
    std::printf("[baseline] full torque: v(10s)=%.1f m/s, 75 m in %.2f s\n", s.car.vx, t75);
}

int main() {
    standstill();
    symmetric_launch();
    per_wheel_yaw_sign();
    load_conservation_and_cornering();
    invalid_inputs_throw();
    report_full_throttle();
    std::printf(failures ? "%d FAILURES\n" : "all tests passed\n", failures);
    return failures != 0;
}
