// 75 m acceleration event with a simple per-wheel slip controller (launch control).
#include "vehicle_model.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>

using namespace vehicle_model;

struct Result {
    double time;
    double speed;
};

static Result run(Parameters const &p, double slip_target, double gain) {
    State s;
    Input in;
    double t = 0.0;
    while (s.car.x < 75.0 && t < 15.0) {
        for (int i = 0; i < 4; ++i) {
            double const excess = s.wheel_slip_ratio[i] - slip_target;
            in.torque_target[i] = std::clamp(p.max_motor_torque - gain * std::max(excess, 0.0), 0.0, p.max_motor_torque);
        }
        integrate(0.001, s, in, p);
        t += 0.001;
    }
    return {t, s.car.vx};
}

int main(int argc, char **argv) {
    Parameters p;
    if (argc > 1) p.max_power_total = std::atof(argv[1]);
    if (argc > 2) p.friction_coefficient = std::atof(argv[2]);
    std::printf("power=%.0f W  mu=%.2f   (real car: 3.507 s, 34.4 m/s)\n", p.max_power_total, p.friction_coefficient);
    for (double target : {0.05, 0.08, 0.10, 0.12, 0.15, 0.20}) {
        auto r = run(p, target, 200.0);
        std::printf("slip target %.2f -> t75 = %.3f s, v = %.1f m/s (%.0f km/h)\n", target, r.time, r.speed, r.speed * 3.6);
    }
}
