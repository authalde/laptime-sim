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
    if (argc > 2) p.tire_road_factor = std::atof(argv[2]);
    if (argc > 3) p.enable_motor_losses = std::atoi(argv[3]) != 0;
    std::printf("power=%.0f W  road factor=%.3f   (real car: 3.507 s, 34.4 m/s)\n", p.max_power_total, p.tire_road_factor);
    for (double target : {0.02, 0.03, 0.04, 0.05, 0.06, 0.08, 0.12}) {
        auto r = run(p, target, 200.0);
        std::printf("slip target %.2f -> t75 = %.3f s, v = %.1f m/s (%.0f km/h)\n", target, r.time, r.speed, r.speed * 3.6);
    }
}
