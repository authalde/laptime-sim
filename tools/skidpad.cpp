// Steady-state skidpad: find the highest speed the model can hold on the FSG path circle.
// FSG skidpad driving path: 18.25 m diameter (R = 9.125 m), left circle driven counter-clockwise here.
#include "vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

using namespace vehicle_model;

double R = 9.125;
constexpr double PI = 3.14159265358979323846;

static double wrap(double a) {
    while (a > PI) a -= 2 * PI;
    while (a < -PI) a += 2 * PI;
    return a;
}

// Returns true if the car holds the circle at target speed for 3 laps (max radial error < 0.5 m, speed reached).
static bool holds(Parameters const &p, double v_target, double &worst_err) {
    State s;
    set_rolling(s, v_target, p);
    s.car.y = 0.0;// start on the path at angle -90 deg from the centre (0, R), heading +x
    Input in;
    double const wheelbase = p.length_front + p.length_rear;
    double const dt = 0.001;
    double const T = 3.0 * 2.0 * PI * R / v_target;
    worst_err = 0.0;
    double min_v = 1e9;
    for (double t = 0; t < T; t += dt) {
        double const dx = s.car.x, dy = s.car.y - R;
        double const radial = std::hypot(dx, dy) - R;// >0: outside the circle
        double const tangent = std::atan2(dy, dx) + PI / 2.0;
        double const heading_err = wrap(tangent - s.car.yaw);
        double const delta = std::atan(wheelbase / R) + 0.15 * radial + 0.8 * heading_err;
        in.steering_angle = std::clamp(delta, -0.6, 0.6);
        double const v = std::hypot(s.car.vx, s.car.vy);
        double const torque = std::clamp(15.0 * (v_target - v), -p.max_motor_torque, p.max_motor_torque);
        in.torque_target.fill(torque);
        integrate(dt, s, in, p);
        if (t > T / 3.0) {// ignore the first lap as settling
            worst_err = std::max(worst_err, std::abs(radial));
            min_v = std::min(min_v, v);
        }
    }
    return worst_err < 0.5 && min_v > v_target - 0.3;
}

int main(int argc, char **argv) {
    Parameters p;
    if (argc > 1) p.friction_coefficient = std::atof(argv[1]);
    if (argc > 2) p.cornering_stiffness_front = std::atof(argv[2]);
    if (argc > 3) p.cornering_stiffness_rear = std::atof(argv[3]);
    if (argc > 4) R = std::atof(argv[4]);
    double best = 0.0, err = 0.0;
    for (double v = 6.0; v <= 45.0; v += 0.1) {
        if (holds(p, v, err)) best = v;
        else if (best > 0.0 && v > best + 0.5) break;
    }
    std::printf("mu=%.2f Caf=%.0f Car=%.0f -> v=%.1f m/s, ay=%.2f g, lap %.3f s   (skidpad R=9.125: real 4.779 s, 1.61 g; R=%.1f)\n",
                p.friction_coefficient, p.cornering_stiffness_front, p.cornering_stiffness_rear, best,
                best * best / R / 9.81, 2 * PI * R / best, R);
}
