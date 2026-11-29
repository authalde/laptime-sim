// Generate the tire-limited g-g-v envelope from the transient double-track model.
//   make_envelope [out.csv]        (default envelope/default.csv)
// Uses the default vehicle_model::Parameters, so regenerate it whenever those change.
#include "lapsim.hpp"
#include "vehicle_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace vehicle_model;

constexpr double PI = 3.14159265358979323846;
constexpr double G = 9.81;

static double wrap(double a) {
    while (a > PI) a -= 2 * PI;
    while (a < -PI) a += 2 * PI;
    return a;
}

/** True if the car holds a circle of radius R at speed v for one settling lap and one measured lap. */
static bool holds_circle(Parameters const &p, double v, double R) {
    State s;
    set_rolling(s, v, p);
    Input in;
    double const wheelbase = p.length_front + p.length_rear;
    double const dt = 0.001;
    double const T = 2.0 * 2.0 * PI * R / v;
    double worst = 0.0, min_v = 1e9;
    for (double t = 0; t < T; t += dt) {
        double const dx = s.car.x, dy = s.car.y - R;
        double const radial = std::hypot(dx, dy) - R;
        double const heading_err = wrap(std::atan2(dy, dx) + PI / 2.0 - s.car.yaw);
        in.steering_angle = std::clamp(std::atan(wheelbase / R) + 0.15 * radial + 0.8 * heading_err, -0.6, 0.6);
        double const speed = std::hypot(s.car.vx, s.car.vy);
        in.torque_target.fill(std::clamp(100.0 * (v - speed), -p.max_motor_torque, p.max_motor_torque));
        integrate(dt, s, in, p);
        if (t > T / 2.0) {
            worst = std::max(worst, std::abs(radial));
            min_v = std::min(min_v, speed);
        }
    }
    return worst < 0.5 && min_v > v - 0.3;
}

static double max_lateral(Parameters p, double v) {
    // Only the tire limit counts here: unlimited drive, so that drag and the 80 kW limit cannot end the test early.
    p.max_motor_torque = 60.0;
    p.max_power_total = 0.0;
    p.max_motor_speed = 0.0;
    double lo = 0.3 * G;
    double hi = std::min(3.5 * G, v * v / 4.0);// radius >= 4 m (steering range)
    if (!holds_circle(p, v, v * v / lo)) return lo;
    if (holds_circle(p, v, v * v / hi)) return hi;
    for (int i = 0; i < 11; ++i) {
        double const mid = 0.5 * (lo + hi);
        (holds_circle(p, v, v * v / mid) ? lo : hi) = mid;
    }
    return lo;
}

/** Largest tire force per mass on a straight: ramp the same motor torque on all four wheels slowly up (or down for
 * braking) and keep the peak total longitudinal force. The ramp is slow compared to the wheel dynamics, so the force
 * follows the torque until the tires reach their peak; recording stops once the force has clearly dropped. */
static double max_tire_force(Parameters p, double v, double sign) {
    p.max_motor_torque = 300.0;
    p.max_power_total = 0.0;
    p.max_motor_speed = 0.0;
    State s;
    set_rolling(s, v, p);
    Input in;
    double best = 0.0;
    for (int k = 0; k < 300; ++k) {
        in.torque_target.fill(sign * 0.3 * k);// 300 Nm/s
        integrate(0.001, s, in, p);
        s.car.vx = v;// hold the speed: the measurement belongs to this speed, not to one a few m/s higher
        double force = 0.0;
        for (double f : s.wheel_force_longitudinal) force += f;
        force *= sign;
        best = std::max(best, force);
        if (best > 1.0 && force < 0.9 * best) break;
    }
    return best / p.mass;
}

int main(int argc, char **argv) {
    Parameters p;
    std::string const out = argc > 1 ? argv[1] : "envelope/default.csv";
    lapsim::Envelope e;
    // The slip controller and the 4 m minimum radius are not meaningful at very low speed, so the lowest
    // measured values (longitudinal from 6 m/s, lateral from 8 m/s) are held constant below that.
    for (double v = 2.0; v <= 32.0 + 1e-9; v += 2.0) {
        e.v.push_back(v);
        e.ay.push_back(v < 8.0 ? 0.0 : max_lateral(p, v));
        e.ax_acc.push_back(v < 6.0 ? 0.0 : max_tire_force(p, v, +1.0));
        e.ax_dec.push_back(v < 6.0 ? 0.0 : max_tire_force(p, v, -1.0));
        if (v >= 6.0) {
            std::printf("v=%4.0f  ay=%5.2f g  acc=%5.2f g  dec=%5.2f g\n", v, e.ay.back() / G, e.ax_acc.back() / G, e.ax_dec.back() / G);
            std::fflush(stdout);
        }
    }
    for (std::size_t i = 0; i < e.v.size() && e.v[i] < 8.0; ++i) e.ay[i] = e.ay[3];
    for (std::size_t i = 0; i < e.v.size() && e.v[i] < 6.0; ++i) {
        e.ax_acc[i] = e.ax_acc[2];
        e.ax_dec[i] = e.ax_dec[2];
    }
    lapsim::write_envelope_csv(e, out);
    std::printf("written %s\n", out.c_str());
}
