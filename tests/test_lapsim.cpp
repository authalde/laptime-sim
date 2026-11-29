#include "lapsim.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>

using namespace lapsim;

static int failures = 0;
#define CHECK(cond)                                                                                                    \
    do {                                                                                                               \
        if (!(cond)) {                                                                                                 \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);                                                \
            ++failures;                                                                                                \
        }                                                                                                              \
    } while (0)
#define NEAR(a, b, tol) CHECK(std::abs((a) - (b)) <= (tol))

// The analytic point-mass fallback (no envelope) is no longer calibrated against the transient model, which now uses
// the team's tire table. These values only guard against accidental changes of the fallback.
static void analytic_fallback_regression() {
    SolverParameters p;
    NEAR(solve(straight(75.0, 0.1), p).lap_time, 3.487, 0.03);
    NEAR(solve(circle(9.125, 0.25), p).lap_time, 4.817, 0.03);
}

static void speed_never_exceeds_limits() {
    SolverParameters p;
    auto const r = solve(straight(300.0, 0.25), p);
    double const vtop = p.vehicle.max_motor_speed / p.vehicle.gear_ratio * p.vehicle.wheel_radius;
    CHECK(r.v.front() == 0.0);
    for (std::size_t i = 1; i < r.v.size(); ++i) {
        CHECK(r.v[i] <= vtop + 1e-9);
        CHECK(r.v[i] >= r.v[i - 1] - 1e-9);// flat-out straight only ever speeds up
    }
}

static void resampled_circle_has_right_curvature() {
    std::vector<Point> pts;
    for (int i = 0; i < 72; ++i) pts.push_back({20.0 * std::cos(i * 0.0872665), 20.0 * std::sin(i * 0.0872665)});
    auto const t = make_track(pts, true, 1.0);
    NEAR(t.curvature[10], 1.0 / 20.0, 1e-3);
    NEAR(t.ds * static_cast<double>(t.s.size()), 2.0 * 3.14159265 * 20.0, 0.5);
}

static void braking_before_a_hairpin_is_physical() {
    // straight into a 15 m radius half circle, then a straight again
    std::vector<Point> pts;
    for (int i = 0; i <= 150; ++i) pts.push_back({static_cast<double>(i), 0.0});
    for (int i = 1; i <= 36; ++i) {
        double const a = i * 3.14159265 / 36.0;
        pts.push_back({150.0 + 15.0 * std::sin(a), 15.0 - 15.0 * std::cos(a)});
    }
    for (int i = 1; i <= 100; ++i) pts.push_back({150.0 - i, 30.0});
    SolverParameters p;
    auto const r = solve(make_track(pts, false, 1.0), p);
    double vmin = 1e9, vmax = 0.0;
    for (double v : r.v) { vmin = std::min(vmin, v); vmax = std::max(vmax, v); }
    CHECK(vmin >= 0.0);
    CHECK(r.v[149] < r.v[100]);// slowing down before the hairpin
    CHECK(r.lap_time > 10.0 && r.lap_time < 30.0);
    // decel into the corner stays below what tires can give at this speed (about 3 g)
    for (std::size_t i = 1; i < r.v.size(); ++i) {
        double const a = (r.v[i - 1] * r.v[i - 1] - r.v[i] * r.v[i]) / 2.0;
        CHECK(a < 3.0 * 9.81);
    }
}

static void synthetic_envelope_gives_analytic_circle_time() {
    SolverParameters p;
    p.envelope = Envelope{{2.0, 40.0}, {15.0, 15.0}, {12.0, 12.0}, {15.0, 15.0}};
    // constant 15 m/s^2: v = sqrt(ay R), lap = 2 pi R / v
    double const R = 12.0;
    double const expected = 2.0 * 3.14159265 * R / std::sqrt(15.0 * R);
    NEAR(solve(circle(R, 0.25), p).lap_time, expected, 0.02);
}

static void envelope_interpolation_clamps() {
    std::vector<double> x{10.0, 20.0}, y{1.0, 3.0};
    NEAR(Envelope::interp(x, y, 15.0), 2.0, 1e-12);
    NEAR(Envelope::interp(x, y, 5.0), 1.0, 1e-12);
    NEAR(Envelope::interp(x, y, 99.0), 3.0, 1e-12);
}

static void generated_envelope_matches_transient_circles() {
    std::ifstream f("envelope/default.csv");
    if (!f) { std::printf("skip: envelope/default.csv missing\n"); return; }
    SolverParameters p;
    p.envelope = read_envelope_csv("envelope/default.csv");
    NEAR(solve(circle(9.125, 0.25), p).lap_time, 4.778, 0.06);// transient model, skidpad (real 4.779 s)
    NEAR(solve(circle(20.0, 0.25), p).lap_time, 6.793, 0.08);// transient model, R = 20 m
    NEAR(solve(circle(40.0, 0.25), p).lap_time, 8.976, 0.10);// transient model, R = 40 m
}

int main() {
    synthetic_envelope_gives_analytic_circle_time();
    envelope_interpolation_clamps();
    generated_envelope_matches_transient_circles();
    analytic_fallback_regression();
    speed_never_exceeds_limits();
    resampled_circle_has_right_curvature();
    braking_before_a_hairpin_is_physical();
    std::printf(failures ? "%d FAILURES\n" : "lapsim tests passed\n", failures);
    return failures != 0;
}
