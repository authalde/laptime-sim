#include "lapsim.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace lapsim {
    namespace {
        constexpr double g = 9.81;
        constexpr double pi = 3.14159265358979323846;

        /** Vehicle quantities at speed v, derived from the shared vehicle parameters. */
        struct Car {
            vehicle_model::Parameters const &p;
            double grip_lat, grip_lon;

            double normal_load(double v) const {
                return p.mass * g + 0.5 * p.air_density * p.frontal_aera * v * v * p.downforce_coefficient;
            }
            double mu(double v) const {
                double const rel = normal_load(v) / (p.mass * g);
                return p.friction_coefficient * std::max(0.3, 1.0 - p.load_sensitivity * (rel - 1.0));
            }
            double drag(double v) const { return 0.5 * p.air_density * p.drag * p.frontal_aera * v * v; }
            double rolling(double v) const { return p.rolling_resistance_coefficient * normal_load(v); }
            double resistance(double v) const { return drag(v) + rolling(v); }
            double lateral_limit(double v) const { return grip_lat * mu(v) * normal_load(v) / p.mass; }// [m/s^2]
            double top_speed() const { return p.max_motor_speed > 0.0 ? p.max_motor_speed / p.gear_ratio * p.wheel_radius : 80.0; }
            /** Rotating inertia of wheels and motors as equivalent mass [kg]. */
            double rotating_mass() const {
                return 4.0 * (p.wheel_inertia + p.gear_ratio * p.gear_ratio * p.motor_inertia) /
                       (p.wheel_radius * p.wheel_radius);
            }
            /** Drive force from the motors at speed v (torque limit, then power limit) [N]. */
            double drive_force(double v) const {
                double force = 4.0 * p.max_motor_torque * p.gear_ratio * p.drivetrain_efficiency / p.wheel_radius;
                if (p.max_power_total > 0.0) {
                    force = std::min(force, p.max_power_total * p.drivetrain_efficiency / std::max(v, 0.1));
                }
                return force;
            }
            /** Share of the tire force budget left for the longitudinal direction (friction ellipse). */
            double ellipse(double v, double curvature) const {
                double const ratio = v * v * curvature / lateral_limit(v);
                return std::sqrt(std::max(0.0, 1.0 - ratio * ratio));
            }
            double accel(double v, double curvature) const {
                double const traction = grip_lon * mu(v) * normal_load(v) * ellipse(v, curvature);
                double const by_power = (drive_force(v) - resistance(v)) / (p.mass + rotating_mass());
                double const by_traction = (traction - resistance(v)) / p.mass;
                return std::min(by_power, by_traction);
            }
            double decel(double v, double curvature) const {
                return (grip_lon * mu(v) * normal_load(v) * ellipse(v, curvature) + resistance(v)) / p.mass;
            }
            /** Highest speed at which the lateral grip carries the curvature. */
            double corner_speed(double curvature) const {
                double const vmax = top_speed();
                if (curvature <= 1e-9 || vmax * vmax * curvature <= lateral_limit(vmax)) {
                    return vmax;
                }
                double lo = 0.0, hi = vmax;
                for (int i = 0; i < 60; ++i) {
                    double const mid = 0.5 * (lo + hi);
                    (mid * mid * curvature <= lateral_limit(mid) ? lo : hi) = mid;
                }
                return lo;
            }
        };

        double curvature_at(Point a, Point b, Point c) {
            double const area2 = std::abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
            double const ab = std::hypot(b.x - a.x, b.y - a.y), bc = std::hypot(c.x - b.x, c.y - b.y),
                         ca = std::hypot(a.x - c.x, a.y - c.y);
            double const denom = ab * bc * ca;
            return denom > 0.0 ? 2.0 * area2 / denom : 0.0;
        }
    }// namespace

    auto make_track(std::vector<Point> const &points, bool closed, double ds) -> Track {
        if (points.size() < 3 || !(ds > 0.0)) {
            throw std::invalid_argument("track needs at least 3 points and a positive spacing");
        }
        std::vector<Point> poly = points;
        if (closed) poly.push_back(points.front());
        std::vector<double> arc{0.0};
        for (std::size_t i = 1; i < poly.size(); ++i) {
            arc.push_back(arc.back() + std::hypot(poly[i].x - poly[i - 1].x, poly[i].y - poly[i - 1].y));
        }
        double const length = arc.back();
        std::size_t const n = static_cast<std::size_t>(std::floor(length / ds));
        if (n < 3) throw std::invalid_argument("track shorter than three spacings");
        double const step = closed ? length / static_cast<double>(n) : ds;
        std::size_t const count = closed ? n : n + 1;

        std::vector<Point> pts;
        std::size_t seg = 1;
        for (std::size_t i = 0; i < count; ++i) {
            double const target = static_cast<double>(i) * step;
            while (seg + 1 < arc.size() && arc[seg] < target) ++seg;
            double const f = (target - arc[seg - 1]) / std::max(arc[seg] - arc[seg - 1], 1e-12);
            pts.push_back({poly[seg - 1].x + f * (poly[seg].x - poly[seg - 1].x),
                           poly[seg - 1].y + f * (poly[seg].y - poly[seg - 1].y)});
        }

        Track track;
        track.closed = closed;
        track.ds = step;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            track.s.push_back(static_cast<double>(i) * step);
            if (closed) {
                track.curvature.push_back(curvature_at(pts[(i + pts.size() - 1) % pts.size()], pts[i], pts[(i + 1) % pts.size()]));
            } else if (i == 0 || i + 1 == pts.size()) {
                track.curvature.push_back(0.0);
            } else {
                track.curvature.push_back(curvature_at(pts[i - 1], pts[i], pts[i + 1]));
            }
        }
        return track;
    }

    auto read_points_csv(std::string const &path) -> std::vector<Point> {
        std::ifstream in(path);
        if (!in) throw std::runtime_error("cannot open " + path);
        std::vector<Point> points;
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::replace(line.begin(), line.end(), ';', ',');
            std::istringstream ss(line);
            std::string a, b;
            if (!std::getline(ss, a, ',') || !std::getline(ss, b, ',')) continue;
            try {
                points.push_back({std::stod(a), std::stod(b)});
            } catch (std::exception const &) {// header line
            }
        }
        return points;
    }

    auto straight(double length, double ds) -> Track {
        Track t;
        t.ds = ds;
        for (double s = 0.0; s <= length + 1e-9; s += ds) {
            t.s.push_back(s);
            t.curvature.push_back(0.0);
        }
        return t;
    }

    auto circle(double radius, double ds) -> Track {
        Track t;
        t.closed = true;
        std::size_t const n = static_cast<std::size_t>(std::round(2.0 * pi * radius / ds));
        t.ds = 2.0 * pi * radius / static_cast<double>(n);
        for (std::size_t i = 0; i < n; ++i) {
            t.s.push_back(static_cast<double>(i) * t.ds);
            t.curvature.push_back(1.0 / radius);
        }
        return t;
    }

    auto solve(Track const &track, SolverParameters const &sp) -> Result {
        vehicle_model::validate_parameters(sp.vehicle);
        Car const car{sp.vehicle, sp.grip_scale_lateral, sp.grip_scale_longitudinal};
        std::size_t const n = track.s.size();
        double const ds = track.ds;

        std::vector<double> limit(n), v(n);
        for (std::size_t i = 0; i < n; ++i) limit[i] = car.corner_speed(track.curvature[i]);
        v = limit;
        if (!track.closed) v[0] = 0.0;

        // Forward (traction/power) and backward (braking) passes; two sweeps cover the closed-loop wrap.
        int const sweeps = track.closed ? 2 : 1;
        auto next = [&](std::size_t i) { return (i + 1) % n; };
        auto prev = [&](std::size_t i) { return (i + n - 1) % n; };
        for (int sweep = 0; sweep < sweeps; ++sweep) {
            for (std::size_t k = 0; k < (track.closed ? n : n - 1); ++k) {
                std::size_t const i = track.closed ? (k + (sweep == 0 ? 0 : 0)) % n : k;
                std::size_t const j = next(i);
                double const a = car.accel(v[i], track.curvature[i]);
                double const reach = std::sqrt(std::max(0.0, v[i] * v[i] + 2.0 * a * ds));
                v[j] = std::min({v[j], limit[j], reach});
            }
            for (std::size_t k = 0; k < (track.closed ? n : n - 1); ++k) {
                std::size_t const j = track.closed ? (n - 1 - k) % n : n - 1 - k;
                std::size_t const i = track.closed ? prev(j) : j - 1;
                double const b = car.decel(v[j], track.curvature[j]);
                double const reach = std::sqrt(v[j] * v[j] + 2.0 * b * ds);
                v[i] = std::min({v[i], limit[i], reach});
            }
        }

        Result r;
        r.s = track.s;
        r.v = v;
        r.t.assign(n, 0.0);
        double t = 0.0;
        std::size_t const segments = track.closed ? n : n - 1;
        for (std::size_t i = 0; i < segments; ++i) {
            r.t[i] = t;
            double const sum = v[i] + v[next(i)];
            t += sum > 1e-9 ? 2.0 * ds / sum : 0.0;
        }
        if (!track.closed) r.t[n - 1] = t;
        r.lap_time = t;
        return r;
    }
}// namespace lapsim
