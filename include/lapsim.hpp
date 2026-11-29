// Quasi-steady-state point-mass lap time solver using the vehicle_model::Parameters of the transient model.
#ifndef LAPTIME_LAPSIM_HPP
#define LAPTIME_LAPSIM_HPP

#include "vehicle_model.hpp"

#include <optional>
#include <string>
#include <vector>

namespace lapsim {

    struct Point {
        double x{}, y{};
    };

    /** Uniformly resampled centreline with curvature. */
    struct Track {
        bool closed{};
        double ds{};// spacing [m]
        std::vector<double> s;// arc length [m]
        std::vector<double> curvature;// |kappa| [1/m]
    };

    /** Resample a polyline to spacing ds and compute |curvature| (three-point circle).
     * @throws std::invalid_argument for fewer than 3 points or non-positive ds. */
    auto make_track(std::vector<Point> const &points, bool closed, double ds) -> Track;
    /** Read "x,y" lines (metres; a header line and '#' comments are skipped). */
    auto read_points_csv(std::string const &path) -> std::vector<Point>;
    auto straight(double length, double ds) -> Track;// open, zero curvature
    auto circle(double radius, double ds) -> Track;// closed

    /** Tire-limited acceleration envelope vs speed, generated from the transient model (tools/make_envelope).
     * ay: max lateral acceleration; ax_acc / ax_dec: max tire force per mass when accelerating / braking [m/s^2].
     * Aero downforce and load transfer are inside these numbers; drag and rolling resistance are not. */
    struct Envelope {
        std::vector<double> v, ay, ax_acc, ax_dec;
        /** Linear interpolation in speed, clamped to the table range. */
        static double interp(std::vector<double> const &x, std::vector<double> const &y, double at);
    };
    auto read_envelope_csv(std::string const &path) -> Envelope;
    void write_envelope_csv(Envelope const &e, std::string const &path);

    struct SolverParameters {
        vehicle_model::Parameters vehicle;
        /** If set, the envelope replaces the analytic point-mass grip model and the scale factors below. */
        std::optional<Envelope> envelope;
        /** Multiplies lateral / longitudinal tire force. Calibrated so the solver reproduces the transient
         * model on the skidpad (lateral) and the 75 m run (longitudinal): 0.8795 and 0.8819, both about 0.88. */
        double grip_scale_lateral = 0.88;
        double grip_scale_longitudinal = 0.88;
    };

    struct Result {
        std::vector<double> s, v, t;// per track point: distance, speed [m/s], time [s]
        double lap_time{};
    };

    /** Solve the speed profile. Open tracks start from standstill, closed tracks are periodic. */
    auto solve(Track const &track, SolverParameters const &p) -> Result;

}// namespace lapsim
#endif
