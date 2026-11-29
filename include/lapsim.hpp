// Quasi-steady-state point-mass lap time solver using the vehicle_model::Parameters of the transient model.
#ifndef LAPTIME_LAPSIM_HPP
#define LAPTIME_LAPSIM_HPP

#include "vehicle_model.hpp"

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

    struct SolverParameters {
        vehicle_model::Parameters vehicle;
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
