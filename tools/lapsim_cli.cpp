// Lap time solver CLI.
//   lapsim_cli accel [ds]                      75 m from standstill
//   lapsim_cli skidpad [ds]                    one circle of the FSG skidpad path (R = 9.125 m)
//   lapsim_cli track <points.csv> <open|closed> [ds] [out.csv]
// Uses envelope/default.csv (tire grip from the transient model) if it exists; add --analytic for the
// point-mass model with scale factors instead. Regenerate the envelope with build/make_envelope.
#include "lapsim.hpp"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

int main(int argc, char **argv_in) {
    // Drop the --analytic flag from the positional arguments.
    std::vector<char *> kept;
    bool analytic = false;
    for (int i = 0; i < argc; ++i) {
        if (std::string(argv_in[i]) == "--analytic") analytic = true;
        else kept.push_back(argv_in[i]);
    }
    argc = static_cast<int>(kept.size());
    char **argv = kept.data();
    if (argc < 2) {
        std::puts("usage: lapsim_cli accel|skidpad|track ... [--analytic]");
        return 2;
    }
    std::string const mode = argv[1];
    lapsim::SolverParameters params;
    if (!analytic && std::ifstream("envelope/default.csv")) params.envelope = lapsim::read_envelope_csv("envelope/default.csv");
    std::printf("grip model: %s\n", params.envelope ? "envelope (transient model)" : "analytic point mass");
    lapsim::Track track;
    std::string out;
    if (mode == "accel") {
        track = lapsim::straight(75.0, argc > 2 ? std::atof(argv[2]) : 0.1);
    } else if (mode == "skidpad") {
        track = lapsim::circle(9.125, argc > 2 ? std::atof(argv[2]) : 0.25);
    } else if (mode == "track" && argc > 3) {
        double const ds = argc > 4 ? std::atof(argv[4]) : 1.0;
        track = lapsim::make_track(lapsim::read_points_csv(argv[2]), std::string(argv[3]) == "closed", ds);
        if (argc > 5) out = argv[5];
    } else {
        std::puts("usage: lapsim_cli accel|skidpad|track <points.csv> <open|closed> [ds] [out.csv]");
        return 2;
    }
    auto const r = lapsim::solve(track, params);
    double vmax = 0.0, vmin = 1e9;
    for (double v : r.v) {
        vmax = std::max(vmax, v);
        vmin = std::min(vmin, v);
    }
    std::printf("%s: lap time %.3f s, v min %.1f / max %.1f m/s (%.0f km/h), length %.1f m\n", mode.c_str(),
                r.lap_time, vmin, vmax, vmax * 3.6, track.s.back() + (track.closed ? track.ds : 0.0));
    if (!out.empty()) {
        std::ofstream f(out);
        f << "s,v,t,curvature\n";
        for (std::size_t i = 0; i < r.s.size(); ++i) f << r.s[i] << ',' << r.v[i] << ',' << r.t[i] << ',' << track.curvature[i] << '\n';
    }
}
