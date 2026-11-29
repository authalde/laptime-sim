# laptime-sim

Standalone C++ vehicle model and event tools for our Formula Student car (AWD, four hub motors).
## Build and run

    make test                      # unit tests
    make build/accel_event && ./build/accel_event [power_W] [mu]
    make build/skidpad && ./build/skidpad [mu] [Caf] [Car] [R]

Lap time solver (quasi-steady-state point mass, same car parameters):

    make build/lapsim_cli
    ./build/lapsim_cli accel                 # 75 m from standstill
    ./build/lapsim_cli skidpad               # one skidpad circle
    ./build/lapsim_cli track points.csv closed 1.0 out.csv   # your own track: "x,y" in metres

The solver's two grip scale factors (about 0.88) are calibrated against the transient model, not against
real data. Tracks are plain CSV files, so the real endurance layout can be dropped in once we have it.

## Changes relative to the baseline

- Rolling resistance as constant `Crr * load` instead of linear in speed
- Motor limits: constant torque then constant power (80 kW total), rpm ceiling
- Tire load sensitivity (placeholder)
- Parameters updated from the car data (mass with driver, CG position, track, gear ratio, downforce)

## Status

Provisional: with mu = 1.6 the model is within about 1 % of the real 75 m run (3.507 s) and the skidpad (4.779 s).
Cornering stiffness, load sensitivity, CG height and yaw inertia are placeholders. Torque vectoring and
friction brakes are not modelled. Raw logger data (`data/`) is not part of the repository.
