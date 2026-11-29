# laptime-sim

Standalone C++ vehicle model and event tools for our Formula Student car (AWD, four hub motors).

Baseline: 7-DOF double-track model ported from autonomous-system-26, branch
`feature/improve-simulator-model-AS-0` (commit in `BASELINE_COMMIT`), without ROS/Eigen dependencies.

## Build and run

    make test                      # unit tests
    make build/accel_event && ./build/accel_event [power_W] [mu]
    make build/skidpad && ./build/skidpad [mu] [Caf] [Car] [R]

## Changes relative to the baseline

- Rolling resistance as constant `Crr * load` instead of linear in speed
- Motor limits: constant torque then constant power (80 kW total), rpm ceiling
- Tire load sensitivity (placeholder)
- Parameters updated from the car data (mass with driver, CG position, track, gear ratio, downforce)

## Status

Provisional: with mu = 1.6 the model is within about 1 % of the real 75 m run (3.507 s) and the skidpad (4.779 s).
Cornering stiffness, load sensitivity, CG height and yaw inertia are placeholders. Torque vectoring and
friction brakes are not modelled. Raw logger data (`data/`) is not part of the repository.
