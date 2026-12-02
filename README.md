# BPLA-TSP

C++17 project for directed UAV route planning (asymmetric TSP). Flight time A->B can differ from B->A because wind is directional.

## Structure
- include/bpla: domain types and interfaces
- src: CSV input, flight model, route utilities and application
- src/algorithms: separate implementation for each algorithm
- tests: automated tests
- touch.csv: sample coordinates (latitude;longitude;height)

## Algorithms
1. Nearest Neighbor
2. Nearest Insertion
3. Farthest Insertion
4. Cheapest Insertion
5. Regret-2 Insertion
6. Directed 2-opt (reverses a segment and recomputes directed route cost)
7. Held-Karp exact dynamic programming (up to 18 points)

No random route or random parameter selection is used. All algorithms start at the first CSV point.

## Build (Windows)
Requires CMake 3.16+ and a C++17 compiler (Visual Studio Build Tools or MinGW).

```powershell
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
.\build\Release\bpla_tsp.exe
```

Run from the repository root so touch.csv is found. An alternate CSV path can be passed as the first command-line argument.

## Wind compensation and mission constraints

The wind triangle is solved per leg. Wind direction is entered as the meteorological direction FROM which it blows (0 degrees = north, 90 degrees = east). The model resolves head/tailwind and crosswind components, computes the crab angle required to hold the ground track, and rejects a leg when the crosswind cannot be cancelled by the available airspeed or the resulting groundspeed is non-positive.

The mission planner checks the predicted remaining route against:
- battery energy above the configured reserve (constant cruise-power approximation in Wh);
- total mission range, including distance already flown;
- total mission flight time, including elapsed time;
- per-leg wind feasibility.

At each reached waypoint the telemetry interface can provide fresh wind speed, wind direction FROM, and measured battery percentage. The planner excludes visited targets and calculates a new route from the current point back to home. ITelemetrySource is the integration point for a real GPS/flight-controller/battery telemetry adapter.

### Interactive mission demonstration

Build and run bpla_mission to enter aircraft and battery parameters. The console demonstration asks for updated wind speed, wind direction FROM, and measured battery percentage at every reached waypoint, then recalculates the remaining route. It is a simulation/demo: it does not command a real autopilot.

```powershell
.\build\Release\bpla_mission.exe
```

The energy model currently assumes constant cruise power. It is a first-order planning estimate, not a certified battery model; climb/descent power, battery voltage sag, temperature, payload changes, gusts and actuator limits require aircraft-specific calibration.

## Model limitations
Wind direction is meteorological: input means FROM which compass direction wind blows. The model now compensates steady crosswind with a crab-angle wind triangle. It does not yet model gust response, thrust/turn-rate limits, no-fly zones or a validated climb/descent power curve. Airspeed means true airspeed in the simplified horizontal wind triangle. A leg with non-positive ground speed is unreachable. Height correction is a simplified approximation, not a validated aircraft performance model. Held-Karp is capped at 18 vertices to bound memory and runtime.

## CSV
The first line is a header. Remaining rows have three semicolon-separated fields: latitude;longitude;height (degrees, degrees, metres). Malformed rows produce a line-number error.
