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

## Model limitations
Wind direction is meteorological: input means FROM which compass direction wind blows. The model uses only longitudinal wind; crosswind drift, thrust limits, battery reserve and no-fly zones are not yet modeled. maxSpeed means airspeed. A leg with non-positive ground speed is unreachable. Height correction is a simplified approximation, not a validated aircraft performance model. Held-Karp is capped at 18 vertices to bound memory and runtime.

## CSV
The first line is a header. Remaining rows have three semicolon-separated fields: latitude;longitude;height (degrees, degrees, metres). Malformed rows produce a line-number error.
