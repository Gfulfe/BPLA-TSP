#pragma once
#include <limits>
#include <vector>
namespace bpla {
constexpr double kPi=3.14159265358979323846;
constexpr double kEarthRadiusKm=6371.0;
constexpr double kInfinity=std::numeric_limits<double>::infinity();
struct Coordinate { double latitude{}; double longitude{}; double heightMeters{}; };
using CostMatrix=std::vector<std::vector<double>>;
using Route=std::vector<int>;
struct Wind { double speedKmh{}; double directionFromDegrees{}; };
struct FlightParameters { double airspeedKmh{}; Wind wind; };
struct AlgorithmResult { Route route; double totalMinutes{kInfinity}; bool feasible{false}; };
}
