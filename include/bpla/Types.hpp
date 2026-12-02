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
// Constant-power approximation. Values must be calibrated for the actual aircraft.
struct EnergyParameters {
 double cruisePowerWatts{150.0};
 double batteryCapacityWh{100.0};
 double reservePercent{20.0};
 double maxRangeKm{30.0};
 double maxFlightMinutes{60.0};
};
struct FlightLeg {
 double distanceKm{kInfinity};
 double trackDegrees{};
 double airHeadingDegrees{};
 double crosswindKmh{};
 double headwindKmh{};
 double groundSpeedKmh{};
 double timeMinutes{kInfinity};
 double energyWh{kInfinity};
 bool feasible{false};
};
struct AlgorithmResult { Route route; double totalMinutes{kInfinity}; bool feasible{false}; };
}
