#pragma once
#include "bpla/FlightModel.hpp"
#include "bpla/IRouteAlgorithm.hpp"
#include <string>
#include <vector>
namespace bpla {
struct MissionLimits {
 double airspeedKmh{45.0};
 EnergyParameters energy;
 double maxTotalRangeKm{30.0};
 double maxTotalFlightMinutes{60.0};
};
struct MissionProgress {
 int currentPoint{};
 std::vector<bool> visited;
 double batteryPercent{100.0};
 double distanceFlownKm{};
 double flightMinutes{};
};
struct MissionPlan {
 Route pointIndices; // Current point -> remaining targets -> home (point 0).
 double remainingDistanceKm{};
 double remainingMinutes{};
 double remainingEnergyWh{};
 double predictedBatteryPercent{};
 std::string algorithm;
 bool feasible{false};
 std::string reason;
};
struct TelemetrySample { Wind wind; double batteryPercent{}; };
class ITelemetrySource {
public:
 virtual ~ITelemetrySource()=default;
 // Called after the aircraft reports arrival at a waypoint.
 virtual TelemetrySample sampleAtWaypoint(int pointIndex)=0;
};
class MissionPlanner {
public:
 MissionPlan replan(const std::vector<Coordinate>& points,
                    const MissionProgress& progress,
                    const TelemetrySample& telemetry,
                    const MissionLimits& limits,
                    const std::vector<const IRouteAlgorithm*>& algorithms) const;
 MissionPlan replanAtWaypoint(const std::vector<Coordinate>& points,
                    const MissionProgress& progress, ITelemetrySource& telemetrySource,
                    const MissionLimits& limits,
                    const std::vector<const IRouteAlgorithm*>& algorithms) const;
};
}
