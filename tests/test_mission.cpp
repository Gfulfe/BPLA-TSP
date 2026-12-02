#include "bpla/FlightModel.hpp"
#include "bpla/MissionPlanner.hpp"
#include "bpla/algorithms/HeldKarp.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
struct FixedTelemetry final : bpla::ITelemetrySource {
 bpla::TelemetrySample sampleAtWaypoint(int) override { return {{0,0},95.0}; }
};
int main() {
 using namespace bpla;
 EnergyParameters energy; energy.cruisePowerWatts=100; energy.batteryCapacityWh=500;
 energy.reservePercent=20;
 FlightModel crosswind({60.0,{18.0,0.0}}); // Northerly wind blows south.
 const auto leg=crosswind.calculateLeg({0,0,0},{0,0.01,0},energy); // Track east.
 if(!leg.feasible||std::abs(leg.crosswindKmh)<1.0||leg.airHeadingDegrees>=leg.trackDegrees)
  throw std::runtime_error("Crosswind compensation test failed");
 FlightModel impossible({10.0,{20.0,0.0}});
 if(impossible.calculateLeg({0,0,0},{0,0.01,0},energy).feasible)
  throw std::runtime_error("Uncompensable crosswind was accepted");
 std::vector<Coordinate> points{{0,0,0},{0,0.01,0},{0.01,0.01,0}};
 MissionProgress progress; progress.currentPoint=0;progress.visited={true,false,false};progress.batteryPercent=95;
 MissionLimits limits;limits.airspeedKmh=60;limits.energy=energy;
 limits.maxTotalRangeKm=20;limits.maxTotalFlightMinutes=60;
 HeldKarp exact;std::vector<const IRouteAlgorithm*> algorithms{&exact};
 MissionPlanner planner;
 const auto plan=planner.replan(points,progress,{{0,0},95},limits,algorithms);
 if(!plan.feasible||plan.pointIndices.front()!=0||plan.pointIndices.back()!=0||
    plan.pointIndices.size()!=4||plan.predictedBatteryPercent<energy.reservePercent)
  throw std::runtime_error("Constrained mission plan test failed");
 limits.maxTotalRangeKm=0.01;
 const auto rejected=planner.replan(points,progress,{{0,0},95},limits,algorithms);
 if(rejected.feasible)throw std::runtime_error("Range limit was ignored");
 limits.maxTotalRangeKm=20;limits.energy.batteryCapacityWh=0.1;
 const auto batteryRejected=planner.replan(points,progress,{{0,0},95},limits,algorithms);
 if(batteryRejected.feasible)throw std::runtime_error("Battery energy limit was ignored");
 limits.energy.batteryCapacityWh=500;limits.maxTotalFlightMinutes=0.01;
 const auto timeRejected=planner.replan(points,progress,{{0,0},95},limits,algorithms);
 if(timeRejected.feasible)throw std::runtime_error("Flight duration limit was ignored");
 limits.maxTotalFlightMinutes=60;limits.maxTotalRangeKm=0.01;
 FixedTelemetry telemetry;
 const auto sampled=planner.replanAtWaypoint(points,progress,telemetry,limits,algorithms);
 if(sampled.feasible)throw std::runtime_error("Telemetry-triggered replanning ignored range limit");
 std::cout<<"Flight model and mission planning tests passed.\n";
}
