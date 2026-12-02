#include "bpla/MissionPlanner.hpp"
#include <cmath>
#include <stdexcept>
namespace bpla {
MissionPlan MissionPlanner::replan(const std::vector<Coordinate>& points,const MissionProgress& p,
 const TelemetrySample& telemetry,const MissionLimits& limits,
 const std::vector<const IRouteAlgorithm*>& algorithms) const {
 MissionPlan best;
 if(points.size()<2||p.currentPoint<0||static_cast<std::size_t>(p.currentPoint)>=points.size())
  throw std::invalid_argument("Mission needs at least two points and a valid current point");
 if(p.visited.size()!=points.size()) throw std::invalid_argument("Visited flags must match point count");
 if(!std::isfinite(limits.airspeedKmh)||limits.airspeedKmh<=0||
    !std::isfinite(limits.energy.batteryCapacityWh)||limits.energy.batteryCapacityWh<=0||
    !std::isfinite(limits.energy.reservePercent)||limits.energy.reservePercent<0||limits.energy.reservePercent>=100||
    !std::isfinite(limits.maxTotalRangeKm)||limits.maxTotalRangeKm<=0||
    !std::isfinite(limits.maxTotalFlightMinutes)||limits.maxTotalFlightMinutes<=0)
  throw std::invalid_argument("Invalid airspeed, battery or mission limits");
 if(!std::isfinite(telemetry.batteryPercent)||telemetry.batteryPercent<0||telemetry.batteryPercent>100)
  throw std::invalid_argument("Battery percentage must be in [0,100]");
 if(telemetry.batteryPercent<=limits.energy.reservePercent) {best.reason="Battery is at or below reserve";return best;}
 if(!std::isfinite(p.distanceFlownKm)||p.distanceFlownKm<0||!std::isfinite(p.flightMinutes)||p.flightMinutes<0)
  throw std::invalid_argument("Elapsed distance and flight time must be finite and non-negative");
 if(p.distanceFlownKm>limits.maxTotalRangeKm||p.flightMinutes>limits.maxTotalFlightMinutes) {
  best.reason="Mission limit already exceeded";return best;
 }
 // Build an open route as a directed cycle with a synthetic zero-cost home->start edge.
 std::vector<int> map{p.currentPoint};
 for(std::size_t i=1;i<points.size();++i)
  if(static_cast<int>(i)!=p.currentPoint&&!p.visited[i]) map.push_back(static_cast<int>(i));
 if(map.size()==1&&map.front()==0){best.reason="Already at home";return best;}
 map.push_back(0);
 FlightModel model({limits.airspeedKmh,telemetry.wind});
 const std::size_t n=map.size();
 CostMatrix costs(n,std::vector<double>(n,kInfinity));
 std::vector<std::vector<FlightLeg>> legs(n,std::vector<FlightLeg>(n));
 for(std::size_t i=0;i<n;++i)for(std::size_t j=0;j<n;++j) {
  if(i==j){costs[i][j]=0;continue;}
  if(i==n-1&&j==0){costs[i][j]=0;continue;}
  if(i==n-1)continue;
  legs[i][j]=model.calculateLeg(points[static_cast<std::size_t>(map[i])],
                                points[static_cast<std::size_t>(map[j])],limits.energy);
  if(legs[i][j].feasible)costs[i][j]=legs[i][j].timeMinutes;
 }
 for(const auto* algorithm:algorithms) {
  if(!algorithm)continue;
  try {
   const auto result=algorithm->solve(costs,0);
   if(!result.feasible||result.route.size()!=n+1||result.route.back()!=0)continue;
   double distance=0,minutes=0,energy=0;bool valid=true;
   for(std::size_t k=0;k+1<result.route.size();++k) {
    const int from=result.route[k],to=result.route[k+1];
    if(from==static_cast<int>(n-1)&&to==0)continue;
    const auto& leg=legs.at(static_cast<std::size_t>(from)).at(static_cast<std::size_t>(to));
    if(!leg.feasible){valid=false;break;}
    distance+=leg.distanceKm;minutes+=leg.timeMinutes;energy+=leg.energyWh;
   }
   const double availableWh=limits.energy.batteryCapacityWh*
      (telemetry.batteryPercent-limits.energy.reservePercent)/100.0;
   const double projectedRange=p.distanceFlownKm+distance;
   const double projectedTime=p.flightMinutes+minutes;
   if(!valid||energy>availableWh+1e-9||projectedRange>limits.maxTotalRangeKm+1e-9||
      projectedTime>limits.maxTotalFlightMinutes+1e-9)continue;
   if(!best.feasible||minutes<best.remainingMinutes) {
    best.feasible=true;best.remainingDistanceKm=distance;best.remainingMinutes=minutes;
    best.remainingEnergyWh=energy;
    best.predictedBatteryPercent=telemetry.batteryPercent-energy/limits.energy.batteryCapacityWh*100.0;
    best.algorithm=algorithm->name();best.pointIndices.clear();
    for(std::size_t k=0;k+1<result.route.size();++k) {
     const int local=result.route[k];
     if(local!=static_cast<int>(n-1))best.pointIndices.push_back(map[static_cast<std::size_t>(local)]);
    }
    best.pointIndices.push_back(0);best.reason.clear();
   }
  } catch(const std::exception&) { /* Ignore algorithms that reject a sparse directed graph. */ }
 }
 if(!best.feasible)best.reason="No route satisfies wind, battery reserve, range and flight-time limits";
 return best;
}
MissionPlan MissionPlanner::replanAtWaypoint(const std::vector<Coordinate>& points,
 const MissionProgress& progress,ITelemetrySource& source,const MissionLimits& limits,
 const std::vector<const IRouteAlgorithm*>& algorithms) const {
 const TelemetrySample sample=source.sampleAtWaypoint(progress.currentPoint);
 return replan(points,progress,sample,limits,algorithms);
}
}
