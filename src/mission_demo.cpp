#include "bpla/CsvReader.hpp"
#include "bpla/FlightModel.hpp"
#include "bpla/MissionPlanner.hpp"
#include "bpla/algorithms/HeldKarp.hpp"
#include "bpla/algorithms/NearestNeighbor.hpp"
#include "bpla/algorithms/TwoOpt.hpp"
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
namespace {
class ConsoleTelemetry final : public bpla::ITelemetrySource {
public:
 bpla::TelemetrySample sampleAtWaypoint(int point) override {
  bpla::TelemetrySample s;
  std::cout<<"\nWaypoint "<<point+1<<" reached. Enter updated telemetry.\n";
  std::cout<<"Wind speed (km/h): "; if(!(std::cin>>s.wind.speedKmh))throw std::runtime_error("Invalid wind speed");
  std::cout<<"Wind direction FROM (degrees, 0=N, 90=E): ";
  if(!(std::cin>>s.wind.directionFromDegrees))throw std::runtime_error("Invalid wind direction");
  std::cout<<"Measured battery remaining (%): ";
  if(!(std::cin>>s.batteryPercent))throw std::runtime_error("Invalid battery percentage");
  return s;
 }
};
}
int main(int argc,char* argv[]) {
 try {
  const auto points=bpla::CsvReader::readCoordinates(argc>1?argv[1]:"touch.csv");
  bpla::MissionLimits limits;
  bpla::TelemetrySample telemetry;
  std::cout<<"Airspeed (km/h): ";if(!(std::cin>>limits.airspeedKmh))throw std::runtime_error("Invalid airspeed");
  std::cout<<"Cruise power (W): ";if(!(std::cin>>limits.energy.cruisePowerWatts))throw std::runtime_error("Invalid power");
  std::cout<<"Battery capacity (Wh): ";if(!(std::cin>>limits.energy.batteryCapacityWh))throw std::runtime_error("Invalid capacity");
  std::cout<<"Battery reserve (%): ";if(!(std::cin>>limits.energy.reservePercent))throw std::runtime_error("Invalid reserve");
  std::cout<<"Maximum mission range (km): ";if(!(std::cin>>limits.maxTotalRangeKm))throw std::runtime_error("Invalid range");
  std::cout<<"Maximum flight duration (min): ";if(!(std::cin>>limits.maxTotalFlightMinutes))throw std::runtime_error("Invalid duration");
  std::cout<<"Initial wind speed (km/h): ";if(!(std::cin>>telemetry.wind.speedKmh))throw std::runtime_error("Invalid wind speed");
  std::cout<<"Initial wind direction FROM (degrees): ";
  if(!(std::cin>>telemetry.wind.directionFromDegrees))throw std::runtime_error("Invalid wind direction");
  std::cout<<"Initial measured battery remaining (%): ";
  if(!(std::cin>>telemetry.batteryPercent))throw std::runtime_error("Invalid battery percentage");
  bpla::MissionProgress progress;
  progress.currentPoint=0;progress.visited.assign(points.size(),false);progress.visited[0]=true;
  bpla::HeldKarp exact;
  bpla::NearestNeighbor nearest;
  bpla::DirectedTwoOpt twoOpt;
  const std::vector<const bpla::IRouteAlgorithm*> algorithms{&exact,&twoOpt,&nearest};
  bpla::MissionPlanner planner;ConsoleTelemetry console;
  std::cout<<std::fixed<<std::setprecision(2);
  while(true) {
   const auto plan=planner.replan(points,progress,telemetry,limits,algorithms);
   if(!plan.feasible) {
    std::cout<<"MISSION STOP: "<<plan.reason<<"\n";
    return 2;
   }
   std::cout<<"\nReplanned with "<<plan.algorithm<<": ";
   for(std::size_t i=0;i<plan.pointIndices.size();++i)
    std::cout<<(i?" -> ":"")<<plan.pointIndices[i]+1;
   std::cout<<"\nRemaining distance "<<plan.remainingDistanceKm<<" km, time "
            <<plan.remainingMinutes<<" min, energy "<<plan.remainingEnergyWh
            <<" Wh, predicted battery "<<plan.predictedBatteryPercent<<"%\n";
   if(plan.pointIndices.size()<2)break;
   const int next=plan.pointIndices[1];
   bpla::FlightModel model({limits.airspeedKmh,telemetry.wind});
   const auto leg=model.calculateLeg(points[static_cast<std::size_t>(progress.currentPoint)],
                                     points[static_cast<std::size_t>(next)],limits.energy);
   if(!leg.feasible){std::cout<<"MISSION STOP: next leg is not flyable\n";return 2;}
   progress.distanceFlownKm+=leg.distanceKm;
   progress.flightMinutes+=leg.timeMinutes;
   progress.currentPoint=next;
   if(next==0){std::cout<<"Mission completed; returned to home.\n";break;}
   progress.visited[static_cast<std::size_t>(next)]=true;
   // At every reached waypoint, refresh wind and battery data before the next calculation.
   telemetry=console.sampleAtWaypoint(next);
   progress.batteryPercent=telemetry.batteryPercent;
  }
 } catch(const std::exception& e) {
  std::cerr<<"Error: "<<e.what()<<"\n";return 1;
 }
 return 0;
}
