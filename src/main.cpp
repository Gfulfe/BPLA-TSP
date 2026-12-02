#include "bpla/CsvReader.hpp"
#include "bpla/FlightModel.hpp"
#include "bpla/IRouteAlgorithm.hpp"
#include "bpla/algorithms/HeldKarp.hpp"
#include "bpla/algorithms/NearestNeighbor.hpp"
#include "bpla/algorithms/NearestInsertion.hpp"
#include "bpla/algorithms/FarthestInsertion.hpp"
#include "bpla/algorithms/CheapestInsertion.hpp"
#include "bpla/algorithms/Regret2Insertion.hpp"
#include "bpla/algorithms/TwoOpt.hpp"
#include <array>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
namespace {
double beaufort(int n) {
 static constexpr std::array<double,12> s{0,1.5,3.3,5.5,8,10.8,13.9,17.2,20.8,24.5,28.5,32.6};
 if(n<0||n>11)throw std::invalid_argument("Beaufort scale must be 0..11");
 return s[static_cast<std::size_t>(n)]*3.6;
}
double windFrom(int n) {
 switch(n){case 1:return 0;case 2:return 90;case 3:return 180;case 4:return 270;
 case 5:return 45;case 6:return 315;case 7:return 135;case 8:return 225;
 default:throw std::invalid_argument("Wind direction must be 1..8");}
}
bpla::CostMatrix makeMatrix(const std::vector<bpla::Coordinate>& p,const bpla::FlightModel& model) {
 bpla::CostMatrix c(p.size(),std::vector<double>(p.size()));
 for(std::size_t i=0;i<p.size();++i)for(std::size_t j=0;j<p.size();++j)c[i][j]=model.flightTimeMinutes(p[i],p[j]);
 return c;
}
void show(const bpla::IRouteAlgorithm& alg,const bpla::CostMatrix& c) {
 auto begin=std::chrono::steady_clock::now();auto r=alg.solve(c,0);
 auto us=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-begin).count();
 std::cout<<"\n"<<alg.name()<<"\nRoute: ";
 for(std::size_t i=0;i<r.route.size();++i){std::cout<<r.route[i]+1;if(i+1<r.route.size())std::cout<<" -> ";}
 std::cout<<"\nTotal time: ";if(r.feasible)std::cout<<r.totalMinutes<<" min";else std::cout<<"infeasible (unreachable leg)";
 std::cout<<"\nExecution: "<<us<<" us\n";
}
}
int main(int argc,char* argv[]) {
 try {
  auto points=bpla::CsvReader::readCoordinates(argc>1?argv[1]:"touch.csv");
  int force=0,direction=1;double airspeed=0;
  std::cout<<"Wind force (Beaufort 0..11): ";if(!(std::cin>>force))throw std::runtime_error("Invalid wind force");
  std::cout<<"Wind direction FROM (1-N,2-E,3-S,4-W,5-NE,6-NW,7-SE,8-SW): ";
  if(!(std::cin>>direction))throw std::runtime_error("Invalid wind direction");
  std::cout<<"UAV airspeed (km/h): ";if(!(std::cin>>airspeed))throw std::runtime_error("Invalid airspeed");
  bpla::FlightModel model({airspeed,{beaufort(force),windFrom(direction)}});
  auto matrix=makeMatrix(points,model);
  std::vector<std::unique_ptr<bpla::IRouteAlgorithm>> algorithms;
  algorithms.emplace_back(std::make_unique<bpla::NearestNeighbor>());
  algorithms.emplace_back(std::make_unique<bpla::NearestInsertion>());
  algorithms.emplace_back(std::make_unique<bpla::FarthestInsertion>());
  algorithms.emplace_back(std::make_unique<bpla::CheapestInsertion>());
  algorithms.emplace_back(std::make_unique<bpla::Regret2Insertion>());
  algorithms.emplace_back(std::make_unique<bpla::DirectedTwoOpt>());
  algorithms.emplace_back(std::make_unique<bpla::HeldKarp>());
  std::cout<<std::fixed<<std::setprecision(3)<<"\nPoints: "<<points.size()<<"\nFixed start: 1\n";
  for(const auto& alg:algorithms)try{show(*alg,matrix);}catch(const std::exception& e){std::cout<<alg->name()<<" skipped: "<<e.what()<<"\n";}
 }catch(const std::exception& e){std::cerr<<"Error: "<<e.what()<<"\n";return 1;}
 return 0;
}
