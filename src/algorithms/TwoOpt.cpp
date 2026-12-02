#include "bpla/algorithms/TwoOpt.hpp"
#include "bpla/algorithms/NearestNeighbor.hpp"
#include "bpla/algorithms/CheapestInsertion.hpp"
#include "bpla/Route.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
namespace bpla {
DirectedTwoOpt::DirectedTwoOpt(unsigned passes):maxPasses_(passes){}
std::string DirectedTwoOpt::name()const{return "Directed 2-opt";}
AlgorithmResult DirectedTwoOpt::solve(const CostMatrix& c,int start)const {
 int n=static_cast<int>(c.size());
 if(n<2||start<0||start>=n)throw std::invalid_argument("Invalid matrix or start");
 for(const auto& row:c)if(static_cast<int>(row.size())!=n)throw std::invalid_argument("Cost matrix must be square");
 Route route=NearestNeighbor{}.solve(c,start).route;
 if(!std::isfinite(routeCost(route,c)))route=CheapestInsertion{}.solve(c,start).route;
 for(unsigned pass=0;pass<maxPasses_;++pass) {
  double best=routeCost(route,c);Route bestRoute=route;bool improved=false;
  // Reversing a segment reverses its internal directed arcs in an ATSP.
  // Evaluate the complete route instead of using the symmetric 2-opt delta.
  for(int i=1;i<n-1;++i)for(int k=i+1;k<n;++k) {
   Route candidate=route;std::reverse(candidate.begin()+i,candidate.begin()+k+1);
   double value=routeCost(candidate,c);
   if(value+1e-10<best){best=value;bestRoute=std::move(candidate);improved=true;}
  }
  if(!improved) break;
  route=std::move(bestRoute);
 }
 double total=routeCost(route,c);
 return {route,total,std::isfinite(total)};
}
}
