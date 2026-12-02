#include "bpla/algorithms/NearestNeighbor.hpp"
#include "bpla/Route.hpp"
#include <cmath>
#include <stdexcept>
#include <vector>
namespace bpla {
std::string NearestNeighbor::name() const{return "Nearest Neighbor";}
AlgorithmResult NearestNeighbor::solve(const CostMatrix& c,int start) const {
 int n=static_cast<int>(c.size());
 if(n<2||start<0||start>=n) throw std::invalid_argument("Invalid matrix or start");
 for(const auto& row:c) if(static_cast<int>(row.size())!=n) throw std::invalid_argument("Cost matrix must be square");
 std::vector<bool> used(n,false); Route r{start}; used[start]=true;
 while(static_cast<int>(r.size())<n) {
  int next=-1; double best=kInfinity;
  for(int v=0;v<n;++v) if(!used[v]&&c[r.back()][v]<best){best=c[r.back()][v];next=v;}
  if(next<0) for(int v=0;v<n;++v) if(!used[v]){next=v;break;}
  r.push_back(next); used[next]=true;
 }
 r.push_back(start); double total=routeCost(r,c);
 return {r,total,std::isfinite(total)};
}
}
