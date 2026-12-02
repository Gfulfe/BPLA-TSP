#include "bpla/Route.hpp"
#include <cmath>
#include <vector>
namespace bpla {
double routeCost(const Route& route,const CostMatrix& c) {
 double total=0;
 for(std::size_t i=0;i+1<route.size();++i) {
  double edge=c.at(static_cast<std::size_t>(route[i])).at(static_cast<std::size_t>(route[i+1]));
  if(!std::isfinite(edge)) return kInfinity;
  total+=edge;
 }
 return total;
}
bool isHamiltonianCycle(const Route& r,std::size_t n,int start) {
 if(r.size()!=n+1||r.empty()||r.front()!=start||r.back()!=start) return false;
 std::vector<bool> seen(n,false);
 for(std::size_t i=0;i+1<r.size();++i) {
  int v=r[i]; if(v<0||static_cast<std::size_t>(v)>=n||seen[static_cast<std::size_t>(v)]) return false;
  seen[static_cast<std::size_t>(v)]=true;
 }
 return true;
}
}
