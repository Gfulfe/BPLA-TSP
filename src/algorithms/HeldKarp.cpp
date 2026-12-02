#include "bpla/algorithms/HeldKarp.hpp"
#include "bpla/Route.hpp"
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>
namespace bpla {
std::string HeldKarp::name()const{return "Held-Karp (exact)";}
AlgorithmResult HeldKarp::solve(const CostMatrix& c,int start)const {
 int n=static_cast<int>(c.size());
 if(n<2||start<0||start>=n)throw std::invalid_argument("Invalid matrix or start");
 for(const auto& row:c)if(static_cast<int>(row.size())!=n)throw std::invalid_argument("Cost matrix must be square");
 if(n>kMaxVertices)throw std::invalid_argument("Held-Karp is limited to 18 vertices");
 std::vector<int> v;for(int i=0;i<n;++i)if(i!=start)v.push_back(i);
 int m=n-1;std::uint32_t states=1u<<m;
 std::vector<double> dp(static_cast<std::size_t>(states)*m,kInfinity);
 std::vector<int> parent(static_cast<std::size_t>(states)*m,-1);
 auto ix=[m](std::uint32_t mask,int last){return static_cast<std::size_t>(mask)*m+last;};
 for(int j=0;j<m;++j)dp[ix(1u<<j,j)]=c[start][v[j]];
 for(std::uint32_t mask=1;mask<states;++mask)for(int last=0;last<m;++last) {
  if(!(mask&(1u<<last)))continue;
  double current=dp[ix(mask,last)];if(!std::isfinite(current))continue;
  for(int next=0;next<m;++next)if(!(mask&(1u<<next))) {
   double edge=c[v[last]][v[next]];if(!std::isfinite(edge))continue;
   auto nm=mask|(1u<<next);double candidate=current+edge;auto cell=ix(nm,next);
   if(candidate<dp[cell]){dp[cell]=candidate;parent[cell]=last;}
  }
 }
 std::uint32_t full=states-1;double best=kInfinity;int lastBest=-1;
 for(int last=0;last<m;++last) {
  double back=c[v[last]][start],prefix=dp[ix(full,last)];
  if(std::isfinite(prefix)&&std::isfinite(back)&&prefix+back<best){best=prefix+back;lastBest=last;}
 }
 if(lastBest<0)return {{start,start},kInfinity,false};
 std::vector<int> rev;auto mask=full;int last=lastBest;
 while(last>=0){rev.push_back(v[last]);int prev=parent[ix(mask,last)];mask^=(1u<<last);last=prev;}
 Route route{start};for(auto it=rev.rbegin();it!=rev.rend();++it)route.push_back(*it);
 route.push_back(start);return {route,best,true};
}
}
