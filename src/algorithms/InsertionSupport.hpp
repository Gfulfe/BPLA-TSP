#pragma once
#include "bpla/Route.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>
namespace bpla::detail {
enum class InsertionMode { Nearest, Farthest, Cheapest, Regret2 };
inline double symmetricDistance(const CostMatrix& c,int a,int b){return std::min(c[a][b],c[b][a]);}
struct InsertionPlace { double delta{kInfinity}; std::size_t position{1}; };
inline std::vector<InsertionPlace> insertionPlaces(const Route& cycle,int v,const CostMatrix& c) {
 std::vector<InsertionPlace> result;
 for(std::size_t i=0;i<cycle.size();++i) {
  int from=cycle[i],to=cycle[(i+1)%cycle.size()];
  double old=c[from][to],a=c[from][v],b=c[v][to],delta=kInfinity;
  if(std::isfinite(old)&&std::isfinite(a)&&std::isfinite(b))delta=a+b-old;
  result.push_back({delta,i+1});
 }
 std::sort(result.begin(),result.end(),[](const auto& a,const auto& b){return a.delta<b.delta;});
 return result;
}
inline AlgorithmResult runInsertion(const CostMatrix& c,int start,InsertionMode mode) {
 int n=static_cast<int>(c.size());
 if(n<2||start<0||start>=n)throw std::invalid_argument("Invalid matrix or start");
 for(const auto& row:c)if(static_cast<int>(row.size())!=n)throw std::invalid_argument("Cost matrix must be square");
 Route cycle{start};std::vector<bool> used(n,false);used[start]=true;
 int second=-1;double seed=mode==InsertionMode::Farthest?-1.0:kInfinity;
 for(int v=0;v<n;++v)if(!used[v]) {
  double d=symmetricDistance(c,start,v);
  if((mode==InsertionMode::Farthest&&d>seed)||(mode!=InsertionMode::Farthest&&d<seed)){seed=d;second=v;}
 }
 if(second<0)for(int v=0;v<n;++v)if(!used[v]){second=v;break;}
 cycle.push_back(second);used[second]=true;
 while(static_cast<int>(cycle.size())<n) {
  int selected=-1;std::size_t position=1;
  if(mode==InsertionMode::Cheapest) {
   double best=kInfinity;
   for(int v=0;v<n;++v)if(!used[v])for(const auto& p:insertionPlaces(cycle,v,c))
    if(p.delta<best){best=p.delta;selected=v;position=p.position;}
  } else if(mode==InsertionMode::Regret2) {
   double bestRegret=-1.0,bestCost=kInfinity;
   for(int v=0;v<n;++v)if(!used[v]) {
    auto p=insertionPlaces(cycle,v,c);
    double first=p.empty()?kInfinity:p[0].delta;
    double secondBest=p.size()<2?kInfinity:p[1].delta;
    double regret=-1.0;
    if(std::isfinite(first)&&!std::isfinite(secondBest))regret=kInfinity;
    else if(std::isfinite(first)&&std::isfinite(secondBest))regret=secondBest-first;
    if(regret>bestRegret||(regret==bestRegret&&first<bestCost)) {
     bestRegret=regret;bestCost=first;selected=v;position=p.empty()?1:p[0].position;
    }
   }
  } else {
   double chosen=mode==InsertionMode::Farthest?-1.0:kInfinity;
   for(int v=0;v<n;++v)if(!used[v]) {
    double d=kInfinity;for(int u:cycle)d=std::min(d,symmetricDistance(c,u,v));
    if((mode==InsertionMode::Farthest&&d>chosen)||(mode==InsertionMode::Nearest&&d<chosen)){chosen=d;selected=v;}
   }
   if(selected>=0) {
    auto p=insertionPlaces(cycle,selected,c);
    auto it=std::find_if(p.begin(),p.end(),[](const auto& x){return std::isfinite(x.delta);});
    if(!p.empty())position=(it==p.end()?p.front():*it).position;
   }
  }
  if(selected<0){for(int v=0;v<n;++v)if(!used[v]){selected=v;break;}position=1;}
  cycle.insert(cycle.begin()+static_cast<std::ptrdiff_t>(position),selected);used[selected]=true;
 }
 cycle.push_back(start);double total=routeCost(cycle,c);
 return {cycle,total,std::isfinite(total)};
}
}
