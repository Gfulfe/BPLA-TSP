#include "bpla/algorithms/InsertionAlgorithms.hpp"
#include "bpla/Route.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
namespace bpla { namespace {
enum class Mode{Nearest,Farthest,Cheapest,Regret};
double sym(const CostMatrix& c,int a,int b){return std::min(c[a][b],c[b][a]);}
struct Place{double delta{kInfinity};std::size_t pos{1};};
std::vector<Place> places(const Route& cycle,int v,const CostMatrix& c) {
 std::vector<Place> p;
 for(std::size_t i=0;i<cycle.size();++i) {
  int a=cycle[i],b=cycle[(i+1)%cycle.size()];
  double old=c[a][b],x=c[a][v],y=c[v][b],delta=kInfinity;
  if(std::isfinite(old)&&std::isfinite(x)&&std::isfinite(y)) delta=x+y-old;
  p.push_back({delta,i+1});
 }
 std::sort(p.begin(),p.end(),[](const Place& a,const Place& b){return a.delta<b.delta;});
 return p;
}
AlgorithmResult run(const CostMatrix& c,int start,Mode mode) {
 int n=static_cast<int>(c.size());
 if(n<2||start<0||start>=n) throw std::invalid_argument("Invalid matrix or start");
 for(const auto& row:c) if(static_cast<int>(row.size())!=n) throw std::invalid_argument("Cost matrix must be square");
 Route cycle{start}; std::vector<bool> used(n,false); used[start]=true;
 int second=-1; double seed=(mode==Mode::Farthest)?-1.0:kInfinity;
 for(int v=0;v<n;++v) if(!used[v]) {
  double d=sym(c,start,v);
  if((mode==Mode::Farthest&&d>seed)||(mode!=Mode::Farthest&&d<seed)){seed=d;second=v;}
 }
 if(second<0) for(int v=0;v<n;++v) if(!used[v]){second=v;break;}
 cycle.push_back(second); used[second]=true;
 while(static_cast<int>(cycle.size())<n) {
  int selected=-1; std::size_t pos=1;
  if(mode==Mode::Cheapest) {
   double best=kInfinity;
   for(int v=0;v<n;++v) if(!used[v]) for(const auto& p:places(cycle,v,c))
    if(p.delta<best){best=p.delta;selected=v;pos=p.pos;}
  } else if(mode==Mode::Regret) {
   double bestRegret=-1.0,bestCost=kInfinity;
   for(int v=0;v<n;++v) if(!used[v]) {
    auto p=places(cycle,v,c);
    double first=p.empty()?kInfinity:p[0].delta;
    double secondBest=p.size()<2?kInfinity:p[1].delta;
    double regret=-1.0;
    if(std::isfinite(first)&&!std::isfinite(secondBest)) regret=kInfinity;
    else if(std::isfinite(first)&&std::isfinite(secondBest)) regret=secondBest-first;
    if(regret>bestRegret||(regret==bestRegret&&first<bestCost)) {
     bestRegret=regret;bestCost=first;selected=v;pos=p.empty()?1:p[0].pos;
    }
   }
  } else {
   double chosen=(mode==Mode::Farthest)?-1.0:kInfinity;
   for(int v=0;v<n;++v) if(!used[v]) {
    double d=kInfinity; for(int u:cycle)d=std::min(d,sym(c,u,v));
    if((mode==Mode::Farthest&&d>chosen)||(mode==Mode::Nearest&&d<chosen)){chosen=d;selected=v;}
   }
   if(selected>=0) {
    auto p=places(cycle,selected,c);
    auto it=std::find_if(p.begin(),p.end(),[](const Place& x){return std::isfinite(x.delta);});
    if(!p.empty()) pos=(it==p.end()?p.front():*it).pos;
   }
  }
  if(selected<0) {for(int v=0;v<n;++v)if(!used[v]){selected=v;break;} pos=1;}
  cycle.insert(cycle.begin()+static_cast<std::ptrdiff_t>(pos),selected); used[selected]=true;
 }
 cycle.push_back(start); double total=routeCost(cycle,c);
 return {cycle,total,std::isfinite(total)};
}
}
std::string NearestInsertion::name()const{return "Nearest Insertion";}
AlgorithmResult NearestInsertion::solve(const CostMatrix& c,int s)const{return run(c,s,Mode::Nearest);}
std::string FarthestInsertion::name()const{return "Farthest Insertion";}
AlgorithmResult FarthestInsertion::solve(const CostMatrix& c,int s)const{return run(c,s,Mode::Farthest);}
std::string CheapestInsertion::name()const{return "Cheapest Insertion";}
AlgorithmResult CheapestInsertion::solve(const CostMatrix& c,int s)const{return run(c,s,Mode::Cheapest);}
std::string Regret2Insertion::name()const{return "Regret-2 Insertion";}
AlgorithmResult Regret2Insertion::solve(const CostMatrix& c,int s)const{return run(c,s,Mode::Regret);}
}
