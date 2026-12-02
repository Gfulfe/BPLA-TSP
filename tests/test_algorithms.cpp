#include "bpla/Route.hpp"
#include "bpla/algorithms/HeldKarp.hpp"
#include "bpla/algorithms/NearestNeighbor.hpp"
#include "bpla/algorithms/NearestInsertion.hpp"
#include "bpla/algorithms/FarthestInsertion.hpp"
#include "bpla/algorithms/CheapestInsertion.hpp"
#include "bpla/algorithms/Regret2Insertion.hpp"
#include "bpla/algorithms/TwoOpt.hpp"
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
int main() {
 using namespace bpla;
 const CostMatrix c{{0,2,9,10},{2,0,6,4},{9,6,0,3},{10,4,3,0}};
 std::vector<std::unique_ptr<IRouteAlgorithm>> algs;
 algs.emplace_back(std::make_unique<NearestNeighbor>());
 algs.emplace_back(std::make_unique<NearestInsertion>());
 algs.emplace_back(std::make_unique<FarthestInsertion>());
 algs.emplace_back(std::make_unique<CheapestInsertion>());
 algs.emplace_back(std::make_unique<Regret2Insertion>());
 algs.emplace_back(std::make_unique<DirectedTwoOpt>());
 algs.emplace_back(std::make_unique<HeldKarp>());
 for(const auto& a:algs) {
  auto r=a->solve(c,0);
  if(!isHamiltonianCycle(r.route,c.size(),0))throw std::runtime_error(a->name()+" returned invalid cycle");
  if(!r.feasible||!std::isfinite(r.totalMinutes))throw std::runtime_error(a->name()+" failed complete graph");
 }
 auto exact=HeldKarp{}.solve(c,0);
 if(std::abs(exact.totalMinutes-18.0)>1e-9)throw std::runtime_error("Unexpected Held-Karp optimum");
 const CostMatrix directed{{0,1,50},{50,0,1},{1,50,0}};
 auto d=HeldKarp{}.solve(directed,0);
 if(!d.feasible||std::abs(d.totalMinutes-3.0)>1e-9)throw std::runtime_error("Directed Held-Karp test failed");
 std::cout<<"All algorithm tests passed.\n";return 0;
}
