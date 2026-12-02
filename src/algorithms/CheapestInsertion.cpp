#include "bpla/algorithms/CheapestInsertion.hpp"
#include "InsertionSupport.hpp"
namespace bpla {
std::string CheapestInsertion::name()const{return "Cheapest Insertion";}
AlgorithmResult CheapestInsertion::solve(const CostMatrix& c,int s)const{return detail::runInsertion(c,s,detail::InsertionMode::Cheapest);}
}
