#include "bpla/algorithms/Regret2Insertion.hpp"
#include "InsertionSupport.hpp"
namespace bpla {
std::string Regret2Insertion::name()const{return "Regret-2 Insertion";}
AlgorithmResult Regret2Insertion::solve(const CostMatrix& c,int s)const{return detail::runInsertion(c,s,detail::InsertionMode::Regret2);}
}
