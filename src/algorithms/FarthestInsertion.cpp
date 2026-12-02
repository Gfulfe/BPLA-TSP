#include "bpla/algorithms/FarthestInsertion.hpp"
#include "InsertionSupport.hpp"
namespace bpla {
std::string FarthestInsertion::name()const{return "Farthest Insertion";}
AlgorithmResult FarthestInsertion::solve(const CostMatrix& c,int s)const{return detail::runInsertion(c,s,detail::InsertionMode::Farthest);}
}
